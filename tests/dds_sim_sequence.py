"""Installed simulator TCP gateway, standard action and actual simulated feedback."""

import copy
import os
import signal
import socket
import subprocess
import time
import uuid

import pytest

from robot_application_toolkit.client import RobotClient
from dobot_control.client import M1RosClient
from loopback import wait

pytestmark = pytest.mark.skipif(os.getenv("ROBOT_TEST_ROS") != "1", reason="isolated DDS only")


def test_simulator_preserves_single_line_arc_and_reacquisition(tmp_path):
    assert os.getenv("ROS_LOCALHOST_ONLY") == "1"
    assert os.environ["ROS_DOMAIN_ID"] not in ("0", "42", "187")
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
    ns = "/sim_tcp_" + uuid.uuid4().hex[:8]
    with (tmp_path / "sim.log").open("w") as log:
        process = subprocess.Popen(
            [
                "ros2",
                "launch",
                "dobot_control",
                "control.launch.py",
                "backend:=sim",
                f"namespace:={ns}",
                f"dashboard_port:={port}",
            ],
            env=dict(os.environ, XDG_STATE_HOME=str(tmp_path)),
            start_new_session=True,
            stdout=log,
            stderr=subprocess.STDOUT,
        )
    try:
        with M1RosClient(ns, timeout=8) as robot:
            info = robot.info()
            assert info["backend"] == "sim"
            profile = info["moveit_sequence"]
            assert profile["execution"]["controller"] == "follow_joint_trajectory"
            assert profile["observation"]["rates"] == []
            web = RobotClient(f"http://127.0.0.1:{port}")

            def connected():
                try:
                    return web.info()["backend"] == "sim"
                except (OSError, RuntimeError):
                    return False

            wait(connected, 5)
            web.enable()
            start = robot.query_state()["kinematic_tcp_pose"]
            for circular in (False, True, False):
                before = robot.query_state()["kinematic_tcp_pose"]
                end = copy.deepcopy(before)
                via = None
                if circular:
                    via = copy.deepcopy(before)
                    via["position"][0] += 0.001
                    via["position"][1] += 0.001
                    end["position"][0] += 0.002
                else:
                    end["position"][2] += 0.003
                payload = dict(pose=end, frame="base", speed_j=100, acc_l=100)
                if via:
                    payload["via"] = via
                plan = web._request("POST", "point-preview", payload)
                assert plan["speed_l"] == plan["acc_l"] == 100
                record = web._request("POST", "movel", {"point_id": plan["plan_id"]})
                deadline = time.monotonic() + 12
                while not record["terminal"] and time.monotonic() < deadline:
                    record = web._request(
                        "POST", "tcp-sequences/" + plan["plan_id"] + "/heartbeat", {}
                    )
                    time.sleep(0.1)
                assert record["status"] == "succeeded", record["error"]
                assert record["action_status"] == 4 and record["stop_confirmed"]
                actual = record["completed"][0]
                assert actual["source"] == "ros2_control.simulated_state"
                assert actual["observed_rates"] is None
                assert actual["constrained_pose"]["position"] == pytest.approx(
                    end["position"], abs=0.0002
                )
                assert robot.info()["instance_id"] == info["instance_id"]
            assert robot.query_state()["positions"][2] > start["position"][2]
            if os.getenv("ROBOT_TEST_BROWSER") == "1":
                from playwright.sync_api import sync_playwright

                with sync_playwright() as pw:
                    browser = pw.chromium.launch(args=["--disable-webgl"])
                    try:
                        page = browser.new_page()
                        page.goto(web.url)
                        page.locator("[data-motion=tcp]").click()
                        assert page.locator("#cart-mode").is_visible()
                        page.locator("#copy-pose").click()
                        z = page.locator("#cart-target-2")
                        z.fill(str(float(z.input_value()) + 2))
                        page.locator("#cart-preview").click()
                        page.wait_for_function(
                            "()=>!document.querySelector('#execute-cart').disabled"
                        )
                        page.locator("#execute-cart").click()
                        page.wait_for_function(
                            "()=>document.querySelector('#result').textContent.includes('TCP 已到位')"
                        )
                        assert (
                            "ros2_control.simulated_state"
                            in page.locator("#tcp-summary").inner_text()
                        )
                    finally:
                        browser.close()
            web.disable()
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
        assert process.wait(timeout=10) == 0, (tmp_path / "sim.log").read_text()[-2500:]
