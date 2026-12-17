"""Explicit, isolated ROS integration: controller_manager and synthetic fixture geometry.

All eight observations come from the simulator's actual ROS state. Only the
fixture geometry and a known synthetic probe are supplied by this test.
"""

import base64
from contextlib import contextmanager
import csv
import io
import json
import math
import os
import signal
import socket
import subprocess
import sys
import time
from urllib.request import urlopen
import uuid

import pytest


@contextmanager
def simulator(tmp_path):
    assert os.environ.get("ROBOT_TEST_ROS") == "1"
    assert os.environ.get("ROS_LOCALHOST_ONLY") == "1"
    assert os.environ["ROS_DOMAIN_ID"] not in ("0", "42")
    from robot_application_toolkit.ros_state import RosRobotClient
    from robot_application_toolkit.client import RobotClient

    namespace = "/m1_calibration_" + uuid.uuid4().hex[:12]
    log = tmp_path / "calibration-launch.log"
    env = dict(
        os.environ,
        XDG_STATE_HOME=str(tmp_path),
        ROBOT_STATE_STORE="none",
        ROBOT_PARAMETER_STORE="none",
    )
    env.pop("ROBOT_CONFIG_FILE", None)
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
    with log.open("w") as output:
        child = subprocess.Popen(
            [
                "ros2",
                "launch",
                "dobot_control",
                "control.launch.py",
                f"namespace:={namespace}",
                "backend:=sim",
                "allow_motion:=false",
                "host:=127.0.0.1",
                f"dashboard_port:={port}",
                f"python:={sys.executable}",
            ],
            cwd=tmp_path,
            env=env,
            start_new_session=True,
            stdout=output,
            stderr=subprocess.STDOUT,
        )
    try:
        with RosRobotClient(namespace=namespace, timeout=15.0) as client:
            info = client.info()
            assert info["backend"] == "sim" and info["control_framework"] == "ros2_control"
            assert info["namespace"] == namespace
            initial = client.query_state()
            assert not initial["enabled"] and not initial["command_ready"]
            assert info["instance_id"] == initial["instance_id"] and not initial["errors"]
            assert initial["ros2_control"]["claimed"] is False
            assert "calibration" in info["capabilities"] and info["parameters_node"]
            gateway = RobotClient(f"http://127.0.0.1:{port}", timeout=6.0)
            deadline = time.monotonic() + 5.0
            while True:
                try:
                    public = gateway.info()
                    break
                except (OSError, RuntimeError):
                    if time.monotonic() >= deadline:
                        raise
                    time.sleep(0.04)
            assert public["instance_id"] == info["instance_id"] and public["dashboard_writable"]
            try:
                yield client, gateway
            finally:
                gateway.close()
                client.disable()
            assert not client.query_state()["enabled"]
    except Exception:
        print(log.read_text()[-2000:])
        raise
    finally:
        if child.poll() is None:
            child.send_signal(signal.SIGINT)
        try:
            code = child.wait(timeout=12)
        except subprocess.TimeoutExpired:
            os.killpg(child.pid, signal.SIGTERM)
            child.wait(timeout=8)
            raise
        assert code == 0, log.read_text()[-2000:]


def test_controller_manager_calibrates_actual_simulated_feedback(tmp_path):
    from dobot_control import model

    def rotate(yaw, p):
        c, s = math.cos(yaw), math.sin(yaw)
        return [c * p[0] - s * p[1], s * p[0] + c * p[1], p[2]]

    with simulator(tmp_path) as (robot, gateway):

        def action(operation, **parameters):
            return gateway._request("POST", "calibration/" + operation, parameters)

        def apply(job_id):
            return gateway._request("POST", "calibration/apply", dict(job_id=job_id))

        def download(job_id, name):
            data = robot._rpc("calibration_file", dict(job_id=job_id, name=name))
            assert data["name"] == name
            raw = base64.b64decode(data["base64"], validate=True)
            with urlopen(
                f"{gateway.url}/api/calibration/{job_id}/files/{name}", timeout=5
            ) as reply:
                assert reply.headers["Content-Disposition"] == f'attachment; filename="{name}"'
                assert reply.read() == raw
            return raw

        def move_to(tip, yaw):
            flange = [a - b for a, b in zip(tip, rotate(yaw, probe))]
            goal = model.ik(model.pose(*flange, yaw), robot.query_state()["positions"])
            assert robot.enable()["command_ready"]
            task = robot.movej(goal)
            assert task["controller"] == "joint_trajectory_controller"
            assert robot.wait(task, timeout=8.0)["status"] == "succeeded"
            stopped = robot.stop()
            assert not stopped["command_ready"] and not stopped["ros2_control"]["claimed"]
            assert stopped["positions"] == pytest.approx(goal, abs=1.0e-5)

        initial = robot.query_state()
        q = initial["positions"]
        a = q[0] + q[1] + q[3]
        probe = [0.006, -0.003, -0.01]
        pin = [x + y for x, y in zip(initial["tcp_pose"]["position"], rotate(a, probe))]
        frames = robot.frames()
        assert frames["tcp"]["active"] == "flange"

        job = action(
            "begin",
            kind="tcp",
            name="fixture_tip",
            reference_z_m=pin[2],
            height_source="synthetic simulator fixture",
            tolerance_m=0.0002,
        )["id"]
        action("capture", job_id=job, role="fit")
        for angle in (a + 0.22, a - 0.22):
            move_to(pin, angle)
            action("capture", job_id=job, role="fit")
        assert not action("solve", job_id=job)["result"]["applicable"]
        with pytest.raises(RuntimeError):
            apply(job)
        assert robot.frames() == frames

        move_to(pin, a + 0.11)
        action("capture", job_id=job, role="validation")
        solved = action("solve", job_id=job)
        assert solved["result"]["applicable"] and solved["identity"]["backend"] == "sim"
        assert solved["result"]["position_m"] == pytest.approx(probe, abs=2.0e-5)
        assert solved["result"]["validation"]["max_m"] < 0.0002
        assert not solved["result"]["physical_accuracy_verified"]
        assert action("save", job_id=job)["saved"]
        observed = robot._rpc("calibration")
        assert gateway._request("GET", "calibration") == observed
        report = json.loads(download(job, "report.json"))
        assert report == observed and report["id"] == job and len(report["samples"]) == 4
        rows = list(csv.DictReader(io.StringIO(download(job, "samples.csv").decode("utf-8"))))
        assert [row["role"] for row in rows] == ["fit"] * 3 + ["validation"]
        assert robot.frames() == frames

        before = robot.query_state()["positions"]
        assert apply(job)["status"] == "applied"
        updated = robot.frames()
        assert (
            gateway.frames() == updated
            and robot._rpc("calibration")["applied_revision"] == updated["revision"]
        )
        assert updated["revision"] == frames["revision"] + 1
        assert updated["tcp"]["active"] == "fixture_tip"
        current = robot.query_state()
        assert current["positions"] == pytest.approx(before, abs=1.0e-8)
        assert current["tcp_pose"]["position"] == pytest.approx(pin, abs=2.0e-5)
        with pytest.raises(RuntimeError):
            robot.configure_frames(tcp={"active": "flange"}, revision=frames["revision"])
        assert robot.frames() == updated

        fixture_yaw = 0.26
        job = action("begin", kind="reference", tolerance_m=0.0002)["id"]
        points = [[0.0, 0.0, 0.0], [-0.012, 0.0, 0.0], [-0.012, -0.012, 0.0], [-0.004, -0.006, 0.0]]
        for i, point in enumerate(points):
            if i:
                target = [x + y for x, y in zip(pin, rotate(fixture_yaw, point))]
                move_to(target, a + 0.11)
            action("capture", job_id=job, role="fit" if i < 3 else "validation", point_m=point)
        result = action("solve", job_id=job)["result"]
        assert result["applicable"] and result["validation"]["count"] == 1
        assert result["yaw_rad"] == pytest.approx(fixture_yaw, abs=0.002)
        assert robot.frames() == updated
        assert apply(job)["status"] == "applied"
        final = robot.frames()
        assert final["reference"]["position"] == pytest.approx(pin, abs=2.0e-5)
        assert final["tcp"] == updated["tcp"]
        assert final["revision"] == updated["revision"] + 1
        current_settings = gateway.settings()
        profile = gateway._request(
            "POST",
            "settings/save",
            dict(name="reference_alignment", revision=current_settings["revision"]),
        )
        assert profile["name"] in gateway.settings()["profiles"]
        # A real atomic ROS parameter write. This must not send a new joint target.
        before = robot.query_state()["positions"]
        restored = robot.configure_frames(tcp={"active": "flange"}, revision=final["revision"])
        assert (
            restored["tcp"]["active"] == "flange"
            and "fixture_tip" in restored["tcp"]["definitions"]
        )
        assert robot.query_state()["positions"] == pytest.approx(before, abs=1.0e-8)
        changed = gateway.configure_settings(
            {"motion.linear_speed": 0.012}, revision=current_settings["revision"]
        )
        assert robot.settings()["values"]["motion.linear_speed"] == 0.012
        request = dict(name=profile["name"], content_hash=profile["content_hash"])
        with pytest.raises(RuntimeError, match="409"):
            gateway._request(
                "POST", "settings/restore", dict(request, revision=current_settings["revision"])
            )
        assert robot.frames() == restored and robot.settings()["values"] == changed["values"]
        committed = gateway._request(
            "POST", "settings/restore", dict(request, revision=changed["revision"])
        )
        assert committed["values"] == current_settings["values"] == robot.settings()["values"]
        assert committed["revision"] == changed["revision"] + 1
        reloaded = robot.frames()
        assert reloaded == gateway.frames() and reloaded["revision"] == restored["revision"] + 1
        assert reloaded["tcp"]["active"] == "fixture_tip"
        assert reloaded["tool"]["position"] == pytest.approx(probe, abs=2.0e-5)
        assert reloaded["reference"]["position"] == pytest.approx(pin, abs=2.0e-5)
        assert robot.query_state()["positions"] == pytest.approx(before, abs=1.0e-8)
