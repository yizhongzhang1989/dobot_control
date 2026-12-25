"""8096 HTTP -> standard sequence action -> loopback firmware, never a real IP."""

import os
import time

import pytest

import dds_support
from curve_device import CurveDevice
from dobot_control import model as m
from loopback import wait

pytestmark = pytest.mark.skipif(os.getenv("ROBOT_TEST_ROS") != "1", reason="isolated DDS only")


@pytest.fixture(autouse=True)
def native_firmware(monkeypatch):
    monkeypatch.setattr(dds_support, "Device", CurveDevice)


def post(web, path, data):
    return web._request("POST", path, data)


def get(web, plan):
    return web._request("GET", "tcp-sequences/" + plan)


def preview(web, robot, number=0, speed=100, acceleration=100):
    wait(
        lambda: robot.query_state().get("attach_pending")
        or robot.query_state()["ros2_control"]["armed"]
    )
    state = robot.query_state()
    q = list(state["positions"])
    q[2] += 0.006 if number % 2 == 0 else -0.006
    q[3] += 0.02 if number % 2 == 0 else -0.02
    payload = dict(pose=m.fk(q), frame="base", speed_j=speed, acc_l=acceleration)
    return post(web, "point-preview", payload), q


@pytest.mark.parametrize("wide_dashboard", [True], indirect=True)
def test_tcp_http_repeats_and_retains_original_action_after_lost_reply(wide_dashboard):
    device, robot, web = wide_dashboard
    robot.enable()
    instance = robot.info()["instance_id"]
    for number, rate in enumerate((15, 60, 100)):
        plan, goal = preview(web, robot, number, rate, rate)
        assert len(device.started) == number
        # Simulate a browser that loses its admission response: query only by
        # the original preview ID, never submit a second motion goal.
        post(web, "movel", {"point_id": plan["plan_id"]})
        record = get(web, plan["plan_id"])
        action_id = record["id"]
        deadline = time.monotonic() + 8
        while not record["terminal"] and time.monotonic() < deadline:
            record = post(web, "tcp-sequences/" + plan["plan_id"] + "/heartbeat", {})
            time.sleep(0.1)
        assert record["status"] == "succeeded", record["error"]
        assert record["id"] == action_id and record["action_status"] == 4
        assert record["action_code"] == 1 and record["stop_confirmed"]
        assert len(record["completed"]) == 1
        observed = record["completed"][0]
        assert m.near(observed["positions"], goal)
        assert robot.motion(action_id)["stop_confirmed"]
        assert robot.info()["instance_id"] == instance
        assert len(device.started) == number + 1
        assert f"SpeedL={rate},AccL={rate}" in device.started[-1]
        with pytest.raises(RuntimeError, match="409"):
            post(web, "movel", {"point_id": plan["plan_id"]})
        assert len(device.started) == number + 1


@pytest.mark.parametrize("wide_dashboard", [True], indirect=True)
@pytest.mark.parametrize("finish", ["cancel", "browser-loss", "stop", "gateway-exit"])
def test_tcp_http_cancellation_and_browser_loss_hold_and_release(wide_dashboard, finish):
    device, robot, web = wide_dashboard
    device.duration = 4.0
    robot.enable()
    plan, _ = preview(web, robot)
    record = post(web, "movel", {"point_id": plan["plan_id"]})
    wait(lambda: device.started)
    path = "tcp-sequences/" + plan["plan_id"]
    if finish == "cancel":
        post(web, path + "/cancel", {})
    elif finish == "stop":
        post(web, "stop", {})
    elif finish == "gateway-exit":
        import signal
        import threading
        import uuid
        from moveit_msgs.action import MoveGroupSequence
        from unique_identifier_msgs.msg import UUID

        web.test_process.send_signal(signal.SIGINT)
        assert web.test_process.wait(timeout=6) == 0
        # Use the fixture's existing executor. Its DDS resources outlive the
        # loopback manager, so teardown cannot starve the Python wire producer.
        service = MoveGroupSequence.Impl.GetResultService
        client = robot._node.create_client(
            service, robot.namespace + "/sequence_move_group/_action/get_result"
        )
        assert client.wait_for_service(timeout_sec=2)
        future = client.call_async(
            service.Request(goal_id=UUID(uuid=list(uuid.UUID(record["id"]).bytes)))
        )
        ready = threading.Event()
        future.add_done_callback(lambda _: ready.set())
        assert ready.wait(4)
        assert future.result().status in (5, 6)
        evidence = robot.motion(record["id"])
        assert evidence["status"] == "aborted" and evidence["stop_confirmed"]
        assert not device.finished and len(device.started) == 1
        state = robot.query_state()
        assert not state["motion"] and not state["stop_unconfirmed"]
        assert not any(state["ros2_control"][k] for k in ("armed", "claimed", "stopping"))
        return
    deadline = time.monotonic() + 8
    while not record["terminal"] and time.monotonic() < deadline:
        record = get(web, plan["plan_id"])
        time.sleep(0.1)
    assert record["terminal"] and record["status"] in ("cancelled", "aborted"), record
    assert record["stop_confirmed"] and not device.finished
    assert robot.motion(record["id"])["stop_confirmed"]
    state = robot.query_state()
    assert not state["motion"] and not state["stop_unconfirmed"]
    assert not any(state["ros2_control"][k] for k in ("armed", "claimed", "stopping"))


@pytest.mark.skipif(os.getenv("ROBOT_TEST_BROWSER") != "1", reason="Chromium not requested")
@pytest.mark.parametrize("wide_dashboard", [True], indirect=True)
@pytest.mark.parametrize("state_gap", [False, True])
def test_tcp_browser_three_runs_rate_controls_and_actual_feedback(wide_dashboard, state_gap):
    from playwright.sync_api import sync_playwright

    device, robot, web = wide_dashboard
    robot.enable()
    with sync_playwright() as pw:
        browser = pw.chromium.launch(args=["--disable-webgl"])
        try:
            page = browser.new_page()
            outage = dict(until=0, reads=0)
            if state_gap:
                # Exercise the real page's disconnect/session invalidation,
                # while the standard action and hardware feedback stay live.
                page.add_init_script("window.WebSocket = undefined;")

                def state_reply(route):
                    if time.monotonic() < outage["until"]:
                        outage["reads"] += 1
                        route.fulfill(status=503, json={"detail": "display read interrupted"})
                    else:
                        route.continue_()

                page.route("**/api/state", state_reply)
            errors = []
            page.on("pageerror", lambda error: errors.append(str(error)))
            page.goto(web.url)
            page.locator("[data-motion=tcp]").click()
            for number, rate in enumerate((15, 60, 100)):
                wait(
                    lambda: robot.query_state().get("attach_pending")
                    or robot.query_state()["ros2_control"]["armed"]
                )
                page.locator("#copy-pose").click()
                z = page.locator("#cart-target-2")
                z.fill(str(float(z.input_value()) + (6 if number % 2 == 0 else -6)))
                yaw = page.locator("#cart-target-3")
                yaw.fill(str(float(yaw.input_value()) + 1))
                for name in ("tcp-speed", "tcp-acc"):
                    control = page.locator("#" + name)
                    assert control.get_attribute("min") == "1"
                    assert control.get_attribute("max") == "100"
                    control.evaluate(
                        "(el, value) => {el.value=value; el.dispatchEvent(new Event('input'));}",
                        rate,
                    )
                with page.expect_response("**/api/point-preview") as preview_reply:
                    page.locator("#cart-preview").click()
                assert preview_reply.value.ok, preview_reply.value.text()
                review = preview_reply.value.json()
                assert review["speed_l"] == review["acc_l"] == rate
                page.wait_for_function("()=>!document.querySelector('#execute-cart').disabled")
                with page.expect_response("**/api/movel") as submitted:
                    page.locator("#execute-cart").click()
                assert submitted.value.ok, submitted.value.text()
                if state_gap and number == 0:
                    outage["until"] = time.monotonic() + 0.6
                page.wait_for_function(
                    "()=>document.querySelector('#result').textContent.includes('TCP 已到位')",
                    timeout=10000,
                )
                assert "已确认保持并释放" in page.locator("#result").inner_text()
                assert "请求速度" in page.locator("#tcp-summary").inner_text()
                assert "反馈" in page.locator("#tcp-summary").inner_text()
                assert len(device.started) == number + 1
                assert f"SpeedL={rate},AccL={rate}" in device.started[-1]
            if state_gap:
                assert outage["reads"] > 0
            page.reload()
            page.locator("[data-motion=tcp]").click()
            page.locator("#tcp-result-query").click()
            page.wait_for_function(
                "()=>document.querySelector('#result').textContent.includes('原 TCP 动作：成功')"
            )
            assert "已确认保持并释放" in page.locator("#result").inner_text()
            assert len(device.started) == 3  # A reload/query cannot revive a motion.
            assert not errors
        finally:
            browser.close()
