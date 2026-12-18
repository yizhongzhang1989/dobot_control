"""Explicit dashboard recovery through the actual ROS manager and local wire fixture."""

import os

import pytest

from dds_support import firmware, manager
from loopback import wait


def alarm(device, robot, *, enabled):
    device.dashboard_override["GetErrorID()"] = "[[18],[],[],[],[],[]]"
    device.alarm_enabled = enabled
    device.mode = 9

    def ready():
        s = robot.query_state()
        if (s.get("controller_alarm") or {}).get("groups") != [[18], [], [], [], [], []]:
            return None
        if not s["connected"] or any(
            s["ros2_control"][k] for k in ("armed", "claimed", "stopping")
        ):
            return None
        return s["fault_review"]

    return wait(ready, timeout=5)


@pytest.mark.skipif(os.getenv("ROBOT_TEST_BROWSER") != "1", reason="Chromium not requested")
@pytest.mark.parametrize("enabled", [False, True])
def test_dashboard_can_clear_and_explicitly_reenable(wide_dashboard, enabled):
    from playwright.sync_api import sync_playwright

    device, robot, web = wide_dashboard
    if enabled:
        robot.enable()
        device.reject_stop = True
    review = alarm(device, robot, enabled=enabled)
    if enabled:
        device.reject_disable = True
        with pytest.raises(RuntimeError):
            robot.disable()
        device.reject_disable = False
        device.reject_stop = False
        review = robot.query_state()["fault_review"]
    before = len(device.log)
    with sync_playwright() as pw:
        browser = pw.chromium.launch(args=["--disable-webgl"])
        try:
            page = browser.new_page(viewport={"width": 1440, "height": 960})
            page.set_default_timeout(6000)
            page.goto(web.url)
            clear = page.locator("#clear-fault")
            clear.click()
            assert "18" in page.locator("#clear-fault-detail").inner_text()
            assert page.locator("#accept-clear-fault").is_disabled()
            page.keyboard.press("Escape")
            assert not any(cmd == "ClearError()" for _, cmd in device.log)
            clear.click()
            page.locator("#clear-fault-check").check()
            with page.expect_response("**/api/clear-fault") as response:
                page.locator("#accept-clear-fault").click()
            assert response.value.ok, response.value.text()
            page.wait_for_function(
                "()=>document.querySelector('#result').textContent.includes('故障已清除')"
            )
            state = robot.query_state()
            assert state["enabled"] == enabled and not state["command_ready"]
            assert not state["stop_unconfirmed"] and not state["recovery_required"]
            assert not state["errors"] and not state["controller_alarm"]
            assert clear.is_hidden() and page.locator("#enable").is_enabled()
            with pytest.raises(RuntimeError):
                robot.clear_fault(review=review, confirmed=True)
            writes = [
                cmd
                for port, cmd in device.log[before:]
                if port == 30003
                or cmd
                in ("EnableRobot()", "DisableRobot()", "ResetRobot()", "ClearError()", "Continue()")
            ]
            assert writes == ["ClearError()", "ResetRobot()"]
            page.locator("#enable").click()
            page.locator("#confirm-workspace").check()
            page.locator("#confirm-enable").click()
            wait(lambda: robot.query_state()["command_ready"])
            assert sum(cmd == "EnableRobot()" for _, cmd in device.log) == 1
            assert not any(port == 30003 for port, _ in device.log)
        finally:
            browser.close()
            device.reject_stop = False
            device.mode = 5 if enabled or device.mode == 5 else 4
            device.dashboard_override.clear()
            robot.stop()
            robot.disable()


@pytest.mark.parametrize("wide_dashboard", [True], indirect=True)
@pytest.mark.parametrize("power_off", [False, True])
def test_alarm_during_idle_drag_retires_old_fine_start(wide_dashboard, power_off):
    device, robot, web = wide_dashboard
    device.q = [0.0, -0.176, 0.219, 0.0]
    wait(lambda: web.state()["positions"][1] < 0)
    initial = robot.enable()
    try:
        target = [-0.098, -0.176, 0.219, 0.0]
        plan = robot.preview_point(positions=target, speed_j=49, acc_j=47)
        receipt = robot.submit_point(plan)
        assert receipt["status"] == "accepted", receipt
        move = receipt["motion"]
        wait(lambda: device.mode == 7)
        device.q = target
        device.mode = 5
        assert robot.wait_result(move, timeout=3)["status"] == "succeeded"
        device.mode = 6
        wait(lambda: web.state()["physical_teach"]["active"])
        device.q = [0.073, -0.17, 0.21, -0.003]
        wait(lambda: web.state()["positions"][0] > 0.07)
        review = alarm(device, robot, enabled=True)
        assert not robot.query_state()["command_ready"]
        robot.clear_fault(review=review, confirmed=True)
        if power_off:
            robot.disable()
        else:
            wait(lambda: web.state()["attachable"])
        stopped = web.state()
        assert not stopped["rearm_outside_anchor"] and not stopped["stop_candidate"]
        assert not stopped["command_ready"] and stopped["last_motion"]["status"] == "succeeded"
        assert stopped["wide_anchor"] == initial["wide_anchor"]
        assert sum(cmd == "EnableRobot()" for _, cmd in device.log) == 1
        web._request("POST", "enable", {"workspace_confirmed": True})
        current = robot.query_state()
        assert current["command_ready"] and current["fine_anchor"] == pytest.approx(device.q)
        assert sum(cmd.startswith("JointMovJ(") for _, cmd in device.log) == 1
        assert sum(cmd == "EnableRobot()" for _, cmd in device.log) == 1 + power_off
    finally:
        device.dashboard_override.clear()
        device.mode = 5 if device.mode != 4 else 4
        robot.stop()
        robot.disable()


@pytest.mark.parametrize("failure", ["refused", "persistent", "reset"])
def test_clear_failure_stays_locked_and_never_retries(wide_dashboard, failure):
    device, robot, web = wide_dashboard
    review = alarm(device, robot, enabled=False)
    device.reject_clear = failure == "refused"
    device.keep_alarm_on_clear = failure == "persistent"
    device.reject_stop = failure == "reset"
    for payload in [
        dict(confirmed=False, review=review),
        dict(confirmed=True, review=dict(review, groups=[[69]])),
    ]:
        with pytest.raises(RuntimeError):
            web._request("POST", "clear-fault", payload)
    assert not any(cmd == "ClearError()" for _, cmd in device.log)
    with pytest.raises(RuntimeError):
        robot.clear_fault(review=review, confirmed=True)
    state = robot.query_state()
    assert state["recovery_required"] and not state["command_ready"]
    assert sum(cmd == "ClearError()" for _, cmd in device.log) == 1
    assert not any(
        port == 30003 or cmd in ("EnableRobot()", "Continue()") for port, cmd in device.log
    )
    device.mode = 4
    device.reject_stop = False
    device.dashboard_override.clear()
    wait(
        lambda: (s := robot.query_state())["connected"]
        and s["robot_mode"] == 4
        and s["feedback_age"] < 0.1
        and not s["ros2_control"]["stopping"]
    )
    robot.clear_fault(review=robot.query_state()["fault_review"], confirmed=True)
    assert sum(cmd == "ClearError()" for _, cmd in device.log) == 1
    assert not robot.query_state()["errors"]


def test_restart_with_active_alarm_waits_for_explicit_clear(tmp_path, paired_env):
    marker = tmp_path / "dobot_control" / "127.0.0.1"
    marker.parent.mkdir(exist_ok=True)
    marker.write_bytes(b"1")
    with firmware() as device:
        device.mode = 9
        device.alarm_enabled = True
        device.dashboard_override["GetErrorID()"] = "[[18],[],[],[],[],[]]"
        with manager(tmp_path, "hardware", True, app=True, wide=True, point=True) as robot:
            review = alarm(device, robot, enabled=True)
            assert marker.stat().st_size and robot.query_state()["stop_unconfirmed"]
            assert all(cmd == "GetErrorID()" for _, cmd in device.log)
            result = robot.clear_fault(review=review, confirmed=True)
            assert not result["command_ready"] and result["stop_latched"]
            assert not result["errors"] and not result["recovery_required"]
            assert not marker.stat().st_size and result["enabled"]
            assert not any(
                port == 30003 or cmd in ("Continue()", "EnableRobot()") for port, cmd in device.log
            )
            wait(lambda: robot.query_state()["attachable"])
            assert robot.enable()["command_ready"]
            robot.disable()
