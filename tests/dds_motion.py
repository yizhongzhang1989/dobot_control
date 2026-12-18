"""Motion receipts, workspace limits and recovery on loopback firmware."""

import os
import signal
import subprocess
import time
import uuid

import pytest
from dds_support import firmware
from loopback import wait


def test_lost_admission_is_observed_without_resending(wide_dashboard, monkeypatch):
    """Lose the admission response and one read after the real DDS dispatcher stored them."""
    import io
    import json
    from unittest.mock import DEFAULT, patch

    device, robot, _ = wide_dashboard
    journal = io.StringIO()
    with (
        robot.scoped() as unpinned,
        patch.object(robot._service, "wait_for_service", return_value=False),
    ):
        unsent = unpinned.submit_movej([0.1, 0.6, 0.101, 0.2])
        assert unsent["status"] == "not_sent" and unsent["request_id"] is None
        robot.record_result(unsent, journal)
    robot.enable()
    with patch.object(robot._service, "wait_for_service", return_value=False) as discovery:
        unsent = robot.submit_movej([0.1, 0.6, 0.101, 0.2])
        assert unsent["status"] == "not_sent" and unsent["request_id"] is None
        discovery.assert_called_once()
    refused = robot.submit_movej([0.1, 0.6, 0.19, 0.2])
    assert refused["status"] == "rejected" and refused["request_id"]
    robot.record_result(refused, journal)
    rejected = robot.wait_result(request_id=refused["request_id"], timeout=0.5)
    assert rejected["status"] == "rejected" and not rejected["motion_id"]
    real_rpc = type(robot)._rpc
    calls = []

    def lose_reply(client, operation, *args, **kwargs):
        result = real_rpc(client, operation, *args, **kwargs)
        calls.append(operation)
        if operation in ("info", "movej", "motion") and calls.count(operation) == 1:
            raise TimeoutError("response lost")
        return result

    monkeypatch.setattr(type(robot), "_rpc", lose_reply)
    s = robot.query_state()
    preflight = robot.submit_wide_joint(3, 0.105, start_state=s, speed_j=1)
    assert preflight["status"] == "not_sent" and preflight["request_id"] is None
    assert "movej" not in calls
    previous = robot.last_request_id
    lost = robot.submit_movej([0.1, 0.6, 0.101, 0.2])
    assert lost["status"] == "unknown" and lost["motion_id"] is None
    request = lost["request_id"]
    assert request and request != previous and robot.last_request_id == previous
    wait(lambda: device.mode == 7)
    # Another call may finish before the result check. It cannot steal the receipt.
    robot.query_state()
    read_id = robot.last_request_id
    pending = robot.record_result(lost, journal, timeout=0.2)
    assert pending["status"] == "unknown" and pending["motion_id"]
    assert pending["interrupted_reads"] == 1 and robot.last_request_id == read_id
    assert robot.wait_result(request_id="missing", timeout=0.25)["status"] == "unknown"
    assert robot.last_request_id == read_id
    device.q[2] = 0.101
    device.mode = 5
    final = robot.wait_result(request_id=request, timeout=3)
    assert final["status"] == "succeeded" and final["motion_id"] == pending["motion_id"]
    robot.record_result(lost, journal, timeout=1)
    records = [json.loads(line) for line in journal.getvalue().splitlines()]
    assert [r["status"] for r in records] == ["not_sent", "rejected", "unknown", "succeeded"]
    assert all(r["request_id"] == request and r["submission"] == "unknown" for r in records[-2:])
    assert "control_token" not in journal.getvalue()
    assert (
        calls.count("movej") == 1 and sum(cmd.startswith("JointMovJ") for _, cmd in device.log) == 1
    )
    second = robot.submit_wide_joint(3, 0.102, start_state=robot.query_state(), speed_j=1)
    assert (
        second["status"] == "accepted" and second["motion_id"] and second["request_id"] != request
    )
    wait(lambda: device.mode == 7)
    robot.stop()
    assert robot.wait_result(second, timeout=2)["status"] == "cancelled"
    # Have actual ROS discovery fail once before a result read. The previous
    # action must still be found, without resending either motion or mistaking
    # the most recent cancellation for the requested result.
    with patch.object(
        robot._service,
        "wait_for_service",
        wraps=robot._service.wait_for_service,
        side_effect=[False, DEFAULT],
    ):
        previous = robot.wait_result(final["motion_id"], timeout=2)
    assert previous["status"] == "succeeded" and previous["interrupted_reads"] == 1
    assert previous["motion_id"] == final["motion_id"]
    with robot.scoped() as other:
        other.server_instance = "different-instance"
        assert other.wait_result(second)["status"] == "unknown"
        mismatched = other.wait_result(final["motion_id"], timeout=0.25)
        assert mismatched["status"] == "unknown" and mismatched["motion"] is None
    robot.disable()
    assert sum(cmd.startswith("JointMovJ") for _, cmd in device.log) == 2


@pytest.mark.parametrize(
    "case", ["http", "ros", "drift", "duplicate", "takeover", "browser", "outside", "reconnect"]
)
def test_wide_source_freeze_preserves_trigger_after_stop(wide_dashboard, case):
    device, robot, web = wide_dashboard
    if case == "browser" and os.getenv("ROBOT_TEST_BROWSER") != "1":
        pytest.skip("Chromium not requested")
    web._request("POST", "enable", {"workspace_confirmed": True})
    s = robot.query_state()
    motion = web._request(
        "POST",
        "wide-joint",
        dict(
            axis=4,
            position=0.1,
            speed_j=5,
            start=s["positions"],
            anchor=s["wide_anchor"],
            frames_revision=s["frames"]["revision"],
            feedback_generation=s["feedback_generation"],
        ),
    )
    wait(lambda: robot.query_state()["robot_mode"] == 7)
    # Simulate the observed kind of interruption: more than one fine step
    # from the previous hold, but inside the authorized single-axis path.
    device.q = [0.1, 0.6, 0.1, 0.115]
    wait(lambda: abs(robot.query_state()["positions"][3] - 0.115) < 1e-6)
    device.freeze = True
    try:
        time.sleep(0.58)
    finally:
        device.freeze = False
    wait(lambda: robot.motion(motion["id"]).get("driver_failure"), timeout=5)
    failed = robot.motion(motion["id"])
    assert failed["status"] == "aborted" and failed["firmware_status"] == "aborted"
    observed = robot.wait_result(motion, timeout=2)
    assert observed["status"] == "aborted" and observed["motion"] == failed
    source = failed["driver_failure"]["first_repeat"]
    assert source["reason"] == "source_timestamp_frozen" and source["robot_mode"] == 7
    assert (
        source["device_delta_ms"] == 0 and source["feedback_generation"] == s["feedback_generation"]
    )
    assert "时间戳重复" in failed["error"]
    assert robot.query_state()["last_fault"]["driver_failure"] == failed["driver_failure"]
    wait(
        lambda: robot.query_state()["connected"]
        and not robot.query_state()["ros2_control"]["stopping"]
    )
    web.stop()
    assert not robot.query_state().get("stop_candidate")
    if case == "outside":
        device.disable_wrist_shift = 0.02  # outside the approved stopped corridor
    else:
        device.disable_wrist_shift = 0.0022  # observed shift of about 0.126 degrees
    web.disable()
    if case == "outside":
        wait(
            lambda: robot.query_state()["timestamp_ms"]
            - robot.query_state()["last_disable"]["after_ms"]
            >= 200
        )
        state = robot.query_state()
        assert not state.get("stop_candidate") and state["rearm_outside_anchor"]
        assert state["fine_anchor"] == s["fine_anchor"] and state["wide_anchor"] == s["wide_anchor"]
        return
    wait(lambda: robot.query_state().get("stop_candidate"))
    stopped = robot.query_state()
    candidate = stopped["stop_candidate"]
    assert stopped["timestamp_ms"] - candidate["disabled_ms"] >= 120
    assert stopped["rearm_outside_anchor"] and candidate["motion_id"] == motion["id"]
    assert candidate["positions"] == pytest.approx(device.q)
    assert candidate["held_positions"][3] == pytest.approx(0.115)
    assert candidate["positions"][3] == pytest.approx(0.1172)
    assert candidate["positions"] != motion["positions"]
    with pytest.raises(RuntimeError):
        web._request("POST", "enable", {"workspace_confirmed": True})

    def adopt(item, confirmed=True):
        return web._request("POST", "control/adopt-stop", dict(candidate=item, confirmed=confirmed))

    with pytest.raises(RuntimeError):
        adopt(candidate, False)
    with pytest.raises(RuntimeError):
        adopt(dict(candidate, positions=motion["positions"]))
    before = list(device.log)
    if case in ("drift", "duplicate", "takeover", "reconnect"):
        if case == "drift":
            device.q[3] += 0.003
        elif case == "duplicate":
            device.freeze = True
        elif case == "reconnect":
            device.drop = True
        else:
            device.mode = 6
        try:
            wait(lambda: robot.query_state().get("stop_candidate") is None, timeout=1.0)
        finally:
            device.freeze = False
            device.drop = False
            device.mode = 4
            device.q[3] = candidate["positions"][3]
        wait(lambda: robot.query_state()["connected"] and robot.query_state()["robot_mode"] == 4)
        if case == "reconnect":
            assert robot.query_state()["feedback_generation"] > candidate["feedback_generation"]
        with pytest.raises(RuntimeError):
            adopt(candidate)
        assert robot.query_state()["fine_anchor"] == s["fine_anchor"]
        assert robot.query_state()["rearm_outside_anchor"]
        assert device.log == before
        return
    if case == "browser":
        from playwright.sync_api import sync_playwright

        with sync_playwright() as pw:
            browser = pw.chromium.launch(args=["--disable-webgl"])
            try:
                page = browser.new_page()
                page.set_default_timeout(5000)
                page.goto(web.url)
                page.locator("#stop-review").wait_for()
                assert page.locator("#enable").is_disabled()
                assert page.locator("#adopt-stop").is_enabled()
                page.locator("#adopt-stop").click()
                page.locator("#confirm-stop-reference [value=cancel]").click()
                assert robot.query_state()["stop_candidate"] == candidate
                page.locator("#adopt-stop").click()
                page.wait_for_timeout(350)
                page.locator("#accept-stop-reference").click()
                page.wait_for_function(
                    "()=>document.querySelector('#result').textContent.includes('已采用实测停点')"
                )
                assert page.locator("#stop-review").is_hidden()
            finally:
                browser.close()
    elif case == "ros":
        with pytest.raises(RuntimeError):
            robot.adopt_verified_stop(candidate, confirmed=False)
        assert robot.adopt_verified_stop(candidate, confirmed=True)["adopted"]
    else:
        assert adopt(candidate)["adopted"]
    wait(lambda: not robot.query_state()["rearm_outside_anchor"])
    state = robot.query_state()
    assert not state["enabled"] and not state["command_ready"] and not state["motion"]
    assert state["fine_anchor"] == pytest.approx(device.q)
    assert state["wide_anchor"] == s["wide_anchor"]
    with pytest.raises(RuntimeError):
        adopt(candidate)
    assert before == device.log
    assert robot.motion(motion["id"]) == failed and not robot.query_state()["enabled"]
    assert sum(cmd.startswith("JointMovJ") for _, cmd in device.log) == 1
    if case == "ros":
        assert robot.enable()["command_ready"]
        assert sum(cmd.startswith("JointMovJ") for _, cmd in device.log) == 1
        with pytest.raises(RuntimeError):
            robot.move_wide_joint(4, 0.13, start_state=s, speed_j=1)
        fresh = robot.query_state()
        new = robot.move_wide_joint(4, 0.13, start_state=fresh, speed_j=1)
        wait(lambda: device.mode == 7)
        device.q = new["positions"].copy()
        device.mode = 5
        assert robot.wait(new, timeout=4)["status"] == "succeeded"
        assert robot.motion(motion["id"]) == failed
        assert sum(cmd.startswith("JointMovJ") for _, cmd in device.log) == 2
        robot.stop()
        robot.disable()


@pytest.mark.parametrize("first", ["ros-wide", "browser-fine"])
def test_already_powered_first_motion_needs_no_enable(wide_dashboard, first):
    from contextlib import ExitStack

    device, robot, web = wide_dashboard
    device.mode = 7
    wait(lambda: robot.query_state()["robot_mode"] == 7)
    assert not robot.query_state()["command_ready"]
    with pytest.raises(RuntimeError):
        robot.movej([0.1, 0.6, 0.101, 0.2])
    device.mode = 5
    wait(lambda: robot.query_state()["attach_pending"])
    start = robot.query_state()
    assert start["external_power"] and start["command_ready"]
    from dobot_control.trial import trial

    assert trial(robot, "hardware", False)["already_enabled"]
    assert not start["ros2_control"]["armed"] and not start["wide_anchor"]
    assert not start["ros2_control"]["application_watchdog"]
    with pytest.raises(RuntimeError):
        robot.movej([0.1, 0.6, 0.190, 0.2])
    assert not device.log and robot.query_state()["attach_pending"]
    with ExitStack() as stack:
        if first == "ros-wide":
            task = robot.move_wide_joint(3, 0.11, start_state=start)
        else:
            if os.getenv("ROBOT_TEST_BROWSER") != "1":
                pytest.skip("Chromium not requested")
            from playwright.sync_api import sync_playwright

            pw = stack.enter_context(sync_playwright())
            browser = pw.chromium.launch(args=["--disable-webgl"])
            stack.callback(browser.close)
            page = browser.new_page()
            page.set_default_timeout(6000)
            posts = []
            page.on("request", lambda r: posts.append(r.url) if r.method == "POST" else None)
            page.goto(web.url)
            page.wait_for_function(
                "()=>!document.querySelector('#plus')?.disabled && document.querySelector('#plus')!==null"
            )
            assert page.locator("#enable").is_hidden() and not posts and not device.log
            page.locator("#joint-wide").click()
            page.locator("#wide-target").fill("125")
            device.freeze = True
            try:
                page.wait_for_timeout(300)
                assert page.locator("#wide-target").is_visible()
                assert page.locator("#wide-execute").is_disabled()
                assert page.locator("#connection").text_content() == "已连接"
            finally:
                device.freeze = False
            page.wait_for_function("()=>!document.querySelector('#wide-execute').disabled")
            assert page.locator("#wide-target").input_value() == "125"
            assert not posts and not device.log
            page.locator("#joint-fine").click()
            with page.expect_response("**/api/movej") as reply:
                page.locator("#plus").click()
            assert reply.value.ok, reply.value.text()
            task = reply.value.json()
            assert posts == [web.url + "/api/movej"]
        wait(lambda: device.mode == 7)
        device.q = task["positions"].copy()
        device.mode = 5
        assert robot.wait(task, timeout=4)["status"] == "succeeded"
        current = web.state()
        assert not current["external_power"] and current["ros2_control"]["armed"]
        assert current["wide_anchor"] == pytest.approx(start["positions"])
        assert sum(cmd.startswith("JointMovJ") for _, cmd in device.log) == 1
        assert not any(
            cmd in ("EnableRobot()", "DisableRobot()", "ResetRobot()") for _, cmd in device.log
        )
        web.stop()
        assert not robot.query_state()["command_ready"]
        with pytest.raises(RuntimeError):
            robot.movej(start["positions"])
        assert robot.enable()["command_ready"]
        robot.disable()
        assert not any(cmd == "EnableRobot()" for _, cmd in device.log)


def test_trial_with_already_enabled_drive_preserves_power(wide_dashboard):
    from dobot_control.trial import trial

    device, robot, web = wide_dashboard
    device.vertical_fixture = True
    device.mode = 5
    wait(lambda: robot.query_state()["attach_pending"])
    report = trial(robot, "hardware", True)
    assert report["already_enabled"] and report["measured"][-1] == pytest.approx(report["start"])
    assert robot.query_state()["command_ready"]
    assert sum(cmd.startswith("JointMovJ") for _, cmd in device.log) == 2
    assert not any(
        cmd in ("EnableRobot()", "DisableRobot()", "ResetRobot()") for _, cmd in device.log
    )
    web.stop()
    web.disable()


def test_idle_freeze_after_arrival_preserves_completed_motion(wide_dashboard):
    """A later feedback fault belongs to the idle controller, not the prior move."""
    device, robot, web = wide_dashboard
    robot.enable()
    goal = list(device.q)
    goal[2] += 0.001
    task = robot.movej(goal)
    wait(lambda: device.mode == 7)
    device.q = goal
    device.mode = 5
    completed = robot.wait(task, timeout=4)
    before = robot.query_state()
    assert completed["status"] == before["firmware_motion"]["status"] == "succeeded"
    assert not before["motion"] and before["ros2_control"]["armed"]
    device.freeze = True
    try:
        time.sleep(0.30)
        short = robot.query_state()
        assert short["feedback_frozen"] and short["feedback_age"] >= 0.2
        assert short["connected"] and not short["errors"] and not short["recovery_required"]
        assert web.state()["connected"] and short["last_fault"] is None
    finally:
        device.freeze = False
    wait(lambda: not robot.query_state()["feedback_frozen"])
    recovered = robot.query_state()
    assert recovered["command_ready"] and not recovered["feedback_issue"]
    assert recovered["feedback_generation"] == before["feedback_generation"]
    device.freeze = True
    try:
        time.sleep(0.58)
    finally:
        device.freeze = False

    def recovered_stream():
        s = robot.query_state()
        return (
            s["feedback_generation"] == before["feedback_generation"]
            and s["connected"]
            and s["stop_unconfirmed"]
            and not s["ros2_control"]["stopping"]
        )

    wait(recovered_stream, timeout=6)
    failed = robot.query_state()
    assert failed["recovery_required"] and not failed["command_ready"]
    assert failed["last_fault"]["motion_id"] is None
    assert failed["feedback_issue"]["reason"] == "source_timestamp_frozen"
    assert web.motion(task["id"]) == completed
    assert failed["firmware_motion"] == before["firmware_motion"]
    robot.stop()
    assert not robot.query_state()["recovery_required"]
    robot.disable()
    assert sum(cmd.startswith("JointMovJ") for _, cmd in device.log) == 1


def test_clean_release_then_external_jog_uses_a_new_measured_fine_start(wide_dashboard):
    device, robot, web = wide_dashboard
    web._request("POST", "enable", {"workspace_confirmed": True})
    first = robot.query_state()
    web.stop()
    web.disable()
    released = robot.query_state()
    assert released["hardware_anchor"] is None and released["fine_anchor"] is None
    assert released["last_disable"]["previous_fine_anchor"] == first["fine_anchor"]
    assert released["wide_anchor"] == first["wide_anchor"]

    # Simulate a deliberate change of J4 by an external operator, not a
    # following error. A previous fine step cannot constrain a new fine session.
    device.mode = 11
    device.q[3] += 0.18
    wait(lambda: robot.query_state()["robot_mode"] == 11)
    device.mode = 5
    wait(lambda: robot.query_state()["attach_pending"])
    before = list(device.log)
    assert robot.query_state()["command_ready"] and before == device.log
    device.mode = 4
    device.q[3] = 2.1  # outside the old cumulative window but within model limits
    wait(lambda: not robot.query_state()["enabled"] and robot.query_state()["positions"][3] > 2.0)
    assert not robot.query_state()["outside_workcell"] and before == device.log
    assert robot.enable()["hardware_anchor"] == pytest.approx(device.q)
    robot.stop()
    robot.disable()
    device.q[3] = 0.38
    wait(lambda: abs(robot.query_state()["positions"][3] - 0.38) < 1e-5)
    current = robot.enable()
    assert current["hardware_anchor"] == pytest.approx(device.q)
    assert current["wide_anchor"] == first["wide_anchor"]
    assert not any(port == 30003 for port, _ in device.log)
    rejected = robot.submit_movej([0.1, 0.6, 0.1, 7.0])
    assert rejected["status"] == "rejected"
    assert robot.query_state()["command_ready"]
    reverse = robot.movej([0.1, 0.6, 0.1, 0.37])
    wait(lambda: device.mode == 7)
    device.q[3] = 0.37
    device.mode = 5
    assert robot.wait_result(reverse, timeout=3)["status"] == "succeeded"
    robot.stop()
    robot.disable()
    assert sum(cmd.startswith("JointMovJ") for _, cmd in device.log) == 1


def test_wide_handoff_single_axis_and_cancel(wide_dashboard):
    from robot_application_toolkit.client import RobotClient

    device, robot, web = wide_dashboard

    def payload(axis, pos):
        s = robot.query_state()
        return dict(
            axis=axis,
            position=pos,
            start=s["positions"],
            frames_revision=s["frames"]["revision"],
            feedback_generation=s["feedback_generation"],
            anchor=s["wide_joint"]["anchor"],
        )

    def send(body):
        return web._request("POST", "wide-joint", body)

    web._request("POST", "enable", {"workspace_confirmed": True})
    for invalid in (
        payload(1, 0.65),
        payload(3, 0.2),
        dict(payload(3, 0.16), frames_revision=99),
        dict(payload(4, 1.0), start=[0.1, 0.6, 0.12, 0.2]),
    ):
        with pytest.raises(RuntimeError):
            send(invalid)
    with pytest.raises(RuntimeError):
        web.movej([0.1, 0.6, 0.16, 0.2])
    assert not any(p == 30003 for p, _ in device.log)
    for axis, target in [
        (3, 0.16),
        (4, 1.2),
        (4, 0.2),
        (1, 0.4),
        (1, 0.1),
        (2, 0.85),
        (2, 0.6),
        (3, 0.1),
    ]:
        data = payload(axis, target)
        motion = send(data)
        assert motion["kind"] == "wide_joint"
        with pytest.raises(RuntimeError):
            send(data)
        wait(lambda: device.mode == 7)
        goal = device.q.copy()
        goal[axis - 1] = target
        device.q = goal
        device.mode = 5
        assert web.wait(motion, timeout=4.0)["status"] == "succeeded"
        assert robot.query_state()["hardware_anchor"] == pytest.approx(goal)
        assert robot.query_state()["wide_joint"]["anchor"] == pytest.approx([0.1, 0.6, 0.1, 0.2])
    count = sum(cmd.startswith("JointMovJ") for _, cmd in device.log)
    assert count == 8
    # Stop immediately after acceptance, before a new port submission.
    # Block Sync long enough to exercise cancellation even on slow CI.
    device.sync_delay = 0.25
    motion = send(payload(3, 0.16))
    RobotClient(web.url).stop()
    assert robot.motion(motion["id"])["status"] == "cancelled"
    time.sleep(0.35)
    assert sum(cmd.startswith("JointMovJ") for _, cmd in device.log) == count
    assert not robot.query_state()["command_ready"]
    web.disable()


def test_installed_workspace_moves_across_original_anchor(tmp_path):
    """Only the socket fixture can receive targets; exercise the installed launch file."""
    import json
    from dobot_control.client import M1RosClient

    assert os.getenv("ROBOT_TEST_ROS") == "1" and os.getenv("ROS_LOCALHOST_ONLY") == "1"
    assert os.environ["ROS_DOMAIN_ID"] not in ("0", "42")
    host = "127.0.0.1"
    spec = dict(
        model="M1 Pro",
        host=host,
        revision="loopback-v1",
        tool="flange",
        cells_si=[dict(lower=[-0.85, 0.45, 0.09, -3.0], upper=[1.0, 1.3, 0.21, 3.0])],
    )
    profile = tmp_path / "workspace.json"
    profile.write_text(json.dumps(spec))
    ns = "/m1_survey_" + uuid.uuid4().hex[:8]
    with firmware() as device:
        proc = subprocess.Popen(
            [
                "ros2",
                "launch",
                "dobot_control",
                "control.launch.py",
                "namespace:=" + ns,
                "backend:=hardware",
                "host:=" + host,
                "allow_motion:=true",
                "wide_motion:=true",
                "workspace_file:=" + str(profile),
            ],
            start_new_session=True,
            env=dict(os.environ, XDG_STATE_HOME=str(tmp_path)),
            cwd=tmp_path,
        )
        try:
            with M1RosClient(ns, timeout=8) as robot:
                assert "wide_joint" in robot.info()["capabilities"]
                assert robot.query_state()["wide_joint"]["workspace_revision"] == spec["revision"]
                assert not device.log
                robot.enable()

                def send(axis, position, speed=None):
                    return robot.move_wide_joint(
                        axis, position, start_state=robot.query_state(), speed_j=speed
                    )

                with pytest.raises(RuntimeError):
                    send(1, 0.65)  # larger than a single jog step
                with pytest.raises(RuntimeError):
                    send(3, 0.155, 1)  # too far at this ratio
                with pytest.raises(RuntimeError):
                    send(3, 0.095, 6)  # J3 down cap is lower than up
                with pytest.raises(RuntimeError):
                    robot.move_wide_joint(
                        3, 0.155, start_state=dict(robot.query_state(), instance_id="other")
                    )
                assert not any(port == 30003 for port, _ in device.log)
                for axis, value in [
                    (1, 0.45),  # explicitly permitted at 100 mm
                    (3, 0.155),
                    (1, 0.8),
                    (2, 0.9),
                    (4, 1.55),
                    (4, 2.8),
                    (3, 0.195),
                ]:
                    speed = 9 if axis == 3 and value == 0.155 else None
                    task = send(axis, value, speed)
                    wait(lambda: device.mode == 7)
                    if speed:
                        assert task["speed_j"] == speed
                        assert "SpeedJ=9,AccJ=5" in device.log[-1][1]
                    device.q = task["positions"].copy()
                    device.mode = 5
                    assert robot.wait(task, timeout=4)["status"] == "succeeded"
                with pytest.raises(RuntimeError):
                    send(1, 1.01)  # beyond the cell, despite being within one step
                assert robot.query_state()["command_ready"]
                robot.stop()
                robot.disable()
                assert sum(cmd.startswith("JointMovJ") for _, cmd in device.log) == 7
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
            assert proc.wait(timeout=8) == 0
