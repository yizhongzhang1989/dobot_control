"""Exercise PTP through a real manager with the wire fixture on 127.0.0.1 only."""

import os
import time

import pytest

from dobot_control import model as m
from loopback import wait

browser_only = pytest.mark.skipif(
    os.getenv("ROBOT_TEST_BROWSER") != "1", reason="Chromium not requested"
)


@browser_only
@pytest.mark.parametrize("wide_dashboard", [True], indirect=True)
def test_movl_limit_alarm_is_distinct_from_ik_failure_and_never_replayed(wide_dashboard):
    from playwright.sync_api import sync_playwright

    device, robot, web = wide_dashboard
    device.q = m.si([-0.697769, 4.121027, 127.524109, -32.467346])
    wait(lambda: m.near(robot.query_state()["positions"], device.q))
    robot.enable()
    with sync_playwright() as pw:
        browser = pw.chromium.launch(args=["--disable-webgl"])
        try:
            page = browser.new_page()
            page.set_default_timeout(6000)
            page.goto(web.url)
            page.locator("[data-motion=tcp]").click()
            page.locator("#copy-pose").click()
            page.locator("#cart-target-0").fill("270.026885")
            page.locator("#cart-preview").click()
            page.wait_for_function("()=>!document.querySelector('#execute-cart').disabled")
            assert "0.26 mm" in page.locator("#tcp-summary").inner_text()
            assert not any(port == 30003 for port, _ in device.log)
            with page.expect_response("**/api/movel") as reply:
                page.locator("#execute-cart").click()
            admission = reply.value.json()
            motion = admission["id"]
            wait(lambda: device.mode == 7)
            # The first independent alarm read can fail during a firmware stop.
            device.dashboard_override["GetErrorID()"] = "invalid"
            device.alarm_enabled = device.reject_stop = True
            device.mode = 9
            wait(lambda: robot.motion(motion)["status"] == "aborted")
            device.dashboard_override["GetErrorID()"] = "[[18],[],[],[],[],[]]"
            wait(
                lambda: (robot.query_state().get("controller_alarm") or {}).get("groups")
                == [[18], [], [], [], [], []]
            )
            page.wait_for_function(
                "()=>document.querySelector('#warning').textContent.includes('目标位置触发关节限位')"
            )
            assert "0.26 mm" in page.locator("#warning").inner_text()
            assert page.locator("#execute-cart").is_disabled()
            assert robot.query_state()["controller_alarm"]["groups"][0] == [18]
            result = wait(
                lambda: (
                    r
                    if (r := web._request("GET", "tcp-sequences/" + admission["plan_id"]))[
                        "terminal"
                    ]
                    else None
                )
            )
            assert result["action_status"] == 6 and result["status"] == "aborted"
            assert result["error"] and not result["stop_confirmed"]
            assert sum(cmd.startswith("MovL(") for _, cmd in device.log) == 1
            assert not any(
                cmd.startswith(("JointMovJ(", "ClearError(", "Continue(")) for _, cmd in device.log
            )
        finally:
            browser.close()
            device.reject_stop = False
            device.mode = 5
            device.dashboard_override.clear()
            wait(lambda: robot.query_state()["robot_mode"] == 5)
            robot.stop()
            robot.disable()


@browser_only
@pytest.mark.parametrize("wide_dashboard", [True], indirect=True)
def test_dashboard_hand_guidance_discards_draft_and_tracks_release(wide_dashboard):
    from playwright.sync_api import sync_playwright

    device, robot, web = wide_dashboard
    robot.enable()
    with sync_playwright() as pw:
        browser = pw.chromium.launch(args=["--disable-webgl"])
        try:
            page = browser.new_page()
            page.set_default_timeout(5000)
            page.goto(web.url)
            page.locator("#point-j1").fill("42")
            page.locator("#point-preview").click()
            page.wait_for_function("()=>!document.querySelector('#point-execute').disabled")
            wire = list(device.log)
            device.mode = 6
            page.wait_for_function("()=>document.querySelector('#mode').textContent==='拖动中'")
            assert page.locator("#point-execute").is_disabled()
            assert page.locator("#enable").is_hidden()
            assert page.locator("#warning").is_hidden()
            device.q = m.si([-4, -62, 121, -32])
            page.wait_for_function("()=>Number(document.querySelector('#point-j1').value)===-4")
            device.mode = 5
            page.wait_for_function(
                "()=>document.querySelector('#command-state').textContent==='可发送运动指令'"
            )
            assert page.locator("#point-execute").is_disabled()
            assert page.locator("#warning").is_hidden()
            assert device.log == wire
            page.locator("#point-j1").fill("-5")
            with page.expect_response("**/api/point-preview") as response:
                page.locator("#point-preview").click()
            assert response.value.json()["start"] == pytest.approx(device.q)
            page.locator("#disable").click()
            wait(lambda: not robot.query_state()["enabled"])
            assert sum(c == "DisableRobot()" for _, c in device.log) == 1
            assert not any(port == 30003 for port, _ in device.log)
        finally:
            browser.close()
            device.mode = 5
            if robot.query_state()["enabled"]:
                robot.stop()
                robot.disable()


@pytest.mark.parametrize("wide_dashboard", [True], indirect=True)
@pytest.mark.parametrize("case", ["finish", "lost_pulse", "stop_staged"])
@pytest.mark.parametrize("explicit_acceleration", [False, True], ids=["legacy", "acceleration"])
def test_linear_path_one_claim_measured_turns_and_no_replay(
    wide_dashboard, case, explicit_acceleration
):
    device, robot, _ = wide_dashboard
    robot.enable()
    try:
        start = device.q.copy()
        goal = start.copy()
        goal[2] -= 0.01
        assert robot.info()["linear_path_limits"]["max_speed_l"] == 100
        rates = [100, 1, 30, 100]
        accelerations = [100, 35, 1, 100] if explicit_acceleration else [3, 5, 3, 5]
        assert robot.info()["linear_path_limits"]["acc_l_selectable"] is True
        for bad in (0, 101, None, True, 50.0):
            with pytest.raises((RuntimeError, ValueError)):
                robot.preview_lines(
                    [
                        dict(positions=goal, speed=10, acceleration=bad),
                        dict(positions=start, speed=10, acceleration=30),
                    ]
                )
        assert not any(c.startswith("MovL(") for _, c in device.log)
        plan = robot.preview_lines(
            [
                dict(positions=q, speed=s, **({"acceleration": a} if explicit_acceleration else {}))
                for q, s, a in zip([goal, start, goal, start], rates, accelerations, strict=True)
            ]
        )
        assert [r["speed_l"] for r in plan["planned_ratios"]] == rates
        assert [r["acc_l"] for r in plan["planned_ratios"]] == accelerations
        receipt = robot.submit_lines(plan)
        assert receipt["status"] == "accepted", receipt
        mid = receipt["motion_id"]
        wait(lambda: device.mode == 7)
        if case == "lost_pulse":
            wait(lambda: robot.motion(mid)["status"] == "aborted")
            assert "heartbeat" in robot.motion(mid)["error"]
            assert device.mode == 5
            assert sum(c.startswith("MovL(") for _, c in device.log) == 1
            return
        seen = []
        for i, q in enumerate([goal, start, goal, start]):
            wait(lambda: device.mode == 7)
            device.q = q.copy()
            device.q[2] += 0.001 if i % 2 == 0 else -0.001
            for _ in range(5):
                report = robot.pulse_lines(mid, len(seen))
                assert report["status"] == "running", report
                seen.extend(report["completed"])
                time.sleep(0.045)
            assert sum(c.startswith("MovL(") for _, c in device.log) == i + 1
            if case == "stop_staged":
                assert sum(c.startswith("InverseSolution(") for _, c in device.log) == 2
                robot.stop()
                device.q = q
                time.sleep(0.2)
                assert robot.motion(mid)["status"] != "succeeded"
                assert sum(c.startswith("MovL(") for _, c in device.log) == 1
                return
            device.q = q
            device.mode = 5
        wait(lambda: robot.motion(mid)["status"] != "running")
        report = robot.pulse_lines(mid, len(seen))
        seen.extend(report["completed"])
        assert report["status"] == "succeeded", report
        assert len(seen) == 4
        commands = [c for _, c in device.log if c.startswith("MovL(")]
        for row, speed, acc, command in zip(seen, rates, accelerations, commands, strict=True):
            assert f"AccL={acc}," in command
            assert f"SpeedL={speed}," in command
            measured = row["measured_speeds"]
            assert measured["source"] == "30004" and measured["samples"] > 0
            assert measured["override_seen"] is True
            assert measured["speed_l"] == speed
            assert measured["acc_l"] == acc
        assert all(
            m.near(row["positions"], q)
            for row, q in zip(seen, [goal, start, goal, start], strict=True)
        )
        assert robot.submit_lines(plan)["status"] == "rejected"
        assert sum(c.startswith("MovL(") for _, c in device.log) == 4
        assert sum(c == "Sync()" for _, c in device.log) == 2
        # The verification client releases a powered drive after a complete path.
        # A second client can issue a fresh reviewed point without enabling again.
        target = start.copy()
        target[2] += 0.01
        stale = robot.preview_point(pose=m.fk(target), speed_j=10)
        stopped = robot.stop()
        assert stopped["enabled"] and not stopped["command_ready"]
        wait(lambda: robot.query_state()["attach_pending"])
        wire = list(device.log)
        with robot.scoped() as operator:
            assert operator.submit_point(stale)["status"] == "rejected"
            fresh = operator.preview_point(pose=m.fk(target), speed_j=10)
            receipt = operator.submit_point(fresh)
            assert receipt["status"] == "accepted", receipt
            arrivals(device, operator, receipt["motion"], fresh)
        assert not any(
            c.startswith(("EnableRobot(", "DisableRobot(", "Continue("))
            for _, c in device.log[len(wire) :]
        )
    finally:
        device.mode = 5
        robot.stop()
        robot.disable()


@browser_only
@pytest.mark.parametrize("wide_dashboard", ["jog"], indirect=True)
@pytest.mark.parametrize("kind", ["point", "tcp", "wide", "jog", "jog_tap"])
def test_dashboard_new_command_after_another_client_stops(wide_dashboard, kind):
    from playwright.sync_api import expect, sync_playwright

    device, robot, web = wide_dashboard
    robot.enable()
    robot.stop()
    wait(lambda: robot.query_state()["attach_pending"])
    wire = list(device.log)
    with sync_playwright() as pw:
        browser = pw.chromium.launch(args=["--disable-webgl"])
        page = browser.new_page()
        page.set_default_timeout(6000)
        errors = []
        page.on("pageerror", lambda e: errors.append(str(e)))
        try:
            page.goto(web.url)
            expect(page.locator("#command-state")).to_have_text("已停止 · 可发送新指令")
            expect(page.locator("#enable")).to_be_hidden()
            state = robot.query_state()
            assert not state["ros2_control"]["armed"] and not state["command_ready"]
            assert not any(
                cmd.startswith(("EnableRobot(", "MovL(", "JointMovJ(", "MoveJog("))
                for _, cmd in device.log[len(wire) :]
            )
            if kind in ("jog", "jog_tap"):
                page.locator("#joint-fine").click()
                page.locator("#jog-mode").select_option("hold")
                if kind == "jog_tap":
                    # Releasing during attachment cannot become a delayed jog.
                    page.locator("#plus").click()
                    page.wait_for_timeout(500)
                    assert not robot.query_state()["streaming"]
                    assert not any(c.startswith("MoveJog(") for _, c in device.log[len(wire) :])
                    assert not errors
                    return
                page.locator("#plus").hover()
                page.mouse.down()
                try:
                    wait(lambda: device.mode == 11)
                except AssertionError:
                    pytest.fail(
                        str(
                            (
                                page.locator("#result").inner_text(),
                                robot.query_state().get("events"),
                                device.log[len(wire) :],
                            )
                        )
                    )
                page.wait_for_timeout(150)
                page.mouse.up()
                wait(lambda: not robot.query_state()["streaming"] and device.mode == 5)
                assert any(c == "MoveJog(J3+)" for _, c in device.log[len(wire) :])
            elif kind == "wide":
                page.locator("#joint-wide").click()
                page.locator("#wide-target").fill("110")
                with page.expect_response("**/api/wide-joint") as reply:
                    page.locator("#wide-execute").click()
                assert reply.value.ok, reply.value.text()
                task = reply.value.json()
                wait(lambda: device.mode == 7)
                device.q = task["positions"].copy()
                device.mode = 5
                assert robot.wait_result(task, timeout=2)["status"] == "succeeded"
            else:
                if kind == "point":
                    page.locator("#joint-point").click()
                    page.locator("#point-j3").fill("110")
                    check, execute, operation = "#point-preview", "#point-execute", "movej"
                else:
                    page.locator('[data-motion="tcp"]').click()
                    page.locator("#copy-pose").click()
                    page.get_by_role("button", name="Z +", exact=True).click()
                    check, execute, operation = "#cart-preview", "#execute-cart", "movel"
                with page.expect_response("**/api/point-preview") as reply:
                    page.locator(check).click()
                assert reply.value.ok, reply.value.text()
                preview = reply.value.json()
                with page.expect_response("**/api/" + operation) as reply:
                    page.locator(execute).click()
                assert reply.value.ok, reply.value.text()
                arrivals(device, robot, reply.value.json(), preview)
            assert not errors
            assert not any(
                c.startswith(("EnableRobot(", "DisableRobot(", "Continue("))
                for _, c in device.log[len(wire) :]
            )
        finally:
            browser.close()
            device.mode = 5
            robot.stop()
            robot.disable()


@pytest.mark.parametrize("wide_dashboard", [True], indirect=True)
def test_guidance_after_stop_accepts_only_a_new_review_at_the_released_pose(wide_dashboard):
    device, robot, web = wide_dashboard
    robot.enable()
    try:
        first = robot.preview_point(positions=[0.15, 0.8, 0.12, 0.25], speed_j=10)
        arrivals(device, robot, robot.submit_point(first)["motion"], first)
        before = robot.stop()
        old = robot.preview_point(positions=[0.2, 0.8, 0.12, 0.25], speed_j=10)
        wire = list(device.log)
        for q in ([-0.075, -1.093, 0.121, -0.567], [-0.2, -0.95, 0.14, -0.45]):
            device.mode = 6
            wait(lambda: robot.query_state()["physical_teach"]["active"])
            device.target_override = device.q.copy()
            device.q = q
            device.mode = 5
            wait(lambda: m.near(robot.query_state()["positions"], q))
            time.sleep(0.16)
            assert robot.query_state()["rearm_outside_anchor"]
            device.target_override = None
            wait(lambda: robot.query_state()["attachable"])
            released = robot.query_state()
            assert not released["rearm_outside_anchor"]
            assert released["fine_anchor"] == pytest.approx(q)
            assert released["wide_anchor"] == before["wide_anchor"]
            assert released["stop_latched"] and not released["command_ready"]
            assert not released["ros2_control"]["armed"] and not released["errors"]
            wait(lambda: web.state()["fine_anchor"] == pytest.approx(q))
        assert device.log == wire
        robot.enable()
        assert robot.submit_point(old)["status"] == "rejected"
        target = device.q.copy()
        target[2] += 0.001
        new = robot.preview_point(pose=m.fk(target), speed_j=1)
        assert new["start"] == pytest.approx(device.q)
        arrivals(device, robot, robot.submit_point(new)["motion"], new)
        commands = [cmd for _, cmd in device.log[len(wire) :]]
        assert commands.count("ResetRobot()") == 1
        assert sum(cmd.startswith("MovL(") for cmd in commands) == 1
        assert not any(
            cmd.startswith(("EnableRobot(", "Continue(", "JointMovJ(")) for cmd in commands
        )
    finally:
        device.target_override = None
        device.mode = 5
        robot.stop()
        robot.disable()


@pytest.mark.parametrize("wide_dashboard", [True], indirect=True)
def test_idle_hand_guidance_after_jtc_rebases_without_firmware_writes(wide_dashboard):
    device, robot, web = wide_dashboard
    robot.enable()
    try:
        first = robot.preview_point(positions=[0.15, 0.8, 0.12, 0.25], speed_j=10)
        task = robot.submit_point(first)["motion"]
        arrivals(device, robot, task, first)
        before = robot.query_state()
        assert before["ros2_control"]["claimed"]
        old = robot.preview_point(positions=[0.2, 0.8, 0.12, 0.25], speed_j=10)
        wire = list(device.log)
        device.mode = 6
        wait(lambda: (s := web.state())["mode"] == "drag" and not s["ros2_control"]["claimed"])
        device.q = [-0.075, -1.093, 0.121, -0.567]
        wait(lambda: m.near(robot.query_state()["positions"], device.q))
        time.sleep(0.25)
        dragging = robot.query_state()
        assert dragging["physical_teach"]["active"] and not dragging["command_ready"]
        assert not dragging["errors"] and not dragging["stop_unconfirmed"]
        assert dragging["takeover_generation"] == before["takeover_generation"] + 1
        with pytest.raises(RuntimeError):
            robot.movej(first["positions"])
        device.mode = 5
        wait(lambda: robot.query_state()["command_ready"])
        current = robot.query_state()
        assert current["hardware_anchor"] == pytest.approx(device.q)
        assert not current["physical_teach"]["pending"] and not current["errors"]
        assert robot.motion(task["id"])["status"] == "succeeded"
        assert robot.submit_point(old)["status"] == "rejected"
        assert device.log == wire
        # A second drag with no controller claimed must also invalidate
        # the previous start. Idle mode alone is not evidence of a hold.
        device.mode = 6
        wait(lambda: robot.query_state()["physical_teach"]["active"])
        device.target_override = device.q.copy()
        device.q = [-0.2, -0.95, 0.14, -0.45]
        device.mode = 5
        wait(lambda: robot.query_state()["robot_mode"] == 5)
        time.sleep(0.16)
        assert not robot.query_state()["command_ready"]
        device.target_override = None
        wait(lambda: robot.query_state()["command_ready"])
        released = robot.query_state()
        assert released["takeover_generation"] == before["takeover_generation"] + 2
        assert released["hardware_anchor"] == pytest.approx(device.q)
        assert device.log == wire
        target = device.q.copy()
        target[2] += 0.001
        move = robot.movej(target)
        wait(lambda: device.mode == 7)
        device.q = target
        device.mode = 5
        assert robot.wait(move, timeout=3)["status"] == "succeeded"
        assert sum(c.startswith("JointMovJ(") for _, c in device.log) == 2
        assert sum(c == "EnableRobot()" for _, c in device.log) == 1
        commands = [cmd for _, cmd in device.log[len(wire) :]]
        assert commands.count("ResetRobot()") == 1
        assert commands.index("ResetRobot()") < commands.index("Sync()")
        assert robot.query_state()["firmware_motion"]["post_drag_reset"]
    finally:
        device.target_override = None
        device.mode = 5
        robot.stop()
        robot.disable()


@pytest.mark.parametrize("wide_dashboard", [True], indirect=True)
def test_drag_queue_reset_rejection_cannot_dispatch_motion(wide_dashboard):
    device, robot, _ = wide_dashboard
    robot.enable()
    try:
        device.mode = 6
        wait(lambda: robot.query_state()["physical_teach"]["active"])
        device.q = [0.2, 0.7, 0.12, 0.4]
        device.mode = 5
        wait(lambda: robot.query_state()["command_ready"])
        review = robot.preview_point(positions=[0.23, 0.7, 0.12, 0.4], speed_j=10)
        device.reject_stop = True
        result = robot.wait_result(robot.submit_point(review), timeout=4)
        assert result["status"] == "aborted"
        assert any(cmd == "ResetRobot()" for _, cmd in device.log)
        assert not any(port == 30003 for port, _ in device.log)
        assert not robot.query_state()["command_ready"]
    finally:
        device.reject_stop = False
        wait(lambda: (s := robot.query_state())["connected"] and not s["ros2_control"]["stopping"])
        robot.stop()
        robot.disable()


@pytest.mark.parametrize("wide_dashboard", [True], indirect=True)
def test_drag_ack_without_start_is_aborted_once_and_next_target_is_independent(wide_dashboard):
    device, robot, web = wide_dashboard
    robot.enable()
    try:
        device.mode = 6
        wait(lambda: robot.query_state()["physical_teach"]["active"])
        device.q = m.si([-50.991174, -0.028125, 186.565247, -32.467957])
        device.mode = 5
        wait(lambda: robot.query_state()["command_ready"])
        assert not any(cmd == "ResetRobot()" for _, cmd in device.log)
        device.ack_without_start = True
        q = device.q.copy()
        q[0] = m.si([14.942, 0, 0, 0])[0]
        review = robot.preview_point(positions=q, speed_j=10, acc_j=5)
        receipt = robot.submit_point(review)
        result = robot.wait_result(receipt, timeout=13)
        assert result["status"] == "aborted", result
        assert "未观察到起动" in result["motion"]["error"]
        assert result["motion"]["post_drag_reset"] and result["motion"]["no_start"]
        wait(lambda: robot.query_state()["command_ready"])
        state = robot.query_state()
        fw = state["firmware_motion"]
        assert fw["acknowledged"] and not fw["start_observed"] and fw["stop_confirmed"]
        assert fw["post_drag_reset"] and fw["status"] == "aborted"
        assert state["enabled"] and not state["errors"] and not state["stop_unconfirmed"]
        assert not state["recovery_required"]
        assert robot.submit_point(review)["status"] == "rejected"
        commands = [cmd for _, cmd in device.log]
        assert sum(cmd.startswith("JointMovJ(") for cmd in commands) == 1
        assert commands.count("ResetRobot()") == 2
        assert not any(cmd in ("Continue()", "ClearError()") for cmd in commands)
        device.ack_without_start = False
        next_goal = device.q.copy()
        next_goal[2] += 0.002
        next_review = robot.preview_point(positions=next_goal, speed_j=10)
        new = robot.submit_point(next_review)
        assert new["status"] == "accepted", new
        arrivals(device, robot, new["motion"], next_review)
        assert web.motion(receipt["motion_id"])["status"] == "aborted"
        assert sum(cmd == "ResetRobot()" for _, cmd in device.log) == 2
        assert sum(cmd.startswith("JointMovJ(") for _, cmd in device.log) == 2
    finally:
        robot.stop()
        robot.disable()


@pytest.mark.parametrize("wide_dashboard", [True], indirect=True)
def test_joint_speed_feedback_is_telemetry_not_a_motion_limit(wide_dashboard):
    device, robot, web = wide_dashboard
    robot.enable()
    q = [0.15, 0.8, 0.1, 0.2]

    def preview(target):
        return web._request("POST", "point-preview", dict(positions=target, speed_j=100, acc_j=100))

    try:
        device.freeze = True
        time.sleep(0.23)
        assert robot.query_state()["feedback_frozen"]
        assert not preview(q)["motion_authorized"]
        assert not any(port == 30003 for port, _ in device.log)
        device.freeze = False
        wait(lambda: not robot.query_state()["feedback_frozen"])
        review = preview(q)
        task = robot.submit_point(review)["motion"]
        wait(lambda: device.mode == 7)
        with pytest.raises(RuntimeError, match="当前运动尚未结束"):
            robot.preview_point(positions=q, speed_j=100)
        # Field incident: J2 at SpeedJ=100 exceeded the old 183.44°/s
        # software threshold while the controller acknowledged the move.
        device.velocity_samples = [[0, 185.33, 0, 0], [0, 184.01, 0, 0]] * 10
        wait(lambda: robot.query_state()["velocities"][1] > 3.2)
        arrivals(device, robot, task, review)
        peak = robot.motion(task["id"])["measured_speeds"]["peak_si"]
        assert m.native(peak)[1] == pytest.approx(185.33)
        goal = [0.1, 0.6, 0.1, 0.2]
        review = preview(goal)
        device.velocity_samples = [[0, -190, 0, 0]] * 20
        second = robot.submit_point(review)["motion"]
        wait(lambda: device.mode == 7)
        wait(lambda: robot.query_state()["velocities"][1] < -3.2)
        arrivals(device, robot, second, review)
        peak = robot.motion(second["id"])["measured_speeds"]["peak_si"]
        assert m.native(peak)[1] == pytest.approx(190)
        assert sum(cmd.startswith("JointMovJ(") for _, cmd in device.log) == 2
        assert not any(cmd == "ResetRobot()" for _, cmd in device.log)
        state = robot.query_state()
        assert state["command_ready"] and not state["errors"] and not state["recovery_required"]
    finally:
        device.freeze = False
        robot.disable()


@pytest.mark.parametrize("wide_dashboard", [True], indirect=True)
@browser_only
def test_faulted_slider_preserves_driver_error_without_review(wide_dashboard):
    from playwright.sync_api import sync_playwright

    device, robot, web = wide_dashboard
    robot.enable()
    with sync_playwright() as pw:
        browser = pw.chromium.launch(args=["--disable-webgl"])
        try:
            page = browser.new_page()
            page.set_default_timeout(5000)
            posts = []
            page.on("request", lambda r: posts.append(r.url) if r.method == "POST" else None)
            page.goto(web.url)
            page.wait_for_selector("#point-j1-range")
            review = robot.preview_point(positions=[0.15, 0.8, 0.1, 0.2], speed_j=100, acc_j=100)
            robot.submit_point(review)
            wait(lambda: device.mode == 7)
            device.dashboard_override["GetErrorID()"] = "[[69],[],[],[],[],[]]"
            device.reject_stop = True
            device.alarm_enabled = True
            device.mode = 9
            page.wait_for_function(
                "()=>document.querySelector('#warning').textContent.includes('J3+')"
            )
            page.locator("#point-j1-range").press("ArrowRight")
            page.wait_for_timeout(150)
            assert not posts
            assert page.locator("#point-preview").is_disabled()
            assert "69" in page.locator("#warning").inner_text()
            assert not robot.query_state()["command_ready"]
            device.reject_stop = False
            device.mode = 5
            wait(lambda: robot.query_state()["robot_mode"] == 5)
            page.locator("#stop").click()
            page.wait_for_function("()=>!document.querySelector('#point-preview').disabled")
            assert not robot.query_state()["errors"]
            assert len([c for _, c in device.log if c.startswith("JointMovJ(")]) == 1
        finally:
            device.reject_stop = False
            browser.close()
            robot.disable()


def arrivals(device, robot, task, review):
    assert len(review["segments"]) == 1
    standard = "plan_id" in task
    assert (task["request"] if standard else task)["positions"] == pytest.approx(
        review["positions"]
    )
    wait(lambda: device.mode == 7, timeout=4)
    cmd = next(cmd for _, cmd in reversed(device.log) if cmd.startswith(("JointMovJ(", "MovL(")))
    args = [float(x) for x in cmd.split("(")[1].split(",")[:4]]
    if review["interpolation"] == "MovL":
        if standard:
            assert (
                task["request"]["sequence_profile"]["execution"]["controller"]
                == "native_command_queue"
            )
        else:
            assert task["controller"] == "forward_position_controller"
        assert (
            cmd.startswith("MovL(")
            and f"User=0,Tool=0,SpeedL={review['speed_l']},AccL={review['acc_l']}," in cmd
        )
        wire = m.ik(
            m.pose(args[0] / 1000, args[1] / 1000, args[2] / 1000, args[3] * m.SCALE[0]),
            device.q,
        )
    else:
        assert task["controller"] == "joint_trajectory_controller"
        assert cmd.startswith("JointMovJ(")
        assert f"SpeedJ={review['speed_j']},AccJ={review['acc_j']}," in cmd
        wire = m.si(args)
    assert wire == pytest.approx(review["positions"], abs=1e-7)
    device.q = wire
    device.mode = 5
    if standard:
        result = wait(
            lambda: (r if (r := robot.motion(task["id"]))["status"] != "running" else None), 3
        )
        assert result["status"] == "succeeded" and result["stop_confirmed"], result
        assert len(result["completed"]) == 1
        assert result["completed"][0]["positions"] == pytest.approx(device.q, abs=1e-7)
        return
    result = robot.wait_result(task, timeout=2)
    assert result["status"] == "succeeded", result
    if review["interpolation"] == "JointMovJ":
        assert result["motion"]["jtc_status"] == "succeeded"
        assert len(result["motion"]["jtc_goal_id"]) == 32
    assert len(result["motion"]["completed"]) == 1
    assert result["motion"]["positions"] == pytest.approx(device.q, abs=1e-7)


@pytest.mark.parametrize("wide_dashboard", [True], indirect=True)
def test_tcp_full_rate_wire_feedback_lowering_and_stop(wide_dashboard):
    device, robot, _ = wide_dashboard
    robot.enable()
    try:
        info = robot.info()
        assert "linear_acceleration" in info["capabilities"]
        assert info["point_limits"]["max_linear_speed"] == 100
        assert info["point_limits"]["max_linear_acceleration"] == 100
        for i, (speed, acc) in enumerate(
            [(1, 1), (15, 30), (30, 50), (50, 30), (75, 60), (100, 100), (30, 12), (1, 1)]
        ):
            goal = device.q.copy()
            goal[2] += 0.01 if i % 2 == 0 else -0.01
            review = robot.preview_point(pose=m.fk(goal), speed_j=speed, acc_l=acc)
            receipt = robot.submit_point(review)
            assert receipt["status"] == "accepted", receipt
            wait(lambda: device.mode == 7)
            wait(
                lambda: robot.query_state()["linear_speed_ratio"] == speed
                and robot.query_state()["linear_acceleration_ratio"] == acc
            )
            arrivals(device, robot, receipt["motion"], review)
            measured = robot.motion(receipt["motion_id"])["measured_speeds"]
            assert measured["samples"] > 0 and measured["override_seen"], measured
            assert (measured["speed_l"], measured["acc_l"]) == (speed, acc)
            assert robot.submit_point(review)["status"] == "rejected"
        goal = device.q.copy()
        goal[2] += 0.01
        review = robot.preview_point(pose=m.fk(goal), speed_j=100, acc_l=100)
        task = robot.submit_point(review)["motion"]
        wait(lambda: device.mode == 7)
        robot.stop()
        assert robot.motion(task["id"])["status"] == "cancelled"
        assert not robot.query_state()["command_ready"]
        assert sum(cmd.startswith("MovL(") for _, cmd in device.log) == 9
        assert robot.submit_point(review)["status"] == "rejected"
    finally:
        device.mode = 5
        robot.stop()
        robot.disable()


@pytest.mark.parametrize("wide_dashboard", [True], indirect=True)
@browser_only
def test_disable_during_browser_point_stops_once_without_waiting_for_arrival(wide_dashboard):
    from playwright.sync_api import sync_playwright

    device, robot, web = wide_dashboard
    robot.enable()
    with sync_playwright() as pw:
        browser = pw.chromium.launch(args=["--disable-webgl"])
        try:
            page = browser.new_page()
            page.set_default_timeout(5000)
            page.goto(web.url)
            page.locator("#point-j3").fill("145")
            page.locator("#point-preview").click()
            with page.expect_response("**/api/movej") as reply:
                page.locator("#point-execute").click()
            task = reply.value.json()
            wait(lambda: device.mode == 7)
            with page.expect_response("**/api/disable") as result:
                page.locator("#disable").click()
            assert result.value.ok, result.value.text()
            page.wait_for_function(
                "()=>document.querySelector('#result').textContent.includes('已失能')"
            )
            assert robot.motion(task["id"])["status"] == "cancelled"
            assert not robot.query_state()["enabled"]
            assert [cmd for _, cmd in device.log if cmd in ("ResetRobot()", "DisableRobot()")] == [
                "ResetRobot()",
                "DisableRobot()",
            ]
            assert sum(cmd.startswith("JointMovJ(") for _, cmd in device.log) == 1
        finally:
            browser.close()
            if robot.query_state()["enabled"]:
                robot.stop()
                robot.disable()


@pytest.mark.parametrize("wide_dashboard", [True], indirect=True)
@pytest.mark.parametrize("outcome", ["off", "rejected", "alarm_remains"])
@browser_only
def test_disable_after_enable_limit_alarm(wide_dashboard, outcome):
    """Mode 9 has priority over the drive bit. Never imply alarm clearance."""
    from playwright.sync_api import sync_playwright

    device, robot, web = wide_dashboard
    device.q = m.si([-84.9986, 129.989, 4.989624, 28.112])
    device.alarm_on_enable = True
    device.reject_disable = outcome == "rejected"
    device.keep_alarm_on_disable = outcome == "alarm_remains"
    wait(lambda: m.near(robot.query_state()["positions"], device.q))
    with pytest.raises(RuntimeError):
        robot.enable()
    device.dashboard_override["GetErrorID()"] = "[[69],[],[],[],[],[]]"
    wait(
        lambda: (robot.query_state().get("controller_alarm") or {}).get("groups")
        == [[69], [], [], [], [], []]
    )
    with sync_playwright() as pw:
        browser = pw.chromium.launch(args=["--disable-webgl"])
        try:
            page = browser.new_page()
            page.set_default_timeout(5500)
            page.goto(web.url)
            page.wait_for_function(
                "()=>document.querySelector('#warning').textContent.includes('J3+')"
            )
            assert "69" in page.locator("#warning").inner_text()
            assert page.locator("#enable").is_hidden()
            if outcome == "rejected":
                device.reject_stop = True
                with page.expect_response("**/api/stop") as stop:
                    page.locator("#stop").click()
                assert not stop.value.ok and "ResetRobot rejected" in stop.value.text()
                assert sum(cmd == "ResetRobot()" for _, cmd in device.log) == 1
                device.reject_stop = False
            with page.expect_response("**/api/disable") as res:
                page.locator("#disable").click()
            assert res.value.ok == (outcome != "rejected"), res.value.text()
            if outcome == "rejected":
                page.wait_for_function(
                    "()=>document.querySelector('#result').textContent.includes('拒绝失能')"
                )
                assert page.locator("#disable").is_enabled()
            else:
                page.wait_for_function("()=>document.querySelector('#disable').hidden")
            state = robot.query_state()
            assert state["enabled"] == (outcome == "rejected")
            assert not state["command_ready"]
            assert bool(state["errors"]) == (outcome != "off")
            assert sum(cmd == "DisableRobot()" for _, cmd in device.log) == 1
            assert not any(
                p == 30003 or cmd in ("ClearError()", "Continue()") for p, cmd in device.log
            )
        finally:
            browser.close()
            device.dashboard_override.clear()
            device.mode = 4
            wait(lambda: robot.query_state()["robot_mode"] == 4)
            if robot.query_state()["recovery_required"]:
                robot.stop()


@pytest.mark.parametrize("wide_dashboard", [True], indirect=True)
@browser_only
def test_dashboard_can_enable_from_released_lower_limit(wide_dashboard):
    """Real M1 disable offset: the brake drops Z and the wrist relaxes."""
    from playwright.sync_api import sync_playwright

    device, robot, web = wide_dashboard
    released = m.si([-84.9986, 129.989, 4.989624, 28.112])
    device.q = released.copy()
    wait(lambda: m.near(robot.query_state()["positions"], released))
    state = robot.query_state()
    assert not state["outside_workcell"] and not state["outside_command_limits"]
    assert state["positions"] == pytest.approx(released)
    assert state["wide_joint"]["held"][2] == 0.005
    with sync_playwright() as pw:
        browser = pw.chromium.launch(args=["--disable-webgl"])
        try:
            page = browser.new_page()
            page.set_default_timeout(5000)
            page.goto(web.url)
            page.locator("#joint-wide").click()
            assert page.locator("#wide-target").input_value() == "5"
            assert page.locator("#wide-slider").get_attribute("min") == "5"
            page.locator("#joint-point").click()
            page.locator("#enable").click()
            page.locator("#confirm-workspace").check()
            page.locator("#confirm-enable").click()
            page.wait_for_function(
                "()=>document.querySelector('#command-state').textContent==='可发送运动指令'"
            )
            assert sum(cmd == "EnableRobot()" for _, cmd in device.log) == 1
            assert not any(port == 30003 for port, _ in device.log)
            assert robot.query_state()["positions"] == pytest.approx(released)
            with pytest.raises(RuntimeError):
                robot.preview_point(positions=released, speed_j=5)
            goal = released.copy()
            goal[2] = 0.01
            review = robot.preview_point(positions=goal, speed_j=5)
            task = robot.submit_point(review)["motion"]
            arrivals(device, robot, task, review)
            assert sum(cmd.startswith("JointMovJ(") for _, cmd in device.log) == 1
        finally:
            browser.close()
            if robot.query_state()["enabled"]:
                robot.stop()
                robot.disable()


@pytest.mark.parametrize("wide_dashboard", [True], indirect=True)
def test_power_gates_agree_for_invalid_feedback_and_existing_drive(wide_dashboard):
    device, robot, web = wide_dashboard
    device.q = m.si([0, 45, 4.5, 0])
    wait(lambda: bool(robot.query_state()["outside_command_limits"]))
    with pytest.raises(RuntimeError, match="J3"):
        robot.enable()
    assert not device.log
    device.q = m.si([0, 45, 245.011, 360.10])
    device.speed_scaling = 70
    wait(lambda: bool(robot.query_state()["enable_issue"]))
    with pytest.raises(RuntimeError, match="倍率"):
        robot.enable()
    assert not robot.query_state()["recovery_required"] and not device.log
    device.speed_scaling = 100
    device.mode = 5
    wait(lambda: robot.query_state()["attach_pending"])
    try:
        goal = m.si([0, 45, 240, 358])
        review = robot.preview_point(positions=goal, speed_j=5)
        task = robot.submit_point(review)["motion"]
        arrivals(device, robot, task, review)
        assert not any(cmd == "EnableRobot()" for _, cmd in device.log)
    finally:
        robot.stop()
        robot.disable()


@pytest.mark.parametrize("wide_dashboard", [True], indirect=True)
def test_limit_noise_during_arrival_stop_and_reverse(wide_dashboard):
    device, robot, web = wide_dashboard
    edge = m.si([-85, -91.037, 5, 19.71])
    noisy = m.si([-85.000012207, -91.037, 4.999542236, 19.71])
    inward = m.si([-83, -91.037, 8, 19.71])
    device.q = noisy.copy()
    device.mode = 5
    wait(lambda: robot.query_state()["attach_pending"])
    try:
        s = web.state()
        assert not s["outside_workcell"] and not s["outside_command_limits"]
        assert s["positions"] == pytest.approx(noisy, abs=1e-10)
        assert s["wide_joint"]["held"] == pytest.approx(edge)
        with pytest.raises(RuntimeError, match="command envelope"):
            robot.preview_point(positions=noisy, speed_j=5)
        assert not device.log
        # Attach from the noisy limit, then return to an exact boundary.
        review = robot.preview_point(positions=inward, speed_j=5)
        task = robot.submit_point(review)["motion"]
        arrivals(device, robot, task, review)
        review = robot.preview_point(positions=edge, speed_j=5)
        task = robot.submit_point(review)["motion"]
        wait(lambda: device.mode == 7)
        device.q = noisy.copy()
        device.mode = 5
        result = robot.wait_result(task, timeout=3)
        assert result["status"] == "succeeded", result
        assert robot.query_state()["positions"] == pytest.approx(noisy, abs=1e-10)
        web.stop()
        s = robot.query_state()
        assert not s["errors"] and not s["recovery_required"] and not s["stop_unconfirmed"]
        assert not s["command_ready"] and s["stop_latched"]
        assert robot.enable()["command_ready"]
        review = robot.preview_point(positions=inward, speed_j=5)
        arrivals(device, robot, robot.submit_point(review)["motion"], review)
        assert sum(cmd.startswith("JointMovJ(") for _, cmd in device.log) == 3
    finally:
        robot.stop()
        robot.disable()


@pytest.mark.parametrize("wide_dashboard", [True], indirect=True)
@pytest.mark.parametrize("sign", [-1, 1])
def test_wrist_limit_persistent_encoder_offset_and_reverse(wide_dashboard, sign):
    device, robot, web = wide_dashboard
    start = m.si([83, -126, 10, sign * 350])
    goal = m.si([85, -130, 9.15, sign * 360])
    device.q = start
    wait(lambda: m.near(robot.query_state()["positions"], start))
    robot.enable()
    try:
        review = robot.preview_point(positions=goal, speed_j=100, acc_j=100)
        task = robot.submit_point(review)["motion"]
        wait(lambda: device.mode == 7)
        device.target_override = goal
        device.q = m.si([85.000012, -130.000012, 9.15, sign * 360.00244140625])
        time.sleep(0.18)
        assert robot.motion(task["id"])["status"] == "running"
        device.mode = 5
        result = robot.wait_result(task, timeout=3)
        assert result["status"] == "succeeded", result
        state = robot.query_state()
        assert not state["errors"] and not state["outside_command_limits"]
        assert state["positions"] == pytest.approx(device.q)
        assert state["control_positions"] == pytest.approx(goal)
        assert state["wide_joint"]["held"] == pytest.approx(goal)
        assert state["command_ready"] and not state["recovery_required"]
        with pytest.raises(RuntimeError, match="command envelope"):
            robot.preview_point(positions=device.q, speed_j=10)
        reverse = robot.preview_point(positions=start, speed_j=10)
        back = robot.submit_point(reverse)["motion"]
        wait(lambda: device.mode == 7)
        device.target_override = None
        arrivals(device, robot, back, reverse)
        assert sum(cmd.startswith("JointMovJ(") for _, cmd in device.log) == 2
        assert not any(cmd == "ResetRobot()" for _, cmd in device.log)
        web.stop()
        assert not robot.query_state()["stop_unconfirmed"]
    finally:
        device.target_override = None
        robot.stop()
        robot.disable()


@pytest.mark.parametrize("wide_dashboard", [True], indirect=True)
def test_upper_layer_goal_reaches_driver_once_without_body_screening(wide_dashboard):
    device, robot, web = wide_dashboard
    # The old independent-axis rectangle crossed a nominal mast envelope.
    # The real arm is never contacted; compare the single loopback wire endpoint.
    device.q = m.si([85, -130, 222.867, 28])
    goal = m.si([0, 130, 150, 28])
    wait(lambda: m.near(robot.query_state()["positions"], device.q))
    robot.enable()
    try:
        preview = robot.preview_joint_path([goal])
        assert not preview["collision_checked"] and not preview["motion_authorized"]
        assert "clear" not in preview and "pair" not in preview["segments"][0]
        assert robot.info()["self_collision_check"] is False
        review = web._request("POST", "point-preview", dict(positions=goal, speed_j=5))
        assert not review["collision_checked"] and review["positions"] == pytest.approx(goal)
        assert not any(port == 30003 for port, _ in device.log)
        task = robot.submit_point(review)["motion"]
        arrivals(device, robot, task, review)
        assert sum(cmd.startswith("JointMovJ(") for _, cmd in device.log) == 1
    finally:
        robot.stop()
        robot.disable()


@pytest.mark.parametrize("wide_dashboard", [True], indirect=True)
def test_low_and_extended_targets_reach_firmware_once_and_stop_cancels_current_move(wide_dashboard):
    device, robot, web = wide_dashboard
    assert "tcp_linear" in robot.info()["capabilities"]
    assert not device.log
    robot.enable()
    try:
        with pytest.raises(RuntimeError):
            robot.preview_point(positions=m.si([86, 35, 60, 0]), speed_j=10)
        assert not any(p == 30003 for p, _ in device.log)
        # Exercise the firmware guard as well as preview. Start and end below
        # the former transfer height, outside the old J1, J3 and J4 limits.
        q = m.si([80, 35, 60, 345])
        near = m.si([81, 35, 58, 346])
        center = m.si([0, 35, 215, 0])
        elbow = m.si([0, 120, 215, 0])
        for request, target, command in [
            (dict(positions=q), q, "JointMovJ"),
            (dict(pose=m.fk(near)), near, "MovL"),
            (dict(positions=center), center, "JointMovJ"),
            (dict(positions=elbow), elbow, "JointMovJ"),
        ]:
            before = len(device.log)
            if command == "MovL":
                with pytest.raises(RuntimeError, match="ROS REJECTED"):
                    robot.preview_point(**request, speed_j=101)
                with pytest.raises(RuntimeError, match="ROS REJECTED"):
                    robot.preview_point(**request, speed_j=5, acc_l=101)
                assert not any(port == 30003 for port, _ in device.log[before:])
            review = robot.preview_point(**request, speed_j=100)
            assert review["speed_j"] == 100
            assert not review["motion_authorized"] and review["positions"] == pytest.approx(target)
            receipt = robot.submit_point(review)
            assert receipt["status"] == "accepted", receipt
            arrivals(device, robot, receipt["motion"], review)
            assert robot.submit_point(review)["status"] == "rejected"
            cmds = [
                cmd for _, cmd in device.log[before:] if cmd.startswith(("JointMovJ(", "MovL("))
            ]
            assert len(cmds) == 1 and cmds[0].startswith(command + "(")
            assert not robot.query_state()["errors"]
        later = robot.preview_point(positions=m.si([0, 110, 105, 0]), speed_j=10)
        task = robot.submit_point(later)["motion"]
        wait(lambda: device.mode == 7)
        web.stop()
        time.sleep(0.35)
        assert robot.motion(task["id"])["status"] == "cancelled"
        assert sum(cmd.startswith("JointMovJ(") for _, cmd in device.log) == 4
    finally:
        robot.stop()
        robot.disable()


@browser_only
@pytest.mark.parametrize("wide_dashboard", [True], indirect=True)
def test_point_dashboard_uses_same_approved_endpoints(wide_dashboard, tmp_path):
    from playwright.sync_api import sync_playwright

    device, robot, web = wide_dashboard
    device.q[2] = 0.16
    wait(lambda: m.near(robot.query_state()["positions"], device.q))
    robot.enable()
    with sync_playwright() as pw:
        browser = pw.chromium.launch(args=["--disable-webgl"])
        try:
            page = browser.new_page(viewport={"width": 1440, "height": 960})
            page.set_default_timeout(6500)
            errors = []
            page.on("pageerror", lambda e: errors.append(str(e)))
            page.goto(web.url)
            page.wait_for_selector("#arm[data-rendered=true]")
            page.locator("#joint-point").click()
            assert page.locator("#point-joints input[type=range]").evaluate_all(
                "els=>els.map(e=>[+e.min,+e.max])"
            ) == [[-85, 85], [-130, 130], [5, 245], [-360, 360]]
            page.locator("#point-j1").fill("85")
            assert page.locator("#point-j1-range").input_value() == "85"
            with page.expect_response("**/api/point-preview") as edge:
                page.locator("#point-preview").click()
            assert edge.value.ok and len(edge.value.json()["segments"]) == 1
            assert not any(port == 30003 for port, _ in device.log)
            page.locator("#point-j1").fill("-32")
            page.locator("#point-j2").fill("65")
            page.locator("#point-j3").fill("150")
            page.locator("#point-j4").fill("80")

            def preview(selector):
                with page.expect_response("**/api/point-preview") as reply:
                    page.locator(selector).click()
                assert reply.value.ok, reply.value.text()
                return reply.value.json()

            def execute(selector, review):
                operation = "movel" if review["interpolation"] == "MovL" else "movej"
                with page.expect_response("**/api/" + operation) as reply:
                    page.locator(selector).click()
                assert reply.value.ok, reply.value.text()
                arrivals(device, robot, reply.value.json(), review)
                page.wait_for_function(
                    "()=>document.querySelector('#result').textContent.includes('已到位')"
                )

            page.locator("#point-j3").fill("65")
            first = preview("#point-preview")
            assert len(first["segments"]) == 1 and first["segments"][0]["label"] == "直达"
            assert first["acc_j"] == 3

            def auto_review(edit):
                with page.expect_response("**/api/point-preview") as reply:
                    edit()
                assert reply.value.ok, reply.value.text()
                page.wait_for_function("()=>!document.querySelector('#point-execute').disabled")
                return reply.value.json()

            # A slow preview must neither lock the editor nor restore an older goal.
            joint = page.locator("#point-j1")
            delayed = []
            page.route("**/api/point-preview", lambda route: delayed.append(route), times=1)
            with page.expect_request("**/api/point-preview"):
                joint.fill("-31")
            acc = auto_review(lambda: page.locator("#point-acc").press("End"))
            assert acc["acc_j"] == 100 and acc["speed_j"] == 10
            joint.fill("")
            assert page.locator("#point-execute").is_disabled()
            typed = auto_review(lambda: joint.fill("-33"))
            assert joint.evaluate("el=>el===document.activeElement")
            assert m.native(typed["positions"]) == pytest.approx([-33, 65, 65, 80])
            speed = page.locator("#point-speed")
            assert speed.input_value() == "10" and speed.get_attribute("max") == "100"
            assert page.locator("#tcp-speed").get_attribute("max") == "100"
            second = auto_review(lambda: speed.press("End"))
            assert second["speed_j"] == second["acc_j"] == 100
            with page.expect_response("**/api/point-preview"):
                delayed[0].continue_()
            assert "加速度 100%" in page.locator("#point-summary").inner_text()
            assert not any(port == 30003 for port, _ in device.log)
            page.screenshot(path=str(tmp_path / "joint.png"))
            execute("#point-execute", second)
            assert sum(cmd.startswith("JointMovJ(") for _, cmd in device.log) == 1
            assert m.native(device.q) == pytest.approx([-33, 65, 65, 80], abs=1e-5)
            page.locator("[data-motion=tcp]").click()
            page.locator("#copy-pose").click()
            page.locator("#cart-range-0").evaluate("""el=>{
                el.value = Number(el.value) + 1;
                el.dispatchEvent(new Event('input',{bubbles:true}));
            }""")
            assert float(page.locator("#cart-target-0").input_value()) == pytest.approx(
                m.fk(device.q)["position"][0] * 1000 + 1, abs=0.001
            )
            page.locator("#copy-pose").click()
            page.get_by_role("button", name="X +", exact=True).click()
            before = m.xyzr(m.fk(device.q))
            tcp = preview("#cart-preview")
            assert (tcp["speed_l"], tcp["acc_l"]) == (10, 5)
            slider = page.locator("#tcp-acc")
            slider.press("Home")
            assert page.locator("#execute-cart").is_disabled()
            assert preview("#cart-preview")["acc_l"] == 1
            page.click("#tcp-acc-auto")
            assert page.locator("#execute-cart").is_disabled()
            assert preview("#cart-preview")["acc_l"] == 5
            slider.press("Home")
            slider.press("ArrowRight")
            tcp = preview("#cart-preview")
            assert (tcp["speed_l"], tcp["acc_l"]) == (10, 2)
            assert "加速度 2%" in page.locator("#tcp-summary").inner_text()
            assert tcp["tcp_pose"]["position"][0] == pytest.approx(before[0] + 0.005, abs=2e-6)
            page.wait_for_function("()=>!document.querySelector('#execute-cart').disabled")
            page.screenshot(path=str(tmp_path / "tcp.png"))
            execute("#execute-cart", tcp)
            assert sum(cmd.startswith("MovL(") for _, cmd in device.log) == 1
            after = m.xyzr(m.fk(device.q))
            assert after == pytest.approx([before[0] + 0.005, *before[1:]], abs=2e-6)
            # Both sliders reach the protocol maximum; check the complete
            # browser -> ROS -> driver -> wire path, not just the HTML range.
            page.locator("#copy-pose").click()
            page.get_by_role("button", name="Z −", exact=True).click()
            page.locator("#tcp-speed").press("End")
            slider.press("End")
            tcp = preview("#cart-preview")
            assert (tcp["speed_l"], tcp["acc_l"]) == (100, 100)
            page.wait_for_function("()=>!document.querySelector('#execute-cart').disabled")
            execute("#execute-cart", tcp)
            assert sum(cmd.startswith("MovL(") for _, cmd in device.log) == 2
            assert not errors
        finally:
            browser.close()
            robot.stop()
            robot.disable()


def test_single_axis_launch_does_not_allow_point_motion(wide_dashboard):
    device, robot, web = wide_dashboard
    assert "point_motion" not in robot.info()["capabilities"]
    with pytest.raises(RuntimeError):
        robot.preview_point(positions=[0.2, 0.75, 0.15, 0.1], speed_j=10)
    with pytest.raises(RuntimeError):
        web._request("POST", "movej", {"point_id": "invalid"})
    assert not device.log


@browser_only
@pytest.mark.parametrize("wide_dashboard", ["jog"], indirect=True)
def test_jog_records_peak_and_stops_on_release(wide_dashboard):
    from playwright.sync_api import sync_playwright

    device, robot, web = wide_dashboard
    device.q = m.si([-15.45, 90.97, 168.57, -35.73])
    device.speed_delay = 0.035
    wait(lambda: m.near(robot.query_state()["positions"], device.q))
    robot.enable()
    with sync_playwright() as pw:
        browser = pw.chromium.launch(args=["--disable-webgl"])
        page = browser.new_page(viewport={"width": 1440, "height": 980})
        page.set_default_timeout(6000)
        try:
            page.goto(web.url)
            page.locator("#joint-fine").click()
            page.locator("#jog-mode").select_option("hold")
            page.locator("#minus-0").hover()
            page.mouse.down()
            wait(lambda: device.mode == 11)
            assert device.speed_scaling == 1
            device.jog_velocity = [-12.0, 0.0, 0.0, 0.0]
            wait(lambda: robot.query_state()["firmware_motion"].get("peak_si", [0])[0] > 0.2)
            assert device.mode == 11
            page.mouse.up()
            # The drive reaches idle before the 30004 feed confirms the
            # restored factor. command_ready can also be true during a jog.
            wait(lambda: not robot.query_state()["streaming"] and device.mode == 5)
            state = robot.query_state()
            assert state["firmware_motion"]["stop_confirmed"]
            assert state["firmware_motion"]["factor_restored"]
            assert state["command_ready"] and not state["errors"]
            assert device.speed_scaling == 100
            page.locator("#disable").click()
            wait(lambda: not robot.query_state()["enabled"], timeout=5)
            wait(lambda: not robot.query_state()["errors"])
            assert not robot.query_state()["recovery_required"]
            assert sum(v == "MoveJog(J1-)" for _, v in device.log) == 1
            assert sum(v == "MoveJog()" for _, v in device.log) == 1
            assert robot.enable()["command_ready"]
        finally:
            browser.close()
            robot.stop()
            robot.disable()


@browser_only
@pytest.mark.parametrize("wide_dashboard", ["jog"], indirect=True)
def test_native_jog_browser(wide_dashboard, tmp_path):
    from playwright.sync_api import sync_playwright

    device, robot, web = wide_dashboard
    device.q = m.si([-25, 80, 160, 20])
    wait(lambda: m.near(robot.query_state()["positions"], device.q))
    assert "native_jog" in robot.info()["capabilities"]
    robot.enable()
    with sync_playwright() as pw:
        browser = pw.chromium.launch(args=["--disable-webgl"])
        page = browser.new_page(viewport={"width": 1440, "height": 980})
        page.set_default_timeout(5500)
        errors = []
        page.on("pageerror", lambda e: errors.append(str(e)))
        try:
            page.goto(web.url)
            page.locator("#joint-fine").click()
            page.locator("#jog-mode").select_option("hold")

            def commands():
                return [v for _, v in device.log if v.startswith("MoveJog(")]

            def press(selector):
                button = page.locator(selector)
                button.scroll_into_view_if_needed()
                button.hover()
                page.mouse.down()
                try:
                    wait(lambda: device.mode == 11)
                except AssertionError:
                    pytest.fail(str((page.locator("#result").inner_text(), errors, commands())))
                page.wait_for_timeout(220)
                assert device.mode == 11
                assert device.speed_scaling == 1

            def stopped():
                wait(lambda: not robot.query_state()["streaming"] and device.mode == 5)
                s = robot.query_state()
                assert s["command_ready"] and not s["errors"]
                assert s["firmware_motion"]["stop_acknowledged"]
                assert s["firmware_motion"]["stop_confirmed"]
                assert s["firmware_motion"]["jog_seen"]
                assert s["firmware_motion"]["factor_restored"] and device.speed_scaling == 100
                assert not s["firmware_motion"]["stopping"]

            # A tap that ends before the begin handshake cannot start later.
            page.locator("#plus").click()
            page.wait_for_timeout(500)
            assert not commands() and not robot.query_state()["streaming"]
            press("#plus")
            page.mouse.up()
            stopped()
            assert commands() == ["MoveJog(J3+)", "MoveJog()"]
            page.locator('[data-motion="tcp"]').click()
            press("#twists button:nth-of-type(2) >> nth=0")
            page.evaluate("window.dispatchEvent(new Event('blur'))")
            stopped()
            page.mouse.up()
            assert commands()[2:] == ["MoveJog(X+,CoordType=0,User=0,Tool=0)", "MoveJog()"]
            press("#twists button:nth-of-type(1) >> nth=1")
            page.close()
            stopped()
            assert commands()[4:] == ["MoveJog(Y-,CoordType=0,User=0,Tool=0)", "MoveJog()"]
            assert not errors
            assert not any(v.startswith(("JointMovJ(", "MovL(")) for _, v in device.log)
        finally:
            browser.close()
            robot.stop()
            robot.disable()


@browser_only
@pytest.mark.parametrize("wide_dashboard", [True], indirect=True)
def test_drag_only_previews_and_servo_calls_are_rejected(wide_dashboard, tmp_path):
    from playwright.sync_api import sync_playwright

    device, robot, web = wide_dashboard
    device.q[2] = 0.15
    wait(lambda: m.near(robot.query_state()["positions"], device.q))
    robot.enable()
    with sync_playwright() as pw:
        browser = pw.chromium.launch(args=["--disable-webgl"])
        page = browser.new_page(viewport={"width": 1440, "height": 980})
        page.set_default_timeout(5500)
        errors = []
        page.on("pageerror", lambda e: errors.append(str(e)))
        page.goto(web.url)
        page.wait_for_selector("#arm[data-rendered=true]")

        def drag(selector, dx, dy):
            box = page.locator(selector).bounding_box()
            x = box["x"] + box["width"] / 2
            y = box["y"] + box["height"] / 2
            page.mouse.move(x, y)
            page.mouse.down()
            page.mouse.move(x + dx, y + dy, steps=5)

        def commands():
            return [cmd for port, cmd in device.log if port == 30003 and cmd != "Sync()"]

        try:
            page.click("#joint-point")
            drag("#point-j3-range", 12, 0)
            page.mouse.up()
            page.wait_for_selector("#point-summary strong")
            assert not commands() and page.locator("#point-execute").is_enabled()
            for selector in ("#point-speed", "#point-acc"):
                drag(selector, 12, 0)
                assert page.locator("#point-execute").is_disabled()
                page.mouse.up()
                page.wait_for_selector("#point-summary strong")
                assert not commands() and page.locator("#point-execute").is_enabled()
            page.click("[data-motion=tcp]")
            drag("[data-axis=Z] circle", 0, -6)
            page.mouse.up()
            page.wait_for_selector("#tcp-summary strong")
            assert not commands() and "MovL" in page.inner_text("#tcp-summary")
            page.screenshot(path=str(tmp_path / "tcp-draft.png"))
            assert not page.locator("#drag-follow, #drag-live, #follow-hold").count()
            assert not {
                "servo_joints",
                "servo_pose",
                "servo_twist",
                "drag_stream",
                "joint_follow",
            }.intersection(robot.info()["capabilities"])
            for op in ("servo_joints", "servo_pose", "servo_twist"):
                with pytest.raises(RuntimeError, match="UNSUPPORTED_CAPABILITY"):
                    robot._rpc(op, {})
            assert not commands() and not errors
            assert not robot.query_state()["streaming"]
        finally:
            browser.close()
            robot.stop()
            robot.disable()


@pytest.mark.parametrize("wide_dashboard", [True], indirect=True)
def test_long_direct_moves_have_no_intermediate_firmware_endpoint(wide_dashboard):
    device, robot, _ = wide_dashboard
    device.q = m.si([-60, 60, 150, 0])
    wait(lambda: m.near(robot.query_state()["positions"], device.q))
    robot.enable()
    try:
        target = m.si([30, 60, 150, -90])
        for request, name in [
            (dict(pose=m.fk(target)), "MovL"),
            (dict(positions=m.si([-60, 60, 150, 0])), "JointMovJ"),
        ]:
            review = robot.preview_point(**request, speed_j=10)
            assert len(review["segments"]) == 1 and review["interpolation"] == name
            before = len(device.log)
            receipt = robot.submit_point(review)
            assert receipt["status"] == "accepted", receipt
            wait(lambda: device.mode == 7)
            if name == "MovL":
                for q in review["path"][1:-1:8]:
                    device.q = list(q)
                    time.sleep(0.04)
                assert device.mode == 7
            arrivals(device, robot, receipt["motion"], review)
            commands = [
                cmd for port, cmd in device.log[before:] if port == 30003 and cmd != "Sync()"
            ]
            assert len(commands) == 1 and commands[0].startswith(name + "(")
            if name == "MovL":
                assert robot.motion(receipt["motion"]["id"])["measured_speeds"]["speed_l"] == 10
    finally:
        robot.stop()
        robot.disable()


@pytest.mark.parametrize("wide_dashboard", [True], indirect=True)
def test_point_review_is_one_use_and_bound_to_robot_start(wide_dashboard):
    device, robot, web = wide_dashboard
    disabled = robot.preview_point(positions=[0.1, 0.6, 0.15, 0.2], speed_j=8)
    robot.enable()
    try:
        assert robot.submit_point(disabled)["status"] == "rejected"
        q = [0.1, 0.6, 0.14, 0.2]
        stale = robot.preview_point(positions=q, speed_j=10)
        device.q[2] += 0.0004
        wait(lambda: robot.query_state()["positions"][2] > 0.1002)
        assert robot.submit_point(stale)["status"] == "rejected"
        device.q[2] = 0.1
        wait(lambda: robot.query_state()["positions"][2] < 0.1002)
        assert robot.submit_point(stale)["status"] == "rejected"
        # The new TCP gateway has its own standard-request review store. It
        # cannot execute or consume a legacy joint review. The legacy joint
        # endpoint still consumes and rejects a mismatched Cartesian review.
        for args, route in [(dict(positions=q), "movel"), (dict(pose=m.fk(q)), "movej")]:
            review = robot.preview_point(**args, speed_j=10)
            with pytest.raises(RuntimeError):
                web._request("POST", route, {"point_id": review["plan_id"]})
            if route == "movej":
                assert robot.submit_point(review)["status"] == "rejected"
            else:
                with pytest.raises(RuntimeError):
                    web._request("POST", route, {"point_id": review["plan_id"]})
        with pytest.raises(RuntimeError):
            web._request("POST", "movej", dict(point_id=stale["plan_id"], positions=q))
        assert not any(port == 30003 for port, _ in device.log)
    finally:
        robot.stop()
        robot.disable()


@pytest.mark.parametrize("wide_dashboard", [True], indirect=True)
def test_nominal_profile_keeps_low_speed_jog_and_rejects_unreviewed_moves(wide_dashboard):
    device, robot, web = wide_dashboard
    robot.enable()
    try:
        q = device.q.copy()
        q[0] += m.SCALE[0]
        task = robot.movej(q)
        wait(lambda: device.mode == 7)
        device.q = q.copy()
        device.mode = 5
        assert robot.wait(task, timeout=4)["status"] == "succeeded"
        q[0] += 3 * m.SCALE[0]
        with pytest.raises(RuntimeError):
            robot.movej(q)
        assert sum(cmd.startswith("JointMovJ") for _, cmd in device.log) == 1
    finally:
        robot.stop()
        web.disable()
