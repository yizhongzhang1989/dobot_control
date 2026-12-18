"""Opt-in command coverage via real ros2_control and loopback firmware only.

This checks selection, dispatch and result identity, not physical speeds.
There is deliberately no configurable robot address or existing namespace.
"""

from contextlib import ExitStack
import os

import pytest

from dobot_control import model

from loopback import wait


def cases():
    # Independent commissioning table, in degrees and mm. End each axis at
    # the original position without adding any uncounted return commands.
    for axis, origin, cap in [(1, 0, 10), (2, 60, 10), (4, 0, 8)]:
        for speed in range(1, cap + 1):
            yield axis, origin + 1, speed, 4
            yield axis, origin, speed, 4
    for speed in range(1, 13):
        yield 3, 150 + speed, speed, 5
    for speed, target in enumerate([160, 158, 156, 153, 150], 1):
        yield 3, target, speed, 3


@pytest.mark.parametrize("channel", ["ros2", "browser"])
def test_speed_selection_to_wire_and_back(wide_dashboard, channel):
    device, robot, web = wide_dashboard
    initial = [0, 60, 150, 0]
    device.q = model.si(initial)
    wait(lambda: model.near(robot.query_state()["positions"], device.q))
    with ExitStack() as stack:
        page = None
        if channel == "browser":
            if os.environ.get("ROBOT_TEST_BROWSER") != "1":
                pytest.skip("Set ROBOT_TEST_BROWSER=1 to include Chromium")
            from playwright.sync_api import sync_playwright

            pw = stack.enter_context(sync_playwright())
            browser = pw.chromium.launch(args=["--disable-webgl"])
            stack.callback(browser.close)
            page = browser.new_page(viewport={"width": 1440, "height": 900})
            page.set_default_timeout(7000)
            page.goto(web.url)
            page.locator("#joint-wide").click()
            page.locator("#enable").click()
            page.locator("#confirm-workspace").check()
            page.locator("#confirm-enable").click()
            page.wait_for_function(
                "() => document.querySelector('#result').textContent.includes('真机已使能')"
            )
        else:
            robot.enable()

        expected = initial.copy()
        ids = set()
        seen = set()
        for axis, target, speed, acc in cases():
            i = axis - 1
            slot = (axis, target > expected[i], speed)
            assert slot not in seen
            expected[i] = target
            if page:
                page.locator(f"#wide-axis-{axis}").click()
                page.locator("#wide-target").fill(str(target))
                page.locator("#wide-speed").select_option(str(speed))
                page.wait_for_function(
                    """() => !document.querySelector('#wide-execute').disabled &&
                    parseInt(document.querySelector('#age').textContent, 10) < 65"""
                )
                with page.expect_response("**/api/wide-joint") as reply:
                    page.locator("#wide-execute").click()
                assert reply.value.ok, (slot, reply.value.text())
                motion_id = reply.value.json()["id"]
            else:
                receipt = robot.submit_wide_joint(
                    axis, model.si(expected)[i], start_state=robot.query_state(), speed_j=speed
                )
                assert receipt["status"] == "accepted", (slot, receipt)
                motion_id = receipt["motion_id"]
            assert motion_id and motion_id not in ids
            ids.add(motion_id)
            wait(lambda: device.mode == 7)
            commands = [c for port, c in device.log if port == 30003 and c.startswith("JointMovJ(")]
            assert len(commands) == len(ids), slot
            command = commands[-1]
            assert command.endswith(f",SpeedJ={speed},AccJ={acc},CP=0)"), (slot, command)
            wire = [float(v) for v in command.split("(")[1].split(",")[:4]]
            assert wire == pytest.approx(expected, abs=1e-6), (slot, command)
            device.q = model.si(wire)
            device.mode = 5
            result = robot.wait_result(motion_id, timeout=4)
            assert result["status"] == "succeeded", (slot, result)
            task = result["motion"]
            assert task["controller"] == "joint_trajectory_controller"
            assert task["firmware_status"] == "succeeded"
            assert (task["axis"], task["speed_j"], task["acc_j"]) == (axis, speed, acc)
            if page:
                page.wait_for_function(
                    "() => document.querySelector('#result').textContent.includes('已到位')"
                )
            seen.add(slot)
            print(channel, "loopback", slot, motion_id, command, flush=True)

        if page:
            page.locator("#stop").click()
            page.wait_for_function(
                "() => document.querySelector('#result').textContent.includes('已停止')"
            )
            page.locator("#disable").click()
            page.wait_for_function(
                "() => document.querySelector('#result').textContent.includes('已失能')"
            )
        else:
            robot.stop()
            robot.disable()
        state = robot.query_state()
        assert not state["enabled"] and not state["command_ready"]
        assert not state["ros2_control"]["claimed"] and not state["ros2_control"]["armed"]
        assert (
            not state["errors"] and not state["stop_unconfirmed"] and not state["recovery_required"]
        )
        assert model.near(state["positions"], model.si(initial))
        assert len(seen) == 73 == sum(cmd.startswith("JointMovJ(") for _, cmd in device.log)
