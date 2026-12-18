"""Chromium fault replay. Intercept every request; never contact a robot or HTTP server."""

import json
import math
from pathlib import Path
from urllib.parse import urlparse

from playwright.sync_api import sync_playwright

WEB = Path(__file__).resolve().parents[1] / "dobot_control"


def test_hardware_bounds_and_stopped_feedback():
    names = ["joint1", "joint2", "joint3", "joint4"]
    q = [0.0, 0.8, 0.12, 0.0]
    pose = {"position": [0.34, 0.14, 0.12], "orientation": [0.0, 0.0, 0.0, 1.0]}
    zero = {"position": [0.0, 0.0, 0.0], "orientation": [0.0, 0.0, 0.0, 1.0]}
    frames = {"revision": 0, "tool": zero, "reference": zero}
    info = dict(
        backend="hardware",
        model="Dobot M1 Pro",
        control_framework="ros2_control",
        instance_id="offline_fixture",
        dashboard_writable=True,
        joint_names=names,
        joint_limits=[
            dict(lower=a, upper=b)
            for a, b in ((-1.48, 1.48), (-2.26, 2.26), (0.005, 0.245), (-6.28, 6.28))
        ],
        joint_goal_tolerances=[0.001, 0.001, 0.0001, 0.0015],
        capabilities=["shared_commands", "enable", "disable", "stop", "movej"],
    )
    state = dict(
        instance_id=info["instance_id"],
        backend="hardware",
        mode="disabled",
        enabled=False,
        command_ready=False,
        read_only=False,
        errors=[],
        connected=True,
        joint_names=names,
        positions=q,
        target_positions=q,
        velocities=[0.0, 0.0, 0.003, math.radians(-2)],
        frames=frames,
        tcp_pose=pose,
        target_tcp_pose=pose,
        feedback_age=0.01,
        timestamp_ms=1000,
        hardware_step_limit=[0.035, 0.035, 0.005, 0.05],
        hardware_anchor=q.copy(),
        feedback_generation=1,
        feedback_clock=dict(
            source_gap_count=2,
            duplicates=1,
            device_delta_ms=8.0,
            arrival_delta_ms=8.0,
            backlog_ms=3.5,
        ),
    )
    posts = []

    def deliver(route):
        path = urlparse(route.request.url).path
        if route.request.method == "POST":
            posts.append(path)
            if path == "/api/stop":
                return route.fulfill(
                    status=409,
                    json={"detail": "RuntimeError: failed to stop\nAt:\n  /fake/file.cpp"},
                )
            return route.fulfill(status=409, json={"detail": "unexpected POST"})
        if path.startswith("/api/"):
            state["timestamp_ms"] += 80
            value = {
                "/api/info": info,
                "/api/state": state,
                "/api/settings": dict(fields={}, values={}),
                "/api/diagnostics": dict(info=info, state=state),
                "/api/frames": frames,
            }.get(path)
            return route.fulfill(content_type="application/json", body=json.dumps(value))
        resource = WEB / (
            "dashboard.html"
            if path == "/"
            else "assets/model/m1pro.urdf"
            if path == "/robot/model.urdf"
            else path[1:].replace("robot/meshes/", "assets/model/meshes/")
        )
        if not resource.is_file() or not resource.resolve().is_relative_to(WEB):
            return route.abort()
        route.fulfill(path=resource)

    with sync_playwright() as pw:
        browser = pw.chromium.launch(args=["--enable-unsafe-swiftshader"])
        page = browser.new_page()
        page.set_default_timeout(5000)
        errors = []
        page.on("pageerror", lambda e: errors.append(str(e)))
        page.route("**/*", deliver)
        try:
            page.goto("http://127.0.0.1:17717/")
            page.wait_for_selector('#arm[data-rendered="true"]')
            state.update(
                enabled=True,
                mode="idle",
                external_power=True,
                fine_anchor=[0.0, 0.8, 0.12, 2.97],
                hardware_anchor=[0.0, 0.8, 0.12, 2.97],
            )
            page.wait_for_function(
                "() => document.querySelector('#command-state').textContent === '等待驱动就绪'"
            )
            assert page.locator("#enable").is_disabled() and not page.locator("#lease").count()
            assert "空闲" in page.locator("#mode").inner_text()
            assert page.locator("#stop").is_enabled()
            assert float(page.locator("#joint-target-3").input_value()) == 0.0
            assert "等待空闲" in page.locator("#warning").inner_text() and not posts
            state.update(
                enabled=False, mode="disabled", external_power=False, hardware_anchor=q.copy()
            )
            page.wait_for_function("() => !document.querySelector('#enable').disabled")
            state.update(mode="idle", enabled=True, command_ready=True)
            page.wait_for_function("() => !document.querySelector('#plus').disabled")
            step = page.locator("#step")
            step.select_option("0.1")
            assert page.locator("#plus").is_disabled()
            assert not page.locator("#plus-0").is_disabled()
            assert "J3" in page.locator("#limits-note").inner_text()
            step.select_option("0.5")
            target = page.locator("#joint-target-2")
            slider = page.locator("#rows input[type=range]").nth(2)
            for element in [target, slider]:
                assert 114.999 <= float(element.get_attribute("min")) <= 115.001
                assert 124.999 <= float(element.get_attribute("max")) <= 125.001
            target.fill("127")
            assert page.locator("#movej").is_disabled()
            assert "J3" in page.locator("#target-issue").inner_text()
            assert page.locator("#target-note").is_hidden()
            target.fill("121")
            assert page.locator("#movej").is_enabled()
            assert page.locator("#target-note").is_visible()
            # A reduced authorization cannot retain an executable stale preview.
            state["hardware_step_limit"][2] = 0.0005
            page.wait_for_function("() => document.querySelector('#movej').disabled")
            assert page.locator("#target-note").is_hidden()
            detail = "feedback timestamp discontinuity or backlog\nAt:\n  /fake/file.cpp"
            state.update(
                errors=[detail],
                mode="fault",
                stop_unconfirmed=True,
                recovery_required=True,
                command_ready=False,
                last_fault={"time": 1700000000.0, "reason": detail, "feedback": state.copy()},
            )
            page.locator("#warning").wait_for()
            text = page.locator("#warning").inner_text()
            assert (
                "停止未确认" in text and "仍使能" in text and "积压" in text and "/fake" not in text
            )
            page.locator("#stop").click()
            page.wait_for_function(
                "() => document.querySelector('#result').textContent.includes('停止未确认')"
            )
            assert "/fake" not in page.locator("#result").inner_text()
            assert page.locator("#warning").is_visible()
            page.locator("[data-tab=diagnostics]").click()
            page.locator("#speed-values dl").wait_for()
            assert "3.00 / 3.00 mm/s" in page.locator("#speed-values").inner_text()
            assert "-2.00 / 2.00 °/s" in page.locator("#speed-values").inner_text()
            assert "3.5 ms" in page.locator("#clock-values").inner_text()
            assert "/fake" in page.locator("#raw-fault").text_content()
            snap = state["last_fault"]["feedback"]
            snap.update(
                connected=False,
                feedback_age=1.004,
                robot_mode=5,
                timestamp_ms=881,
                feedback_issue=dict(
                    reason="source_timestamp_frozen",
                    source_ms=881,
                    freeze_ms=131.68,
                    arrival_delta_ms=8.009,
                ),
            )
            state["last_fault"]["reason"] = "stale feedback: source_timestamp_frozen"
            page.wait_for_function(
                "() => document.querySelector('#fault-values').innerText.includes('131.68 ms')"
            )
            assert "空闲时" in page.locator("#warning").inner_text()
            assert "1004.0 ms" not in page.locator("#fault-values").inner_text()
            snap["feedback_issue"]["source_ms"] = 880
            page.wait_for_function(
                "() => !document.querySelector('#fault-values').innerText.includes('131.68 ms')"
            )
            state["last_fault"].update(motion_id="move1", firmware_id=21)
            state["last_motion"] = {"id": "move1", "status": "aborted"}
            state["firmware_motion"] = {"id": 21, "status": "aborted", "error": "设备时间戳重复"}
            page.wait_for_function(
                "() => document.querySelector('#fault-values').innerText.includes('设备时间戳重复')"
            )
            state["firmware_motion"]["id"] = 22
            page.wait_for_function(
                "() => !document.querySelector('#fault-values').innerText.includes('设备时间戳重复')"
            )
            assert posts == ["/api/stop"]
            assert not errors
        finally:
            page.close()
            browser.close()
