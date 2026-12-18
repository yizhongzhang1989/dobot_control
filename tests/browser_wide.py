"""Replay a writable M1 Pro UI offline: never start ROS or a network service."""

import copy
import math
from pathlib import Path
from urllib.parse import urlparse

import pytest
from playwright.sync_api import expect, sync_playwright

WEB = Path(__file__).resolve().parents[1] / "dobot_control"


def test_wide_axis_drafts_and_single_dispatch():
    names = ["joint1", "joint2", "joint3", "joint4"]
    q = [-0.77, 1.405, 0.0961, 2.975]
    zero = {"position": [0.0, 0.0, 0.0], "orientation": [0.0, 0.0, 0.0, 1.0]}
    pose = {"position": [0.305, -0.021, q[2]], "orientation": [0.0, 0.0, 0.973, -0.231]}
    frames = dict(revision=3, reference=zero, tool=zero, tcp={"active": "flange"})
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
        capabilities=["shared_commands", "enable", "disable", "stop", "movej", "wide_joint"],
    )
    limits = [(0.435, 10, 4), (0.348, 10, 4), (0.080, 12, 5), (math.pi / 2, 8, 4)]
    axes = [
        dict(
            lower=v - step,
            upper=v + step,
            speed_j=speed,
            acc_j=acc,
            speed_j_negative=5 if i == 2 else speed,
            acc_j_negative=3 if i == 2 else acc,
            available=True,
            reason="",
        )
        for i, (v, (step, speed, acc)) in enumerate(zip(q, limits))
    ]
    state = dict(
        instance_id=info["instance_id"],
        backend="hardware",
        mode="disabled",
        enabled=False,
        command_ready=False,
        connected=True,
        read_only=False,
        errors=[],
        joint_names=names,
        positions=q.copy(),
        target_positions=q.copy(),
        velocities=[0.0] * 4,
        tcp_pose=pose,
        target_tcp_pose=copy.deepcopy(pose),
        frames=frames,
        hardware_step_limit=[0.035, 0.035, 0.005, 0.05],
        hardware_anchor=q.copy(),
        wide_joint=dict(anchor=q.copy(), axes=axes),
        feedback_age=0.025,
        timestamp_ms=1000,
        feedback_generation=5,
        feedback_clock=dict(device_delta_ms=8),
    )
    writes = []
    motions = []
    rejection = None
    count = 0
    paused = False
    held_requests = []

    def deliver(route):
        nonlocal count
        path = urlparse(route.request.url).path
        if route.request.method == "POST":
            data = route.request.post_data_json
            writes.append(path)
            if path == "/api/wide-joint":
                if rejection:
                    return route.fulfill(status=409, json={"detail": rejection})
                motions.append(data)
                count = 0
                state["motion"] = {
                    "kind": "movej",
                    "id": "test",
                    "status": "running",
                    "progress": 0.45,
                    "firmware_status": "running",
                }
                state.update(mode="running", command_ready=False)
                return route.fulfill(json={"id": "test", "status": "running", "duration": 2})
            return route.fulfill(status=409, json={"detail": "unexpected operation"})
        if path == "/api/motions/test":
            count += 1
            if count < 4:
                return route.fulfill(json=state["motion"])
            return route.fulfill(json=state.get("last_motion", state["motion"]))
        if path == "/api/state":
            if paused:
                held_requests.append(route)
                return  # A silent connection, not an immediate HTTP error.
            if state.get("motion"):
                count += 1
                if count >= 7:
                    state["positions"][2] = motions[-1]["position"]
                    state["target_positions"] = state["positions"].copy()
                    state["tcp_pose"]["position"][2] = state["positions"][2]
                    state.update(
                        motion=None,
                        mode="idle",
                        command_ready=True,
                        last_motion=dict(status="succeeded", id="test"),
                    )
            state["timestamp_ms"] += 80
            return route.fulfill(json=state)
        if path.startswith("/api/"):
            value = {
                "/api/info": info,
                "/api/settings": dict(fields={}, values={}),
                "/api/frames": frames,
            }.get(path)
            return route.fulfill(json=value)
        file = WEB / (
            "dashboard.html"
            if path == "/"
            else "assets/model/m1pro.urdf"
            if path == "/robot/model.urdf"
            else path[1:].replace("robot/meshes/", "assets/model/meshes/")
        )
        if not file.is_file() or not file.resolve().is_relative_to(WEB):
            return route.abort()
        return route.fulfill(path=file)

    with sync_playwright() as p:
        browser = p.chromium.launch(args=["--enable-unsafe-swiftshader"])
        page = browser.new_page(viewport={"width": 1440, "height": 900})
        errors = []
        page.set_default_timeout(5000)
        page.on("pageerror", lambda e: errors.append(str(e)))
        page.route("**/*", deliver)
        try:
            page.goto("http://127.0.0.1:17718/")
            page.wait_for_selector('#arm[data-rendered="true"]')
            assert page.locator("#joint-fine").get_attribute("aria-pressed") == "true"
            page.locator("#joint-wide").click()
            target = page.locator("#wide-target")
            send = page.locator("#wide-execute")
            target.fill("150")
            assert page.locator("#target-note").is_visible()
            assert send.is_disabled()
            assert not writes
            state.update(mode="idle", enabled=True, command_ready=True)
            page.wait_for_function("() => document.querySelector('#wide-target').value !== '150'")
            assert send.is_disabled()
            target.fill("150")
            # Freshness and draft validation are updated on separate ticks.
            expect(send).to_be_enabled()
            state.update(mode="disabled", enabled=False, command_ready=False)
            page.wait_for_function("()=>!document.querySelector('#enable').hidden")
            state.update(mode="idle", enabled=True, command_ready=True)
            page.wait_for_function("()=>document.querySelector('#enable').hidden")
            assert send.is_disabled() and float(target.input_value()) == pytest.approx(96.1)
            page.locator("#wide-axis-1").click()
            target.fill("-40")
            expect(send).to_be_enabled()
            assert not motions
            page.locator("#wide-axis-4").click()
            target.fill("130")
            expect(send).to_be_enabled()
            assert "J4" in send.inner_text()
            page.locator("#wide-axis-3").click()
            page.locator("#wide-plus").click()
            assert float(target.input_value()) == pytest.approx(101.1)
            slider = page.locator("#wide-slider")
            slider.evaluate(
                """el=>{for(let i=105;i<=140;i++){el.value=i;el.dispatchEvent(new Event('input'))}}"""
            )
            assert not motions
            assert target.input_value() == "140"
            target.fill("200")
            assert send.is_disabled() and page.locator("#target-note").is_hidden()
            issue_top = send.bounding_box()["y"]
            target.fill("150")
            assert send.bounding_box()["y"] == pytest.approx(issue_top, abs=1)
            state["positions"][0] += 0.00002
            for width, height in [(1440, 900), (1280, 720), (390, 844)]:
                page.set_viewport_size({"width": width, "height": height})
                page.wait_for_timeout(250)
                assert page.evaluate("document.documentElement.scrollWidth<=innerWidth")
                assert page.evaluate(
                    "document.querySelector('.panels').scrollWidth<=document.querySelector('.panels').clientWidth+1"
                )
                assert target.input_value() == "150"
            page.set_viewport_size({"width": 1440, "height": 900})
            assert not motions
            state["feedback_clock"]["device_delta_ms"] = 0
            page.wait_for_function("() => document.querySelector('#wide-execute').disabled")
            send.click(force=True)
            assert "目标未发送" in page.locator("#result").inner_text()
            state["feedback_clock"]["device_delta_ms"] = 8
            page.wait_for_function("() => !document.querySelector('#wide-execute').disabled")
            assert not motions and target.input_value() == "150"
            send.click()
            page.locator("#wide-tracking").wait_for()
            assert send.is_disabled() and target.is_disabled()
            page.wait_for_function(
                "() => document.querySelector('#result').textContent.includes('已到位')"
            )
            assert len(motions) == 1
            sent = motions[0]
            assert set(sent) == {
                "axis",
                "position",
                "start",
                "anchor",
                "frames_revision",
                "feedback_generation",
            }
            assert sent["axis"] == 3 and sent["position"] == pytest.approx(0.15)
            assert (
                sent["anchor"] == q
                and sent["frames_revision"] == 3
                and sent["feedback_generation"] == 5
            )
            assert sent["start"] == q
            page.locator("#wide-anchor").click()
            assert float(target.input_value()) == pytest.approx(96.1, abs=0.0002)
            assert "5%" in page.locator("#wide-ratios").inner_text()
            expect(send).to_be_enabled()
            assert len(motions) == 1
            for rejection, label in [("ROS REJECTED: range", "已拒绝"), ("timeout", "结果未知")]:
                send.click()
                page.wait_for_function(
                    "label => document.querySelector('#wide-outcome').textContent.includes(label)",
                    arg=label,
                )
                page.locator("#wide-anchor").click()
            assert len(motions) == 1 and writes.count("/api/wide-joint") == 3
            state["positions"][1] += 0.1
            page.wait_for_function("() => document.querySelector('#wide-execute').disabled")
            assert "同步" in page.locator("#wide-issue").inner_text()
            page.locator("#wide-current").click()
            assert send.is_disabled()
            target.fill("130")
            expect(send).to_be_enabled()
            paused = True
            page.wait_for_function("() => document.querySelector('#wide-execute').disabled")
            page.wait_for_function(
                "() => document.querySelector('#connection').textContent === '反馈中断'"
            )
            assert page.locator("#stop").is_enabled()
            assert len(held_requests) == 1
            # Re-receiving the old sample with a fresh HTTP arrival time
            # cannot reconnect the view or revive the old draft.
            held_requests.pop().fulfill(json=state)
            page.wait_for_timeout(250)
            assert page.locator("#connection").inner_text() == "反馈中断"
            assert send.is_disabled() and len(held_requests) == 1
            paused = False
            state["timestamp_ms"] += 350
            held_requests.pop().fulfill(json=state)
            page.wait_for_function(
                "() => document.querySelector('#result').textContent.includes('反馈已恢复')"
            )
            assert send.is_disabled() and "反馈已恢复" in page.locator("#result").inner_text()
            assert not any("/api/control/" in path for path in writes)
            assert not errors and len(motions) == 1
        finally:
            browser.close()
