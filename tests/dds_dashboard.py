"""Browser, HTTP and ROS integration on loopback firmware."""

import json
import os
import time

import pytest
from loopback import wait

pytestmark = pytest.mark.skipif(
    os.getenv("ROBOT_TEST_BROWSER") != "1", reason="Chromium not requested"
)


def wait_for_dispatch(device, robot, task):
    """Report the original admission if the mock firmware never sees this target."""
    try:
        wait(lambda: device.mode == 7)
    except AssertionError as exc:
        raise AssertionError(robot.motion(task["id"])) from exc


def test_short_freezes_survive_dashboard_wide_motion_and_idle(wide_dashboard):
    from playwright.sync_api import sync_playwright

    device, robot, web = wide_dashboard
    robot.enable()
    before = robot.query_state()
    with sync_playwright() as pw:
        browser = pw.chromium.launch(args=["--disable-webgl"])
        try:
            page = browser.new_page()
            page.set_default_timeout(6000)
            page.goto(web.url)
            page.locator("#joint-wide").click()
            page.locator("#wide-target").fill("130")
            page.evaluate("""() => {
                window.drops = [];
                const label = document.querySelector('#connection');
                new MutationObserver(() => {
                    if (label.textContent !== '已连接') window.drops.push(label.textContent);
                }).observe(label, {childList:true, subtree:true});
            }""")
            with page.expect_response("**/api/wide-joint") as reply:
                page.locator("#wide-execute").click()
            assert reply.value.ok, reply.value.text()
            task = reply.value.json()
            wait(lambda: device.mode == 7)
            device.q[2] = 0.115
            wait(lambda: abs(robot.query_state()["positions"][2] - 0.115) < 1e-6)
            device.freeze = True
            page.wait_for_timeout(330)
            frozen = robot.query_state()
            assert frozen["feedback_frozen"] and frozen["feedback_age"] > 0.2
            assert frozen["feedback_packet_age"] < 0.12 and frozen["connected"]
            assert not frozen["errors"] and not frozen["recovery_required"]
            assert robot.motion(task["id"])["status"] == "running"
            device.q = task["positions"].copy()
            device.mode = 5
            device.freeze = False
            page.wait_for_function(
                "()=>document.querySelector('#result').textContent.includes('已到位')"
            )
            assert web.motion(task["id"])["status"] == "succeeded"
            for delay in (205, 380):
                device.freeze = True
                page.wait_for_timeout(delay)
                device.freeze = False
                wait(lambda: not robot.query_state()["feedback_frozen"])
                page.wait_for_timeout(180)
            final = robot.query_state()
            assert final["feedback_generation"] == before["feedback_generation"]
            assert final["feedback_clock"]["freeze_resumes"] >= 3
            assert not final["feedback_issue"] and not final["last_fault"]
            assert final["command_ready"] and not page.evaluate("window.drops")
            assert sum(cmd.startswith("JointMovJ") for _, cmd in device.log) == 1
        finally:
            device.freeze = False
            browser.close()
            robot.stop()
            robot.disable()


def test_read_only_rehearsal_matches_ros_and_invalidates_on_motion(wide_dashboard):
    from playwright.sync_api import sync_playwright
    from dobot_control import model as m

    device, robot, web = wide_dashboard
    points = [[-10, 30, 140, 0], [20, 0, 150, 0], [84, 128, 150, 0]]
    preview = robot.preview_joint_path([m.si(row) for row in points])
    assert not preview["motion_authorized"] and not preview["collision_checked"]
    assert "clear" not in preview and "pair" not in preview["segments"][-1]
    with sync_playwright() as pw:
        browser = pw.chromium.launch(args=["--disable-webgl"])
        try:
            page = browser.new_page()
            page.set_default_timeout(5000)
            posts = []
            page.on("request", lambda req: posts.append(req.url) if req.method == "POST" else None)
            page.goto(web.url)
            page.wait_for_selector('#arm[data-rendered="true"]')
            page.locator("#rehearsal-tab").click()
            page.locator("#flange-picker summary").click()
            for i, value in enumerate([300, 0, 150, 0]):
                page.locator(f"#flange-input-{i}").fill(str(value))
            candidates = robot.preview_flange([0.3, 0, 0.15, 0])
            assert not candidates["motion_authorized"] and len(candidates["candidates"]) == 4
            with page.expect_response("**/api/flange-preview") as lookup:
                page.locator("#flange-solve").click()
            assert lookup.value.json() == candidates
            page.locator("#flange-options button").last.click()
            selected = [float(page.locator(f"#preview-joints-{i}").input_value()) for i in range(4)]
            assert m.si(selected) == pytest.approx(candidates["candidates"][-1]["positions"])
            assert page.locator("#preview-check").is_disabled()
            for row in points:
                for i, value in enumerate(row):
                    page.locator(f"#preview-joints-{i}").fill(str(value))
                page.locator("#preview-add").click()
            with page.expect_response("**/api/joint-preview") as reply:
                page.locator("#preview-check").click()
            assert reply.value.json() == preview
            page.locator("#preview-play").click()
            page.wait_for_function("()=>Number(document.querySelector('#preview-scrub').value)<50")
            page.locator("#preview-play").click()
            summary = page.locator("#preview-summary").inner_text()
            assert "未检查自碰撞" in summary and "奇异" in summary and "干涉" not in summary
            page.locator("#preview-scrub").evaluate(
                "e=>{e.value=32;e.dispatchEvent(new Event('input'))}"
            )
            assert "-10.00°" in page.locator("#preview-pose").inner_text()
            device.q[0] += 0.01
            page.wait_for_function("()=>document.querySelector('#preview-player').hidden")
            assert not device.log and not robot.query_state()["command_ready"]
            assert posts == [web.url + "/api/flange-preview", web.url + "/api/joint-preview"]
        finally:
            browser.close()


def test_browser_wide_through_manager(wide_dashboard, tmp_path):
    """Exercise real HTTP, WebSocket, ROS and the loopback-only firmware together."""
    from playwright.sync_api import sync_playwright

    device, robot, web = wide_dashboard
    errors = []
    device.mode_delay = 0.45  # longer than the normal 200 ms UI freshness window

    with sync_playwright() as pw:
        # WebGL has separate coverage. Keep the firmware timing test independent
        # of software rendering competing for the same CPU as the loopback peer.
        browser = pw.chromium.launch(args=["--disable-webgl"])
        try:
            page = browser.new_page(viewport={"width": 1440, "height": 900})
            page.set_default_timeout(7000)
            page.on("pageerror", lambda e: errors.append(str(e)))
            # Silence only the browser's state stream during a motion. The
            # controller, its actual ROS feedback and HTTP snapshot stay live.
            page.add_init_script("""
                // Record only the measurements the page actually consumed.
                // Do not fetch response bodies via Playwright during teardown.
                window.suppressed = 0;
                window.backup = [];
                const readJSON = Response.prototype.json;
                Response.prototype.json = async function() {
                    const data = await readJSON.call(this);
                    if (this.url.endsWith('/api/state') && data.motion?.kind === 'wide_joint')
                        window.backup.push([data.motion.id, data.timestamp_ms,
                                            data.positions[2], data.instance_id]);
                    return data;
                };
                window.WebSocket = class extends WebSocket {
                    constructor(...args) {
                        super(...args);
                        if (!this.url.endsWith('/ws/state')) return;
                        this.addEventListener('message', event => {
                            // Trigger once on an open socket, not after a Playwright
                            // round-trip during which HTTP fallback may have begun.
                            const send = document.querySelector('#wide-execute');
                            if (window.startCut && this.readyState === WebSocket.OPEN &&
                                !send.disabled && parseInt(document.querySelector('#age').textContent) < 65) {
                                window.startCut = false;
                                window.cutSocket = this;
                                send.click();
                            }
                            if (window.cutSocket === this) {
                                ++window.suppressed;
                                event.stopImmediatePropagation();
                            }
                        });
                    }
                };
            """)
            page.goto(web.url)
            page.wait_for_selector('#arm[data-rendered="true"]')
            page.locator("#joint-wide").click()
            assert not device.log
            page.locator("#enable").click()
            page.locator("#confirm-workspace").check()
            page.locator("#confirm-enable").click()
            page.wait_for_function(
                "() => document.querySelector('#result').textContent.includes('驱动切换中')"
            )
            assert page.locator("#wide-execute").is_disabled()
            assert page.locator("#stop").is_enabled()
            page.wait_for_function(
                "() => document.querySelector('#result').textContent.includes('真机已使能')"
            )
            from dobot_control import model as m

            def await_arrival(item):
                try:
                    page.wait_for_function(
                        "() => document.querySelector('#result').textContent.includes('已到位')"
                    )
                except Exception:
                    # Query the accepted ID first, before the fixture tears down
                    # the controller. The latest motion may be a different task.
                    evidence = dict(id=item["id"], errors=errors)
                    try:
                        evidence["original"] = robot.motion(item["id"])
                    except Exception as exc:
                        evidence["lookup_error"] = str(exc)
                    try:
                        state = robot.query_state()
                        evidence.update(
                            generation=state["command_generation"],
                            fault=state["last_fault"],
                            events=state["events"],
                            graph=state["ros2_control"],
                        )
                    except Exception as exc:
                        evidence["state_error"] = str(exc)
                    try:
                        evidence["result"] = page.locator("#result").inner_text(timeout=1000)
                        page.locator("[data-tab=diagnostics]").click(timeout=1500)
                        page.wait_for_selector("#trace-summary dl", timeout=1500)
                        evidence["timeline"] = json.loads(
                            page.locator("#raw-motion-trace").text_content()
                        )
                    except Exception as exc:
                        evidence["page_error"] = str(exc)
                    (tmp_path / "missed-arrival.json").write_text(
                        json.dumps(evidence, ensure_ascii=False, indent=2)
                    )
                    raise

            def click_motion(button, route):
                if button == "#wide-execute":
                    page.wait_for_function(
                        """() => !document.querySelector('#wide-execute').disabled &&
                        parseInt(document.querySelector('#age').textContent, 10) < 65"""
                    )
                with page.expect_response("**/api/" + route) as reply:
                    page.locator(button).click()
                assert reply.value.ok, reply.value.text()
                item = reply.value.json()
                wait_for_dispatch(device, robot, item)
                # Reflect the actual wire command, not the UI draft or ROS request.
                cmd = next(cmd for _, cmd in reversed(device.log) if cmd.startswith("JointMovJ("))
                assert item["controller"] == "joint_trajectory_controller"
                if route == "movej":
                    assert "SpeedJ=1,AccJ=2," in cmd
                else:
                    assert f"SpeedJ={item['speed_j']},AccJ=6," in cmd
                device.q = m.si([float(x) for x in cmd.split("(")[1].split(",")[:4]])
                device.mode = 5
                await_arrival(item)
                assert robot.motion(item["id"])["status"] == "succeeded"
                assert device.q == pytest.approx(item["positions"], abs=1e-7)

            page.locator("#joint-fine").click()
            page.locator("#fine-acc").press("ArrowRight")
            for button in ["#plus-0", "#plus-1", "#plus-1", "#plus"]:
                click_motion(button, "movej")
            assert device.q == pytest.approx(
                [0.1 + m.SCALE[0], 0.6 + 2 * m.SCALE[1], 0.101, 0.2], abs=1e-7
            )
            assert page.locator("#plus-1").is_enabled()
            assert page.locator("#minus-1").is_enabled()
            page.locator("#step").select_option("5")
            for _ in range(2):
                click_motion("#plus", "movej")
            assert device.q[2] == pytest.approx(0.111)
            page.locator("#joint-wide").click()
            page.locator("#wide-target").fill("160")
            instance = robot.query_state()["instance_id"]
            speed = page.locator("#wide-speed")
            speed.select_option("3")
            assert page.locator("#wide-execute").is_disabled()
            assert page.locator("#wide-target").input_value() == "160"
            speed.select_option("9")
            page.locator("#wide-acc").press("ArrowRight")
            # Moving between speed options can straddle the 120 ms freshness
            # gate. Require a fresh, still-identical draft before dispatch.
            page.wait_for_function(
                """() => document.querySelector('#wide-speed').value === '9'
                    && document.querySelector('#wide-target').value === '160'
                    && !document.querySelector('#wide-execute').disabled
                    && parseInt(document.querySelector('#age').textContent, 10) < 65"""
            )
            assert sum(cmd.startswith("JointMovJ") for _, cmd in device.log) == 6
            with page.expect_response("**/api/wide-joint") as reply:
                page.evaluate("window.startCut = true")
            assert reply.value.ok, reply.value.text()
            task = reply.value.json()
            assert task["firmware_status"] == "admitting"
            wait_for_dispatch(device, robot, task)
            goal = device.q.copy()
            goal[2] = 0.160
            device.ramp = device.q.copy(), goal, time.monotonic()
            await_arrival(task)
            result = robot.motion(task["id"])
            assert result["status"] == "succeeded"
            assert page.evaluate("window.suppressed") > 0
            backup = page.evaluate("id=>window.backup.filter(row=>row[0]===id)", task["id"])
            assert len({stamp for _, stamp, _, _ in backup}) >= 5
            assert len({position for _, _, position, _ in backup}) >= 5
            assert all(server == instance for _, _, _, server in backup)
            assert robot.query_state()["command_ready"]
            speeds = result["measured_speeds"]
            assert speeds["source"] == "30004" and speeds["samples"] > 50
            assert speeds["peak_si"][2] == pytest.approx((0.160 - 0.111) / 0.7)
            assert speeds["speed_j"] == 9 and not speeds["override_seen"]
            assert result["controller"] == "joint_trajectory_controller"
            assert result["jtc_status"] == "succeeded"
            assert "SpeedJ=9,AccJ=6" in device.log[-1][1]
            assert web.motion(task["id"])["measured_speeds"] == speeds
            assert "已到位" in page.locator("#wide-outcome").inner_text()
            measured = page.locator("#wide-measured").inner_text()
            assert task["id"][:12] in measured and "指令 9%" in measured and "mm/s" in measured
            page.locator("[data-tab=diagnostics]").click()
            page.wait_for_selector("#motion-speeds dl")
            trace = json.loads(page.locator("#raw-motion-trace").text_content())[0]
            assert trace["id"] == task["id"] and trace["status"] == "succeeded"
            assert any(e["event"] == "stream_silence" for e in trace["events"])
            assert not any(e["event"] == "disconnect" for e in trace["events"])
            assert "70.00" in page.locator("#motion-speeds").inner_text()
            assert task["id"][:12] in page.locator("#motion-speeds").inner_text()
            page.locator("[data-tab=control]").click()
            assert sum(cmd.startswith("JointMovJ") for _, cmd in device.log) == 7
            assert float(page.locator("#wide-target").input_value()) == pytest.approx(160)
            page.locator("#wide-target").fill("140")
            assert page.locator("#wide-execute").is_disabled()
            assert "5%" in page.locator("#wide-issue").inner_text()
            speed.select_option("")
            for axis, value in [(4, 85), (4, 12), (1, 25), (1, 6), (2, 50), (2, 35), (3, 100)]:
                page.locator(f"#wide-axis-{axis}").click()
                page.locator("#wide-target").fill(str(value))
                click_motion("#wide-execute", "wide-joint")
                assert m.native(device.q)[axis - 1] == pytest.approx(value, abs=0.00001)
            assert sum(cmd.startswith("JointMovJ") for _, cmd in device.log) == 14
            page.locator("#stop").click()
            page.wait_for_function(
                "() => document.querySelector('#result').textContent.includes('已停止')"
            )
            page.locator("#disable").click()
            page.wait_for_function(
                "() => document.querySelector('#result').textContent.includes('已失能')"
            )
            assert not robot.query_state()["enabled"] and not errors
        finally:
            browser.close()


def test_two_dashboards_and_ros_share_one_arm(wide_dashboard):
    """Two independent browser contexts, a direct ROS client and one loopback device."""
    from playwright.sync_api import sync_playwright

    device, robot, web = wide_dashboard
    with sync_playwright() as pw:
        browser = pw.chromium.launch(args=["--disable-webgl"])
        try:
            a, b = browser.new_page(), browser.new_page()
            posts = []
            for page in (a, b):
                page.set_default_timeout(6000)
                page.on("request", lambda r: posts.append(r.url) if r.method == "POST" else None)
                page.goto(web.url)
                page.locator("#joint-wide").click()
                assert not page.locator("#lease").count()
            assert not posts and not device.log

            def enable(page):
                page.locator("#enable").click()
                page.locator("#confirm-workspace").check()
                page.locator("#confirm-enable").click()
                page.wait_for_function(
                    "()=>document.querySelector('#result').textContent.includes('真机已使能')"
                )

            def submit(page, mm):
                page.locator("#wide-target").fill(str(mm))
                with page.expect_response("**/api/wide-joint") as reply:
                    page.locator("#wide-execute").click()
                assert reply.value.ok, reply.value.text()
                wait(lambda: device.mode == 7)
                return reply.value.json()

            def finish(task):
                device.q = task["positions"].copy()
                device.mode = 5
                assert robot.wait(task, timeout=4)["status"] == "succeeded"

            enable(a)
            b.wait_for_function(
                "()=>document.querySelector('#command-state').textContent==='可发送运动指令'"
            )
            first = submit(b, 115)

            def other_page_sees_motion():
                task = robot.motion(first["id"])
                assert task["status"] == "running", task
                return a.locator("#command-state").text_content() == "运动中"

            wait(other_page_sees_motion)
            assert a.locator("#wide-execute").is_disabled()
            with pytest.raises(RuntimeError):
                robot.movej([0.1, 0.6, 0.101, 0.2])
            finish(first)
            for page in (a, b):
                page.wait_for_function(
                    "()=>parseFloat(document.querySelector('#wide-live').textContent)===115"
                )
            second = submit(a, 125)
            b.locator("#stop").click()
            b.wait_for_function(
                "()=>document.querySelector('#result').textContent.includes('已停止')"
            )
            assert robot.motion(second["id"])["status"] == "cancelled"
            assert not robot.query_state()["command_ready"]
            a.wait_for_function(
                "()=>document.querySelector('#result').textContent.includes('已取消')"
            )
            for page in (a, b):
                assert page.locator("#warning").is_hidden()
                assert page.locator("#result").get_attribute("data-kind") != "error"
                # A stop releases control without removing physical enable.
                # The UI reports readiness; it does not require a new enable
                # merely because a different client stopped the robot.
                assert page.locator("#command-state").inner_text().startswith("已停止 ·")
            stopped = robot.query_state()
            assert stopped["enabled"] and stopped["stop_latched"]
            assert not any(stopped["ros2_control"][k] for k in ("armed", "claimed", "stopping"))
            enable(b)
            third = submit(b, 120)
            b.close()
            time.sleep(3.15)
            observed = robot.motion(third["id"])
            if observed["status"] != "running":
                state = robot.query_state()
                pytest.fail(
                    f"Closing the submitting page interrupted the move: {observed}; "
                    f"driver={state.get('firmware_motion')}, errors={state.get('errors')}, "
                    f"clock={state.get('feedback_clock')}, commands={device.log}"
                )
            finish(third)
            fourth = robot.move_wide_joint(3, 0.13, start_state=robot.query_state())
            wait(lambda: device.mode == 7)
            finish(fourth)
            a.wait_for_function(
                "()=>parseFloat(document.querySelector('#wide-live').textContent)===130"
            )
            a.locator("#disable").click()
            a.wait_for_function(
                "()=>document.querySelector('#result').textContent.includes('已失能')"
            )
            assert not robot.query_state()["enabled"]
            assert not any("/api/control/" in url for url in posts)
            assert sum(cmd.startswith("JointMovJ") for _, cmd in device.log) == 4
        finally:
            browser.close()


@pytest.mark.parametrize("outcome", ["arrived", "reconnected", "external-stop", "unreachable"])
def test_observe_original_motion_after_display_disconnect(wide_dashboard, tmp_path, outcome):
    """Keep state offline through diagnosis; only a matching receipt can prove arrival."""
    from playwright.sync_api import sync_playwright

    device, robot, web = wide_dashboard
    with sync_playwright() as pw:
        browser = pw.chromium.launch(args=["--disable-webgl"])
        try:
            page = browser.new_page()
            page.set_default_timeout(7500)
            page.add_init_script("""
                window.cut = false;
                window.management = [];
                const fetchReal = window.fetch.bind(window);
                window.fetch = async (url, options) => {
                    if (window.cut && (url==='/api/state' || url==='/api/diagnostics' ||
                        (window.noLookup && url.startsWith('/api/motions/'))))
                        return new Response('{}',{status:503});
                    const response = await fetchReal(url,options);
                    if (url.startsWith('/api/control/')) window.management.push(url);
                    if (url==='/api/wide-joint' && response.ok) window.cut=true;
                    return response;
                };
                window.WebSocket = class extends WebSocket {
                    constructor(...args) {
                        super(...args);
                        this.addEventListener('message',e=>{if (window.cut) e.stopImmediatePropagation()});
                    }
                };
            """)
            page.goto(web.url)
            page.evaluate("value=>window.noLookup=value", outcome == "unreachable")
            page.locator("#joint-wide").click()
            page.locator("#enable").click()
            page.locator("#confirm-workspace").check()
            page.locator("#confirm-enable").click()
            page.wait_for_function(
                "()=>document.querySelector('#result').textContent.includes('真机已使能')"
            )
            page.locator("#wide-target").fill("140")
            with page.expect_response("**/api/wide-joint") as reply:
                page.locator("#wide-execute").click()
            assert reply.value.ok
            task = reply.value.json()
            wait_for_dispatch(device, robot, task)
            page.wait_for_function(
                "()=>document.querySelector('#connection').textContent==='反馈中断'"
            )
            assert page.locator("#stop").is_enabled()
            page.locator("[data-tab=diagnostics]").click()
            complete = outcome != "external-stop"
            if outcome == "arrived":
                # Outlive the old browser TTL while no page can see state.
                time.sleep(3.15)
                assert robot.motion(task["id"])["status"] == "running"
            if complete:
                device.q = task["positions"].copy()
                device.mode = 5
            else:
                robot.stop()
            expected = "succeeded" if complete else "cancelled"
            result = robot.wait_result(task, timeout=5)
            if result["status"] != expected:
                snapshot = robot.query_state()
                evidence = dict(
                    result=result,
                    fault=snapshot["last_fault"],
                    firmware=snapshot["firmware_motion"],
                    errors=snapshot["errors"],
                    events=snapshot["events"],
                )
                (tmp_path / "outage.json").write_text(json.dumps(evidence, ensure_ascii=False))
                pytest.fail(f"Expected {expected}, received {result['status']}: {result['error']}")
            page.wait_for_function(
                """expected=>{
                const raw=document.querySelector('#raw-motion-trace').textContent;
                return raw && JSON.parse(raw)[0]?.status===expected;
            }""",
                arg="unknown" if outcome == "unreachable" else expected,
            )
            entry = json.loads(page.locator("#raw-motion-trace").text_content())[0]
            assert page.locator("#connection").text_content() == "反馈中断"
            if outcome == "reconnected":
                page.evaluate("window.cut=false")
                page.locator("[data-tab=control]").click()
                page.wait_for_function(
                    "()=>document.querySelector('#result').textContent.includes('已到位 · 反馈已恢复')"
                )
            else:
                with page.expect_download() as download:
                    page.locator("#export-log").click()
                exported = json.loads(download.value.path().read_text())
                assert exported["local_only"] and exported["motion_traces"][0] == entry
                assert "state" not in exported
                if outcome == "external-stop":
                    page.evaluate("window.cut=false")
                    page.locator("[data-tab=control]").click()
                    page.wait_for_function(
                        "()=>document.querySelector('#result').textContent.includes('已取消 · 反馈已恢复')"
                    )
                    assert page.locator("#warning").is_hidden()
            final = robot.query_state()
            record = dict(
                original=robot.motion(task["id"]),
                timeline=entry,
                events=final["events"],
                ready=final["command_ready"],
                graph=final["ros2_control"],
            )
            (tmp_path / "outage.json").write_text(json.dumps(record, ensure_ascii=False, indent=2))
            assert entry["id"] == task["id"]
            events = entry["events"]
            assert any(e["event"] == "disconnect" for e in events)
            if outcome == "unreachable":
                assert events[-1]["event"] == "unknown"
                assert not any(e["event"] == "terminal" for e in events)
            else:
                assert events[-1]["event"] == "terminal" and events[-1]["via"] == "readback"
            assert not page.evaluate("window.management")
            assert sum(cmd.startswith("JointMovJ") for _, cmd in device.log) == 1
            if complete:
                assert final["command_ready"]
                robot.stop()
            else:
                assert not final["command_ready"]
            robot.disable()
            assert robot.motion(task["id"])["status"] == expected
        finally:
            browser.close()
            if robot.query_state()["enabled"]:
                robot.stop()
                robot.disable()
