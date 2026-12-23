"""Browser integration against an isolated, explicitly simulated ros2_control server."""

import json
import math
import os
import uuid

import pytest


def exercise_browser(port, client):
    """Exercise the same manager used by the ROS tests; never target hardware."""
    from playwright.sync_api import sync_playwright

    assert os.environ.get("ROS_LOCALHOST_ONLY") == "1"
    assert os.environ["ROS_DOMAIN_ID"] not in ("0", "42")
    info = client.info()
    before = client.query_state()
    assert info["backend"] == "sim" and info["control_framework"] == "ros2_control"
    assert not before["enabled"] and not before["command_ready"]
    original_frames = client.frames()
    original_timeout = client.settings()["values"]["motion.goal_timeout"]
    with sync_playwright() as pw:
        browser = pw.chromium.launch(args=["--enable-unsafe-swiftshader"])
        page = browser.new_page(viewport={"width": 1440, "height": 900})
        errors = []
        requests = []
        page.on("pageerror", lambda e: errors.append(str(e)))
        page.on("request", lambda r: requests.append(r.url) if r.method == "POST" else None)
        page.set_default_timeout(9000)

        def done(text):
            page.wait_for_function(
                "text => document.querySelector('#result').textContent.includes(text)", arg=text
            )

        def click(selector):
            page.locator(selector).click()

        try:
            page.goto(f"http://127.0.0.1:{port}/")
            page.wait_for_selector('#arm[data-rendered="true"]')
            assert page.locator("#scene").get_attribute("data-model-url") == "/robot/model.urdf"
            assert not requests
            assert not client.query_state()["command_ready"]
            canvas = page.locator("#arm")
            assert canvas.evaluate("el=>el.width>200 && el.height>150 && !!el.getContext('webgl2')")
            iso = canvas.screenshot()
            click("[data-view=top]")
            top = canvas.screenshot()
            assert len(iso) > 5000 and len(top) > 5000 and iso != top
            click("#reset-view")
            click("[data-motion=tcp]")
            page.locator("#cart-target-2").fill(str(before["positions"][2] * 1000 + 1.5))
            click("#cart-preview")
            done("直线路径可达")
            assert not client.query_state()["command_ready"]
            click("#enable")
            done("仿真已使能")
            assert client.query_state()["command_ready"]
            page.locator("#cart-duration").fill("0.8")
            click("#execute-cart")
            done("已到位")
            assert client.query_state()["positions"][2] == pytest.approx(
                before["positions"][2] + 0.0015, abs=0.0001
            )
            click("[data-motion=path]")
            page.locator("#segment-time").fill(".6")
            click("#record")
            click("[data-motion=joint]")
            page.locator("#joint-target-2").fill(str(before["positions"][2] * 1000))
            click("[data-motion=path]")
            click("#record-draft")
            click("#execute-path")
            done("已到位")
            assert client.query_state()["positions"] == pytest.approx(
                before["positions"], abs=0.0001
            )
            click("[data-motion=joint]")
            click("#plus")
            done("已到位")
            assert client.query_state()["positions"][2] == pytest.approx(
                before["positions"][2] + 0.001, abs=0.0001
            )
            assert not page.locator("#drag-follow, #follow-hold, #drag-live").count()
            click("[data-motion=tcp]")
            assert not page.locator("#jog-tcp").is_visible()
            assert not page.locator("[data-handle], #drag-tools").count()
            for axis in ("X", "Y", "Z", "R"):
                assert page.locator(f"[data-axis={axis}] circle").is_visible()
            ring = page.locator("[data-axis=R] circle").bounding_box()
            x, y = ring["x"] + ring["width"] / 2, ring["y"] + ring["height"] / 2
            initial = client.query_state()["positions"]
            old_yaw = page.locator("#cart-target-3").input_value()
            page.mouse.move(x, y)
            page.mouse.down()
            page.mouse.move(x + 4, y - 10, steps=6)
            page.mouse.up()
            assert page.locator("#cart-target-3").input_value() != old_yaw
            assert client.query_state()["positions"] == pytest.approx(initial)
            assert not any("/api/stream/" in url for url in requests)
            click("#stop")
            done("已停止")
            assert not client.query_state()["command_ready"]
            click("#disable")
            done("已失能")
            click("[data-tab=parameters]")
            name = "motion.goal_timeout"
            value = client.settings()["values"][name]
            changed = 2.7 if value != 2.7 else 3.2
            editor = page.locator(f'[data-parameter="{name}"]')
            for target in (changed, value):
                editor.fill(str(target))
                click("#settings-apply")
                page.wait_for_function(
                    "() => document.querySelector('#settings-apply').disabled && !document.querySelector('#settings .modified')"
                )
                done("参数已应用并回读")
                assert client.settings()["values"][name] == pytest.approx(target)
            click("[data-tab=frames]")
            assert len(page.locator("#reference-pose input").all()) == 4
            page.locator("#reference-pose-0").fill("2")
            click("#apply-reference")
            done("坐标已更新")
            assert client.frames()["reference"]["position"][0] == pytest.approx(0.002)
            click("[data-tab=calibration]")
            page.locator("#cal-kind").wait_for()
            _calibrate(page, client, click, done)
            click("[data-tab=diagnostics]")
            page.get_by_text("控制框架", exact=True).wait_for()
            click("#disable")
            done("已失能")
            current = client.query_state()
            assert not current["enabled"] and not current["command_ready"]
            assert not errors
        except Exception:
            print("Last UI result:", page.locator("#result").inner_text(), "errors:", errors)
            raise
        finally:
            page.close()
            browser.close()
            _reset_test_session(client, original_frames, original_timeout)


def _calibrate(page, client, click, done):
    # This fixture is synthetic: J4 turns around the same zero-offset flange.
    initial = client.query_state()
    assert client.frames()["tcp"]["active"] == "flange"
    name = "test_" + uuid.uuid4().hex[:8]
    page.locator("#cal-name").fill(name)
    page.locator("#cal-height").fill(str(initial["positions"][2] * 1000))
    page.locator("#cal-source").fill("Isolated simulation fixture")
    click("#cal-begin")
    done("标定任务已创建")
    for index, angle in enumerate((0, 15, -15, 8)):
        if index:
            click("[data-tab=control]")
            click("#enable")
            done("仿真已使能")
            click("[data-motion=joint]")
            click("#copy-joints")
            page.locator("#joint-target-3").fill(str(math.degrees(initial["positions"][3]) + angle))
            click("#movej")
            done("已到位")
            click("#stop")
            done("已停止")
            click("[data-tab=calibration]")
        if index == 3:
            page.locator("#cal-role").select_option("validation")
        click("#cal-take")
        done("已采集新反馈")
    click("#cal-solve")
    done("已完成求解")
    click("#cal-save")
    done("报告已保存")
    with page.expect_download() as download:
        click("#cal-download a:first-child")
    report = json.loads(download.value.path().read_text())
    assert report["identity"]["backend"] == "sim" and report["result"]["applicable"]
    assert report["result"]["validation"]["count"] == 1
    page.once("dialog", lambda d: d.accept())
    click("#cal-apply")
    done("标定结果已应用")
    assert client.frames()["tcp"]["active"] == name


def _reset_test_session(client, frames, timeout):
    # This client is pinned to the simulator instance checked above.
    snap = client.query_state()
    if snap["command_ready"] or snap["recovery_required"]:
        client.stop()
    if client.query_state()["enabled"]:
        client.disable()
    current = client.frames()
    if current != frames:
        client.configure_frames(
            tcp=frames["tcp"], reference=frames["reference"], revision=current["revision"]
        )
    settings = client.settings()
    if settings["values"]["motion.goal_timeout"] != timeout:
        client.configure_settings({"motion.goal_timeout": timeout}, revision=settings["revision"])
