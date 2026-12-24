"""Full ROS manager/application/30003 queue on localhost firmware only."""

import os
import time
import json

import pytest

from dobot_control import model as m
from dobot_control.curved import MAX_SEGMENTS
from curve_device import CurveDevice
import dds_support
from loopback import wait
from test_curved import path

pytestmark = pytest.mark.skipif(os.getenv("ROBOT_TEST_ROS") != "1", reason="isolated DDS only")


@pytest.mark.parametrize(
    "finish",
    [
        "complete",
        "stop",
        "heartbeat",
        "features",
        "session",
        "large",
        "large_stop",
        "large_heartbeat",
        "capacity",
    ],
)
def test_native_curve_ros_execution_and_cancel(tmp_path, monkeypatch, paired_env, finish):
    monkeypatch.setattr(dds_support, "Device", CurveDevice)
    with dds_support.firmware() as device:
        try:
            start, segments = path()
            if finish == "capacity":
                from test_curve_capacity import circular_segments

                start, segments = circular_segments(MAX_SEGMENTS)
                assert len(json.dumps(dict(native_segments=segments))) < 262144
            large = finish.startswith("large")
            if finish in ("features", "session") or large:
                from robot_calibration_ros.tcp_verification.adapters.m1.scara_board import route
                from robot_calibration_ros.tcp_verification.adapters.m1.curve_request import (
                    segments_for,
                    waypoint,
                )

                start = m.ik(m.pose(0.27, 0.02, 0.13, 1), start)
                points = [
                    [0.26, 0.04, 0.10],
                    [0.28, 0.04, 0.10],
                    [0.26, 0.06, 0.10],
                    [0.28, 0.06, 0.10],
                ]
                if large:
                    points = [
                        [0.26 + col * 0.005, 0.04 + row * 0.005, 0.10]
                        for row in range(10)
                        for col in range(12)
                    ]
                board = dict(
                    reference=dict(xyz=points),
                    targets=[dict(index=i, point_m=p) for i, p in enumerate(points)],
                    tilt_deg=0,
                    path_mode="rounded",
                    point_distance_mm=0,
                    visit_speeds={k: 100 for k in ("traverse", "approach", "lift", "return")},
                    visit_accelerations={
                        k: 100 for k in ("traverse", "approach", "lift", "return")
                    },
                )
                steps = route(board, start, [0, 0, 0], position_only=True)
                segments = segments_for(steps)
                assert len(segments) > 16
                if large:
                    assert len(steps) == 601
            device.q = start
            device.duration = (
                0.10
                if finish == "large"
                else (
                    0.15
                    if finish in ("features", "session")
                    else 0.2
                    if finish == "complete"
                    else 1
                )
            )
            with dds_support.manager(
                tmp_path, "hardware", True, app=True, wide=True, point=True
            ) as robot:
                info = robot.info()
                assert info["native_curve_limits"]["protocol"] == "native_curve_v1"
                assert info["native_curve_limits"]["max_speed_l"] == 100
                assert info["native_curve_limits"]["max_legs"] == MAX_SEGMENTS
                assert not device.started
                robot.enable()
                wait(lambda: robot.query_state()["command_ready"])
                if finish == "session":
                    from curve_session import execute

                    result = execute(robot, board, steps, tmp_path)
                    assert not robot.query_state()["ros2_control"]["armed"]
                    assert result["completed_rounds"] == 1
                    return
                preview = robot.preview_curves(segments)
                assert preview["segments"] == segments and not preview["motion_authorized"]
                receipt = robot.submit_curves(preview)
                assert receipt["status"] == "accepted", receipt
                mid = receipt["motion_id"]
                if finish in ("complete", "features", "large"):
                    seen = []
                    deadline = time.monotonic() + (135 if large else 15)
                    while time.monotonic() < deadline:
                        report = robot.pulse_curves(mid, len(seen))
                        assert report["status"] in ("running", "succeeded"), report
                        seen.extend(report["completed"])
                        if report["status"] == "succeeded":
                            break
                        time.sleep(0.04)
                    assert report["status"] == "succeeded" and len(seen) == len(segments)
                    (tmp_path / "curve-feedback.json").write_text(
                        json.dumps(dict(records=seen, segments=segments, trace=device.trace))
                    )
                    assert all(
                        r["measured_speeds"] and r["measured_speeds"]["samples"] for r in seen
                    ), [i for i, r in enumerate(seen) if not r["measured_speeds"]]
                    assert all(r["distance_m"] <= 0.003 for r in seen), seen
                    assert seen[-1]["endpoint_observed"], seen
                    assert m.near(robot.query_state()["positions"], segments[-1]["positions"])
                    last = robot.query_state()["last_motion"]
                    assert last["id"] == mid and last["completed_count"] == len(segments)
                    assert "completed" not in last and len(json.dumps(last)) < 4096
                    assert len(robot.motion(mid)["completed"]) == len(segments)
                    if finish in ("features", "large"):
                        previous_ms = -1
                        for step, sample in zip(steps, seen):
                            waypoint(sample, step, [0, 0, 0], previous_ms)
                            previous_ms = sample["timestamp_ms"]
                        assert len(device.finished) == len(segments)
                        assert len([s for s in steps if s["phase"] == "position"]) == (
                            120 if large else 4
                        )
                elif finish in ("stop", "large_stop", "capacity"):

                    def awaiting_start():
                        # A maximal preview also needs a live client during
                        # driver admission; a stopped test owner must not
                        # accidentally turn this into the watchdog test.
                        report = robot.pulse_curves(mid, 0)
                        assert report["status"] == "running", report
                        return device.started

                    wait(awaiting_start)
                    robot.stop()
                else:
                    wait(lambda: device.started)
                    wait(lambda: robot.motion(mid)["status"] == "aborted", timeout=4)
                if finish not in ("complete", "features", "large"):
                    started = list(device.started)
                    time.sleep(0.15)
                    assert device.started == started and len(started) <= 1
                    assert not device.queue
                robot.stop()
                wait(lambda: not robot.query_state()["ros2_control"]["claimed"])
                assert not robot.query_state()["stop_unconfirmed"]
                assert robot.submit_curves(preview)["status"] == "rejected"
        finally:
            device.close()
