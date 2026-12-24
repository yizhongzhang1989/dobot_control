"""Signed native path through the actual Backend, using only socket-pair firmware."""

from contextlib import closing
import socket
import time

import pytest

from dobot_control import admission, curve_admission
from dobot_control.ros2_hardware import Backend
from curve_device import CurveDevice
from test_curved import path
from test_hardware import enable


@pytest.fixture
def native_device(monkeypatch, paired_env):
    with closing(CurveDevice()) as device:
        monkeypatch.setattr(socket, "create_connection", device.connect)
        device.q = path()[0]
        yield device


def backend():
    return Backend(
        dict(
            backend="hardware",
            host="127.0.0.1",
            allow_motion=True,
            wide_motion=True,
            point_motion=True,
        )
    )


def submit(robot, *, rates=None):
    start, segments = path()
    if rates:
        for row, (speed, acceleration) in zip(segments, rates):
            row.update(speed=speed, acceleration=acceleration)
    _, changes = curve_admission.signed(
        admission.load_key(), robot.read()["firmware_epoch"], start, segments
    )
    robot.configure_parameters(changes)
    return segments


def tick(robot, goal):
    robot.command(goal)
    s = robot.read()
    assert not s["errors"], s["errors"]
    return s["firmware_motion"]


def wait_motion(robot, goal, predicate):
    until = time.monotonic() + 4
    while time.monotonic() < until:
        task = tick(robot, goal)
        if predicate(task):
            return task
        time.sleep(0.006)
    pytest.fail(str(robot.read()["firmware_motion"]))


def test_signed_arc_path_is_prefilled_and_finishes_from_measured_last_endpoint(native_device):
    with closing(backend()) as robot:
        enable(robot)
        segments = submit(robot, rates=[(1, 100), (60, 35), (100, 30)])
        assert not native_device.started  # parameter callback cannot actuate
        task = wait_motion(robot, segments[0]["positions"], lambda t: t["status"] == "succeeded")
        commands = [c for p, c in native_device.log if c.startswith(("MovL(", "Arc("))]
        assert len(commands) == len(native_device.finished) == 3
        assert "SpeedL=1,AccL=100,CP=100" in commands[0]
        assert "SpeedL=60,AccL=35,CP=100" in commands[1]
        assert "SpeedL=100,AccL=30,CP=0" in commands[-1]
        assert task["native_queue"]["acknowledged"] == 3
        for record in task["curve_feedback"]["records"]:
            assert record["endpoint"]["distance_m"] <= 0.003
            assert record["measured_speeds"]["samples"] > 0
        assert task["curve_feedback"]["records"][-1]["endpoint"]["within_tolerance"]
        robot.stop()
        assert not robot.armed and not robot.unconfirmed


def test_stop_clears_already_queued_arcs_and_no_replay_is_possible(native_device):
    native_device.duration = 0.5
    with closing(backend()) as robot:
        enable(robot)
        segments = submit(robot)
        goal = segments[0]["positions"]
        wait_motion(robot, goal, lambda t: t.get("native_queue", {}).get("acknowledged") == 3)
        admission.cancel_pending()
        robot.stop()
        finished = list(native_device.finished)
        started = list(native_device.started)
        time.sleep(0.2)
        assert native_device.finished == finished
        assert native_device.started == started and len(started) <= 1
        assert not native_device.queue
        assert not robot.armed and not robot.unconfirmed
        with pytest.raises(RuntimeError, match="gate"):
            robot.command(goal)


def test_withdrawn_start_and_rejected_arc_cannot_be_success(native_device):
    with closing(backend()) as robot:
        enable(robot)
        segments = submit(robot)
        admission.cancel_pending()
        with pytest.raises(RuntimeError):
            wait_motion(robot, segments[0]["positions"], lambda t: t["status"] == "succeeded")
        assert not native_device.started
        robot.stop()
