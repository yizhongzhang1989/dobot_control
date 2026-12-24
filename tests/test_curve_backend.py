"""Signed native path through the actual Backend, using only socket-pair firmware."""

from contextlib import closing
import socket
import threading
import time

import pytest

from dobot_control import admission, curve_admission, curved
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


@pytest.mark.parametrize("withdrawal", ["stop", "generation", "expiry"])
def test_geometry_worker_cannot_outlive_its_start_authority(native_device, monkeypatch, withdrawal):
    entered, resume = threading.Event(), threading.Event()
    original = curved.plan

    def delayed_plan(*args):
        entered.set()
        assert resume.wait(2)
        return original(*args)

    monkeypatch.setattr(curved, "plan", delayed_plan)
    with closing(backend()) as robot:
        enable(robot)
        segments = submit(robot)
        assert not entered.is_set()  # parameter callback only authenticates/stages
        goal = segments[0]["positions"]
        try:
            robot.command(goal)
            assert entered.wait(1)
            # Status publication stays available while planning is pending.
            assert robot.read()["firmware_motion"]["status"] == "preflight"
            assert not native_device.started
            if withdrawal == "stop":
                robot.stop()
            elif withdrawal == "generation":
                admission.cancel_pending()
            else:
                robot._expires = time.monotonic() - 1
        finally:
            resume.set()
            robot._worker.join(1)
        assert not robot._worker.is_alive()
        if withdrawal == "stop":
            assert robot._curve is None and robot.device.wide_move is None
        else:
            with pytest.raises(RuntimeError):
                wait_motion(robot, goal, lambda t: t["status"] == "succeeded")
            robot.stop()
        assert not native_device.started and not native_device.queue


def test_entire_geometry_is_validated_before_first_firmware_command(native_device):
    with closing(backend()) as robot:
        enable(robot)
        start, segments = path()
        segments[-1]["speed"] = 0  # signed, but invalid at the end of the path
        _, changes = curve_admission.signed(
            admission.load_key(), robot.read()["firmware_epoch"], start, segments
        )
        robot.configure_parameters(changes)
        with pytest.raises(ValueError, match="SpeedL"):
            wait_motion(robot, segments[0]["positions"], lambda t: t["status"] == "succeeded")
        assert not native_device.started and not native_device.queue
        robot.stop()
