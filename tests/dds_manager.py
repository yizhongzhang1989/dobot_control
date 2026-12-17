"""ROS manager, driver watchdog and loopback commissioning tests."""

import os
import subprocess
import sys
import time

import pytest
from dds_support import ROOT, firmware, manager
from dobot_control.admission import authorize_enable, authorize_target
from loopback import wait


def test_manager_switches_and_watchdog(tmp_path):
    import numpy as np
    from types import SimpleNamespace

    with manager(tmp_path) as t:

        def active():
            return {
                c.name
                for c in t.call(t.list_client, t._List.Request()).controller
                if c.state == "active"
            }

        assert not t.read()["enabled"]
        wait(lambda: active() == {"joint_state_broadcaster"})
        assert t.namespace + "/joint_state_broadcaster/joint_states" in dict(
            t.node.get_topic_names_and_types()
        )
        t.set_enabled(True)
        t.select(t.position_controller)
        assert active() == {"joint_state_broadcaster", t.position_controller}
        wait(lambda: t.publisher.get_subscription_count())
        target = [0.03, 0.82, 0.123, 0.02]
        t.position(target)
        wait(lambda: np.allclose(t.read()["positions"], target, rtol=0, atol=1.0e-6))
        t.select(t.trajectory_controller)
        assert active() == {"joint_state_broadcaster", t.trajectory_controller}
        goal = [0.0, 0.8, 0.12, 0.0]
        plan = SimpleNamespace(
            times=[0.0, 0.5], positions=np.array([target, goal]), velocities=None
        )
        handle, result = t.trajectory(plan, [0.001, 0.001, 0.0001, 0.0015], 0.01, 3.0)
        assert handle.accepted and t.wait(result).result.error_code == 0
        wait(lambda: np.allclose(t.read()["positions"], goal, rtol=0, atol=1.0e-6))
        t.hold()
        wait(lambda: active() == {"joint_state_broadcaster"})
        t.watchdog(True)
        t.set_enabled(True)
        t.heartbeat()
        t.select(t.position_controller)
        wait(lambda: any("heartbeat expired" in e for e in t.read()["errors"]))
        assert not t.read()["command_ready"]
        wait(lambda: active() == {"joint_state_broadcaster"})


def test_read_only_plugin_start_stop_does_not_write(tmp_path):
    with firmware() as device:
        with manager(tmp_path, "hardware") as t:
            assert t.read()["device_mode"] == "disabled"
            assert t.read()["read_only"]
            with pytest.raises(RuntimeError):
                t.set_enabled(True)
            # Closing an already disabled local gate sends no firmware command.
            t.hold()
            assert not t.read()["enabled"]
        assert not device.log


def test_passive_shutdown_does_not_claim_an_external_stop(tmp_path):
    with firmware() as device:
        device.mode = 5  # Externally enabled before the observer starts.
        with manager(tmp_path, "hardware") as t:
            state = t.read()
            assert state["read_only"] and state["enabled"] and state["external_power"]
            assert not state["command_ready"]
            with pytest.raises(RuntimeError, match="no physical stop sent"):
                t.hold()
            assert t.read()["enabled"]
        # manager() also checks the shutdown log: exit code zero is insufficient.
        assert device.mode == 5 and not device.log


def test_signed_loopback_firmware_once_and_measured_terminal(tmp_path, paired_env):
    with firmware() as device, manager(tmp_path, "hardware", True) as t:
        assert t.read()["device_mode"] == "disabled"
        with pytest.raises(RuntimeError, match="authorization"):
            t.set_enabled(True)
        assert not device.log
        authorize_enable(t, True)
        t.set_enabled(True)
        t.select(t.position_controller)
        wait(lambda: t.publisher.get_subscription_count())
        q = [0.1, 0.6, 0.102, 0.2]
        # The queue controller starts moving before replying to the command.
        # Its 320 ms ACK delay exceeds both transport freshness timeouts.
        device.motion_delay = 0.32
        ticket = authorize_target(t, q)
        t.position(q)
        wait(lambda: device.mode == 7)
        device.q = q
        device.mode = 5
        timestamps = set()
        until = time.monotonic() + 0.26
        while time.monotonic() < until:
            sample = t.read()
            assert sample["connected"] and sample["command_ready"] and sample["feedback_age"] < 0.18
            assert sample["firmware_motion"]["status"] != "succeeded"
            timestamps.add(sample["timestamp_ms"])
            time.sleep(0.01)
        assert len(timestamps) >= 4
        assert t.read()["firmware_motion"]["id"] == ticket
        assert not t.read()["firmware_motion"]["acknowledged"]
        wait(lambda: t.read()["firmware_motion"]["status"] == "succeeded")
        assert sum(cmd.startswith("JointMovJ") for _, cmd in device.log) == 1
        t.hold()
        authorize_enable(t, False)
        t.set_enabled(False)
        assert not t.read()["enabled"]
        assert sum(cmd == "ResetRobot()" for _, cmd in device.log) == 1


def test_source_freeze_explicit_recovery_without_restart(tmp_path, paired_env):
    """Only a continuous freeze longer than 500 ms needs explicit recovery."""
    with firmware() as device, manager(tmp_path, "hardware", True, app=True) as robot:
        assert robot.enable()["command_ready"]
        before = robot.query_state()
        device.freeze = True
        time.sleep(0.58)
        device.freeze = False

        def latched():
            s = robot.query_state()
            return (
                s["connected"]
                and s["stop_unconfirmed"]
                and s["recovery_required"]
                and not s["ros2_control"]["stopping"]
            )

        wait(latched, timeout=6.0)
        failed = robot.query_state()
        assert failed["enabled"] and not failed["command_ready"] and failed["last_fault"]
        assert failed["feedback_generation"] == before["feedback_generation"]
        assert failed["feedback_issue"]["reason"] == "source_timestamp_frozen"
        assert failed["feedback_issue"]["freeze_ms"] > 500
        with pytest.raises(RuntimeError):
            robot.enable()
        assert not any(
            cmd.startswith(("JointMovJ", "Continue", "DisableRobot")) for _, cmd in device.log
        )
        with robot.scoped(None) as external:
            held = external.stop()
        assert held["instance_id"] == before["instance_id"]
        assert not held["errors"] and not held["command_ready"] and not held["recovery_required"]
        assert held["enabled"] and not held["stop_unconfirmed"]
        assert "control_lease" not in held
        assert not robot.disable()["enabled"]
        assert sum(cmd == "EnableRobot()" for _, cmd in device.log) == 1
        assert sum(cmd == "DisableRobot()" for _, cmd in device.log) == 1


def test_benchmark_two_authorized_endpoints_loopback(tmp_path, monkeypatch):
    import json

    assert os.environ.get("ROBOT_TEST_ROS") == "1"
    assert os.environ.get("ROS_LOCALHOST_ONLY") == "1"
    monkeypatch.setenv("XDG_STATE_HOME", str(tmp_path / "state"))
    folder = tmp_path / "stage-01"
    folder.mkdir()
    with firmware() as device:
        device.vertical_fixture = True
        # Isolate the simulated device's 8 ms clock from the recorder's
        # Python interpreter and DDS teardown. Keep real timestamps and the
        # same 20 ms measurement-quality limit as the physical test.
        subprocess.run(
            [
                sys.executable,
                "-c",
                """import json,sys
from pathlib import Path
from dobot_control.benchmark import run
from dobot_control.vertical import VerticalStroke
run("127.0.0.1", VerticalStroke(1,json.loads(sys.argv[1])), Path(sys.argv[2]))
""",
                json.dumps(device.q),
                str(folder),
            ],
            cwd=ROOT,
            timeout=45,
            check=True,
        )
        commands = [cmd for _, cmd in device.log if cmd.startswith("JointMovJ")]
        assert len(commands) == 2 and device.mode == 4
        for name in ("rise", "return"):
            data = json.loads((folder / (name + ".json")).read_text())
            assert data["quality"]["accepted"] and abs(abs(data["travel"]) - 4) < 0.01


def test_hardware_api_shared_commands_and_physical_stop_on_loopback(tmp_path, paired_env):
    """End-to-end app -> authenticated plugin -> loopback; never an actual robot."""
    with firmware() as device, manager(tmp_path, "hardware", True, app=True) as robot:
        assert robot.query_state()["mode"] == "disabled"
        with pytest.raises(RuntimeError):
            robot.movej([0.1, 0.6, 0.101, 0.2])
        assert not device.log
        assert robot.enable()["command_ready"]
        q = [0.1, 0.6, 0.101, 0.2]
        task = robot.movej(q)
        wait(lambda: device.mode == 7)
        device.q = q
        device.mode = 5
        assert robot.wait(task, timeout=4.0)["status"] == "succeeded"
        device.motion_delay = 0.35
        task = robot.movej([0.1, 0.6, 0.102, 0.2])
        wait(lambda: device.mode == 7)
        stop_requested = time.monotonic()
        stopped = robot.stop()
        assert time.monotonic() - stop_requested < 0.32
        assert not stopped["command_ready"] and not stopped["stop_unconfirmed"]
        assert robot.motion(task["id"])["status"] == "cancelled"
        assert not robot.disable()["enabled"]
        assert sum(cmd.startswith("JointMovJ") for _, cmd in device.log) == 2
        assert sum(cmd == "ResetRobot()" for _, cmd in device.log) == 1
