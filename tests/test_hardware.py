"""Wire tests: every connection is redirected to an in-process socket pair."""

import socket
from contextlib import closing
import threading
import time

import pytest

from dobot_control import admission, model as m, protocol
from dobot_control.cli import diagnose
from dobot_control.hardware import STEP, FeedbackClock
from dobot_control.ros2_hardware import Backend
from loopback import Device, packet, wait


@pytest.mark.parametrize("offset,value", [(0, 0), (48, 0), (1031, 1), (1026, 7)])
def test_invalid_feedback(offset, value):
    b = packet([0.1, 0.6, 0.1, 0.2])
    b[offset] = value
    with pytest.raises(ValueError):
        protocol.decode(b)


def test_frames_are_not_relabelled():
    b = packet([0.1, 0.6, 0.1, 0.2])
    b[1012] = 3
    s = protocol.decode(b)
    assert s["errors"] and s["tcp_pose"] is None


def test_duplicate_frame_does_not_refresh_measurement_time():
    clock = FeedbackClock()
    assert clock.accept(1000, 1.0)
    for i in range(1, 13):
        assert not clock.accept(1000, 1.0 + 0.008 * i)
    assert clock.issue is None
    assert clock.accept(1104, 1.104)
    assert clock.stats["duplicates"] == 12
    with pytest.raises(ValueError, match="source_timestamp_gap"):
        clock.accept(1308, 1.112)


def test_persistent_oscillator_drift_is_not_a_growing_queue():
    clock = FeedbackClock()
    for i in range(27000):
        assert clock.accept(1000 + i * 100, i * 0.100008)
    assert clock.stats["backlog_ms"] < 1.0
    with pytest.raises(ValueError, match="arrival_gap"):
        clock.accept(1000 + 27000 * 100, 27000 * 0.100008 + 0.15)


def test_slowly_accumulating_backlog_cannot_escape_age_limit():
    clock = FeedbackClock()
    with pytest.raises(ValueError, match="network_backlog"):
        for i in range(2000):
            clock.accept(1000 + i * 8, i * 0.0082)


@pytest.fixture
def device(monkeypatch, paired_env):
    dev = Device()
    monkeypatch.setattr(socket, "create_connection", dev.connect)
    return dev


def backend():
    return Backend(dict(backend="hardware", allow_motion=True, host="127.0.0.1"))


def authorize(c, op, target=None):
    ticket, changes = admission._signed_parameters(
        admission.load_key(), c.read()["firmware_epoch"], op, target or [0.0] * 4
    )
    c.configure_parameters(changes)
    return ticket, changes


def enable(c):
    authorize(c, admission.ENABLE)
    c.enable(True)
    c.command(c.read()["positions"])


def submit(c, goal, *, wait_ack=True):
    ticket, _ = authorize(c, admission.MOVE, goal)

    def write():
        c.command(goal)
        motion = c.read()["firmware_motion"]
        if motion["status"] == "aborted":
            raise RuntimeError(motion["error"])
        return motion["status"] == "running" and (not wait_ack or motion["acknowledged"])

    wait(write)
    return ticket


def test_wrist_edge_uses_actual_arrival_error_and_quiet_window(device):
    device.q = m.si([2.205, -4.121, 245, -359])
    goal = m.si([2.205, -4.121, 245, -360])
    with closing(backend()) as c:
        enable(c)
        submit(c, goal)
        device.target_override = goal
        device.q = m.si([2.205, -4.121, 245, -360.10])
        device.mode = 5
        wait(lambda: c.read()["positions"][3] < goal[3] - m.TOL[3])
        time.sleep(0.15)
        assert c.read()["firmware_motion"]["status"] == "running"
        device.q = m.si([2.205, -4.121, 245, -360.002747])
        wait(lambda: m.near(c.read()["positions"], goal))
        assert c.read()["firmware_motion"]["status"] == "running"
        wait(lambda: c.read()["firmware_motion"]["status"] == "succeeded")
        assert c.read()["positions"] == pytest.approx(device.q)
        assert c.read()["command_ready"]
        assert sum(cmd.startswith("JointMovJ(") for _, cmd in device.log) == 1
        c.stop()


def test_retired_position_tickets_cannot_arm_motion(device):
    with closing(
        Backend(
            dict(
                backend="hardware",
                allow_motion=True,
                host="127.0.0.1",
                wide_motion=True,
                point_motion=True,
                native_jog=True,
            )
        )
    ) as c:
        enable(c)
        for op in (701, 702, 703, 704, 705, 706, 707, 712, 713, 714, 715, 716):
            with pytest.raises(RuntimeError, match="invalid or expired hardware authorization"):
                authorize(c, op, device.q.copy())
        assert not any(cmd.startswith(("JointMovJ(", "MoveJog(", "MovL(")) for _, cmd in device.log)


@pytest.mark.parametrize("axis", range(4))
@pytest.mark.parametrize("side", (0, 1))
def test_release_offset_is_scoped_to_the_observed_edge(device, axis, side):
    edge = m.si([0, 45, 100, 0])
    edge[axis] = m.BOUNDS[axis][side]
    sign = 1 if side else -1
    raw = edge.copy()
    raw[axis] += sign * m.POWER_SHIFT[axis] * 0.8
    device.q = raw.copy()
    with closing(backend()) as c:
        enable(c)
        state = c.read()
        assert state["positions"] == pytest.approx(raw)
        assert state["native_target_positions"] == pytest.approx(raw)
        assert state["control_positions"] == pytest.approx(edge)
        assert state["command_ready"] and not any(p == 30003 for p, _ in device.log)
        with pytest.raises(ValueError, match="command envelope"):
            authorize(c, admission.MOVE, raw)
        device.q = edge.copy()
        device.q[axis] -= sign * m.HOLD_NOISE[axis]
        wait(lambda: c.device.power_hold is None)
        device.q = raw.copy()
        wait(lambda: c.read()["errors"])
        assert not c.read()["command_ready"]
        device.q = edge.copy()
        c.stop()


def test_enable_accepts_measured_release_shift_but_not_arbitrary_reposition(device):
    device.q = m.si([2, 50, 4.989624, 28.112])
    device.enable_shift = m.si([0, 0, 0.010376, -0.0998])
    with closing(backend()) as c:
        enable(c)
        assert c.read()["command_ready"] and not c.device.power_hold
        assert not any(p == 30003 for p, _ in device.log)
        assert c.anchor == pytest.approx(m.si([2, 50, 5, 28.0122]))


def test_disable_records_release_shift_without_commanding_a_return(device):
    with closing(backend()) as c:
        enable(c)
        c.stop()
        device.disable_wrist_shift = -0.003
        authorize(c, admission.DISABLE)
        c.enable(False)
        s = c.read()
        evidence = s["last_disable"]
        assert evidence["outside_arrival_tolerance"] and not s["enabled"]
        assert evidence["shift_si"] == pytest.approx([0.0, 0.0, 0.0, -0.003])
        assert evidence["after_ms"] > evidence["before_ms"]
        assert not any(port == 30003 for port, _ in device.log)


def test_observation_never_writes(device):
    with closing(Backend(dict(backend="hardware", host="127.0.0.1"))) as c:
        assert c.read()["positions"] == pytest.approx(device.q)
        c.stop()
        for fn in [lambda: c.enable(True), lambda: c.command(device.q)]:
            with pytest.raises(RuntimeError):
                fn()
        device.drop = True
        wait(lambda: not c.read()["connected"])
        assert not c.read()["command_ready"]
    assert not device.log


def test_commissioning_correlates_independent_queries(device):
    report = diagnose("127.0.0.1", 8)
    assert not report["blockers"]
    assert report["dashboard"]["GetAngle"][2] == pytest.approx(100.0)
    device.dashboard_override = {
        "GetAngle()": "0,0,0,0",
        "GetPose()": "0,0,0,0",
        "GetErrorID()": "[[-2],[],[31],[],[]]",
    }
    device.reject_query = True
    report = diagnose("127.0.0.1", 8)
    assert "ErrorID=-1" in report["dashboard_errors"]["RobotMode"]
    assert report["dashboard"]["GetErrorID"][2] == [31]
    assert len(report["blockers"]) == 4
    assert {cmd for port, cmd in device.log if port == 29999} == {
        "RobotMode()",
        "GetAngle()",
        "GetPose()",
        "GetErrorID()",
    }
    assert all(port == 29999 for port, _ in device.log)


def test_m1_extended_feedback_and_multiline_alarms(device):
    q = m.native(device.q)
    x, y, z, yaw = m.xyzr(m.fk(device.q))
    device.dashboard_override = {
        "GetAngle()": ",".join(map(str, q)) + ",0.000000,0.000000",
        "GetPose()": f"{1000 * x},{1000 * y},{1000 * z},{yaw / m.SCALE[0]},Right",
        "GetErrorID()": "[\n\t[],\n\t[],\n\t[],\n\t[],\n\t[],\n\t[]\n]\n",
    }
    report = diagnose("127.0.0.1", 8)
    assert not report["blockers"]
    assert report["dashboard"]["arm_orientation"] == "Right"
    assert report["dashboard"]["GetAngle"] == pytest.approx(q)
    device.dashboard_override.update(
        {
            "GetAngle()": "0,0,100,0,0,1",
            "GetPose()": "300,50,100,30,Unknown",
            "GetErrorID()": "[[],[],[],[],[],[]]},GetErrorID();0,{[[],[],[],[],[]]",
        }
    )
    assert set(diagnose("127.0.0.1", 5)["dashboard_errors"]) == {
        "GetAngle",
        "GetPose",
        "GetErrorID",
    }


@pytest.mark.parametrize("raw", ["[]", "[[],0,0,0,0]", "[[true],[],[],[],[]]", "not-json"])
def test_missing_alarm_groups_cannot_pass_commissioning(device, raw):
    device.dashboard_override["GetErrorID()"] = raw
    report = diagnose("127.0.0.1", 5)
    assert report["blockers"]
    assert "GetErrorID" in report["dashboard_errors"]


def test_verified_stop_allows_attachment_without_power_cycle_or_read_side_effects(device):
    with closing(backend()) as c:
        enable(c)
        c.stop()
        wire = list(device.log)
        wait(lambda: c.read()["attachable"])
        state = c.read()
        assert state["enabled"] and not state["command_ready"]
        assert not c.armed and not c.device.interrupted and not state["stop_unconfirmed"]
        assert device.log == wire
        authorize(c, admission.ATTACH, state["positions"])
        c.enable(True)
        assert c.read()["command_ready"]
        assert not any(
            cmd.startswith(("EnableRobot(", "DisableRobot(", "Continue(", "MovL(", "JointMovJ("))
            for _, cmd in device.log[len(wire) :]
        )


def test_attaching_to_powered_drive_never_powers_it_back_on(device):
    device.mode = 5
    with closing(backend()) as c:
        wait(lambda: c.read()["attachable"])
        start = c.read()["positions"]
        with pytest.raises(RuntimeError):
            authorize(c, admission.ATTACH, [*start[:3], start[3] + 0.2])
        authorize(c, admission.ATTACH, start)
        device.mode = 4
        wait(lambda: not c.read()["enabled"])
        with pytest.raises(RuntimeError):
            c.enable(True)
        assert not c.armed and not c.device.interrupted and not device.log


@pytest.mark.parametrize("change", ["disable", "drag", "move", "position"])
@pytest.mark.parametrize("observed", [False, True])
def test_attachment_rechecks_device_after_dashboard_queries(device, monkeypatch, change, observed):
    device.mode = 5
    with closing(backend()) as c:
        wait(lambda: c.read()["attachable"])
        start = c.read()["positions"]
        authorize(c, admission.ATTACH, start)
        query = protocol.read_dashboard

        def changed(*args, **kwargs):
            result = query(*args, **kwargs)
            if change == "position":
                device.q[0] += 0.01
                wait(lambda: not m.near(c.device.read()["positions"], start))
            else:
                device.mode = {"disable": 4, "drag": 6, "move": 7}[change]
                wait(lambda: c.device.read()["robot_mode"] == device.mode)
            return result

        monkeypatch.setattr(protocol, "read_dashboard", changed)
        samples = []
        with pytest.raises(RuntimeError, match="changed before sending"):
            if observed:
                c.enable_observed(True, lambda: samples.append(c.read()))
            else:
                c.enable(True)
        if observed:
            assert len(samples) == 4 and all(s["connected"] for s in samples)
        assert not c.armed
        assert all(
            cmd in ("RobotMode()", "GetAngle()", "GetPose()", "GetErrorID()")
            for _, cmd in device.log
        )


def test_dashboard_denied_or_bad_start(device):
    with closing(backend()) as c:
        device.reject_query = True
        with pytest.raises(RuntimeError, match="ErrorID=-1"):
            enable(c)
        device.reject_query = False
        device.q[2] = 0.0001
        wait(lambda: c.read()["positions"][2] < 0.005)
        with pytest.raises(ValueError):
            enable(c)
        assert all(cmd == "RobotMode()" for _, cmd in device.log)


def test_motion_requires_measured_completion_and_never_reissues(device):
    with closing(backend()) as c:
        with pytest.raises(RuntimeError, match="another controller"):
            backend()
        enable(c)
        with pytest.raises(RuntimeError):
            authorize(c, admission.MOVE, [0.2, 0.6, 0.1, 0.2])
        goal = [0.1, 0.6, 0.102, 0.2]
        ticket = submit(c, goal)
        for _ in range(80):
            c.command(goal)
        assert [cmd for port, cmd in device.log if port == 30003][0] == "Sync()"
        assert device.log[-1][0] == 30003 and "102.000000" in device.log[-1][1]
        assert sum(cmd.startswith("JointMovJ") for _, cmd in device.log) == 1
        time.sleep(0.16)
        assert c.read()["firmware_motion"]["status"] == "running"
        device.q = goal
        device.mode = 5
        wait(lambda: c.read()["firmware_motion"]["status"] == "succeeded")
        assert c.read()["firmware_motion"]["id"] == ticket
        assert c.read()["positions"] == pytest.approx(goal)
        authorize(c, admission.DISABLE)
        c.enable(False)
        assert not c.read()["enabled"]


@pytest.mark.parametrize(
    "reply",
    [
        {"GetErrorID()": "[[-2],[],[],[],[],[]]"},
        {"GetAngle()": "0,0,0,0,0,0"},
        {"GetPose()": "0,0,0,0,Right"},
    ],
)
def test_dashboard_disagreement_blocks_enable_before_write(device, reply):
    with closing(backend()) as c:
        device.dashboard_override = reply
        with pytest.raises(RuntimeError):
            enable(c)
        assert not c.read()["enabled"]
        assert all(
            cmd in ("GetPose()", "GetAngle()", "GetErrorID()", "RobotMode()")
            for _, cmd in device.log
        )


def test_queue_fence_failure_rejects_goal_without_continue(device):
    with closing(backend()) as c:
        enable(c)
        assert c.read()["queue_running"] and c.read()["command_ready"]
        device.reject_sync = True
        with pytest.raises(RuntimeError, match="Sync rejected"):
            submit(c, [0.1, 0.6, 0.101, 0.2])
        assert [cmd for port, cmd in device.log if port == 30003] == ["Sync()"]
        assert not any(cmd == "Continue()" for _, cmd in device.log)
        assert c.read()["recovery_required"]
        c.stop()


def test_initial_shutdown_cannot_stop_someone_elses_enabled_device(device):
    device.mode = 5
    with closing(backend()) as c:
        c.stop()
        assert c.read()["enabled"] and not c.read()["command_ready"]
    assert not device.log


def test_target_joint_limit_message_is_specific_to_controller_group(device):
    device.dashboard_override["GetErrorID()"] = "[[18],[],[],[],[],[]]"
    alarm = protocol.read_alarm("127.0.0.1")
    assert "目标位置触发关节限位" in alarm["message"] and "J1" not in alarm["message"]
    device.dashboard_override["GetErrorID()"] = "[[],[18],[],[],[],[]]"
    assert protocol.read_alarm("127.0.0.1")["message"] == "伺服 1报警 18"


def test_clear_ticket_cannot_clear_a_new_alarm_episode(device, monkeypatch):
    # Change the episode between ROS signing and driver acceptance, keeping
    # the same connection, power, error code and hardware challenge.
    device.mode = 9
    device.dashboard_override["GetErrorID()"] = "[[18],[],[],[],[],[]]"
    staged = {}
    monkeypatch.setattr(admission, "_send", lambda _, changes: staged.update(changes))
    with closing(backend()) as c:
        wait(lambda: (c.read().get("controller_alarm") or {}).get("groups"))
        original = c.read()
        admission.authorize_clear_error(c, original, admission.cancel_generation())
        device.mode = 4
        wait(lambda: c.read()["robot_mode"] == 4)
        device.mode = 9
        wait(lambda: (c.read().get("controller_alarm") or {}).get("groups"))
        current = c.read()
        assert current["firmware_epoch"] == original["firmware_epoch"]
        assert current["controller_alarm"]["since_ms"] != original["controller_alarm"]["since_ms"]
        with pytest.raises(RuntimeError, match="invalid or expired"):
            c.configure_stop_recovery(staged)
        assert all(cmd == "GetErrorID()" for _, cmd in device.log)


def test_controller_alarm_is_not_a_recoverable_target_rejection(device):
    with closing(backend()) as c:
        enable(c)
        device.mode = 9
        wait(lambda: c.read()["recovery_required"])
        assert not c.read()["command_ready"]
        with pytest.raises(RuntimeError):
            authorize(c, admission.MOVE, [0.1, 0.6, 0.101, 0.2])
        assert not any(port == 30003 or cmd == "ClearError()" for port, cmd in device.log)
        # Only the external fixture resolves the physical error.
        device.mode = 5
        wait(lambda: c.device.read()["robot_mode"] == 5)
        assert not c.read()["command_ready"]
        c.stop()
        assert sum(cmd == "EnableRobot()" for _, cmd in device.log) == 1


def test_fine_only_deployment_keeps_its_cumulative_envelope(device):
    with closing(backend()) as c:
        enable(c)
        c.stop()
        authorize(c, admission.DISABLE)
        c.enable(False)
        anchor = c.anchor.copy()
        device.q[3] += 0.18
        wait(lambda: m.near(c.read()["positions"], device.q))
        with pytest.raises(RuntimeError, match="commissioning envelope"):
            enable(c)
        assert c.anchor == anchor
        assert sum(cmd == "EnableRobot()" for _, cmd in device.log) == 1


@pytest.mark.parametrize("failure", ["feedback", "echo", "stop"])
def test_uncertain_result_latches_without_replay(device, failure):
    with closing(backend()) as c:
        enable(c)
        device.echo_bad = failure == "echo"
        if device.echo_bad:
            with pytest.raises(RuntimeError, match="unmatched"):
                submit(c, [0.1, 0.6, 0.102, 0.2])
        else:
            submit(c, [0.1, 0.6, 0.102, 0.2])
            if failure == "feedback":
                device.drop = True
                wait(lambda: c.read()["recovery_required"])
            else:
                device.reject_stop = True
        if failure == "echo":
            c.stop()
        else:
            with pytest.raises(RuntimeError):
                c.stop()
        report = c.read()
        assert report["firmware_motion"]["status"] == "aborted"
        assert not report["command_ready"]
        with pytest.raises(RuntimeError):
            c.enable(True)
        assert sum(port == 30003 and cmd != "Sync()" for port, cmd in device.log) == 1
        assert (29999, "ResetRobot()") in device.log
        device.drop = device.reject_stop = False
        wait(lambda: c.read()["connected"])
        if report["stop_unconfirmed"]:
            authorize(c, admission.RECOVER)
        c.stop()
        assert not c.read()["recovery_required"]
        assert not c.read()["command_ready"]


def test_disagreeing_firmware_never_gets_a_move(device):
    with closing(backend()) as c:
        enable(c)
        device.bad_solution = True
        with pytest.raises(RuntimeError, match="firmware solution"):
            submit(c, [0.1, 0.6, 0.102, 0.2])
        assert not any(port == 30003 or cmd == "ResetRobot()" for port, cmd in device.log)


def test_stop_requested_during_preflight_never_submits(device, monkeypatch):
    entered = threading.Event()
    resume = threading.Event()
    original = protocol.verify_target

    def slow_query(*args):
        entered.set()
        assert resume.wait(2)
        return original(*args)

    monkeypatch.setattr(protocol, "verify_target", slow_query)
    with closing(backend()) as c:
        enable(c)
        goal = [0.1, 0.6, 0.102, 0.2]
        authorize(c, admission.MOVE, goal)
        c.command(goal)
        assert entered.wait(1)
        c.stop()
        resume.set()
        c._worker.join(1.0)
        assert not c.read()["command_ready"]
        assert c.read()["firmware_motion"]["status"] == "cancelled"
        assert all(port != 30003 or cmd == "Sync()" for port, cmd in device.log)


def test_failed_stop_survives_restart_until_explicit_hold(device):
    c = backend()
    enable(c)
    submit(c, [0.1, 0.6, 0.102, 0.2])
    device.reject_stop = True
    with pytest.raises(RuntimeError):
        c.close()
    device.mode = 5
    device.reject_stop = False
    device.log.clear()
    with closing(backend()) as restarted:
        assert restarted.read()["recovery_required"]
        with pytest.raises(RuntimeError):
            enable(restarted)
        with pytest.raises(RuntimeError):
            restarted.stop()
        assert not device.log
        authorize(restarted, admission.RECOVER)
        restarted.stop()
        assert not restarted.read()["recovery_required"]
        assert all(port != 30003 for port, _ in device.log)
    with closing(backend()) as clean:
        assert not clean.read()["recovery_required"]


def test_unsigned_tampered_and_replayed_commands_never_reach_firmware(device):
    with closing(backend()) as c:
        with pytest.raises(RuntimeError):
            c.enable(True)
        assert not device.log
        _, params = authorize(c, admission.ENABLE)
        with pytest.raises(RuntimeError):
            c.configure_parameters(params)
        c.enable(True)
        c.command(c.read()["positions"])
        goal = [0.1, 0.6, 0.102, 0.2]
        with pytest.raises(RuntimeError, match="authorization"):
            c.command(goal)
        _, params = admission._signed_parameters(
            admission.load_key(), c.read()["firmware_epoch"], admission.MOVE, goal
        )
        params["firmware.endpoint"][2] += 0.001
        with pytest.raises(RuntimeError):
            c.configure_parameters(params)
        _, params = authorize(c, admission.MOVE, goal)
        with pytest.raises(RuntimeError):
            c.configure_parameters(params)
        assert all(port != 30003 for port, _ in device.log)


def test_expiring_and_reordered_position_writes_are_fenced(device, monkeypatch):
    with closing(backend()) as c:
        enable(c)
        goal = [0.1, 0.6, 0.102, 0.2]
        monkeypatch.setattr(admission, "TICKET_LIFE", 0.05)
        authorize(c, admission.MOVE, goal)
        time.sleep(0.06)
        with pytest.raises(RuntimeError, match="expired"):
            c.command(goal)
        assert c.read()["recovery_required"]
        assert all(port != 30003 for port, _ in device.log)


@pytest.mark.parametrize("interruption", [None, 7, 9, 11])
def test_released_drag_is_one_shot_and_rejects_other_motion_or_alarm(device, interruption):
    with closing(
        Backend(dict(backend="hardware", allow_motion=True, wide_motion=True, host="127.0.0.1"))
    ) as c:
        enable(c)
        c.stop()
        original = device.q.copy()
        wire = list(device.log)
        device.mode = 6
        wait(lambda: c.read()["physical_teach"]["active"])
        device.q = [0.7, -0.4, 0.14, 0.1]
        if interruption:
            # The native reader sees the interruption even if the manager misses it.
            device.mode = interruption
            wait(lambda: c.device.read()["robot_mode"] == interruption)
        device.mode = 5
        wait(lambda: c.read()["attachable"])
        expected = original if interruption else device.q.copy()
        assert c.read()["fine_anchor"] == pytest.approx(expected)
        device.q = [0.6, -0.4, 0.13, 0.1]
        wait(lambda: m.near(c.read()["positions"], device.q))
        wait(lambda: c.read()["attachable"])
        assert c.read()["fine_anchor"] == pytest.approx(expected)
        assert not c.read()["command_ready"]
        # Alarm diagnostics may issue a read-only GetErrorID query.
        assert all(cmd == "GetErrorID()" for _, cmd in device.log[len(wire) :])


def test_release_outside_surveyed_cell_never_moves_the_anchor(device):
    spec = dict(
        model="M1 Pro",
        host="127.0.0.1",
        tool="flange",
        revision="fixture",
        cells_si=[dict(lower=[0, 0, 0.05, 0], upper=[0.4, 1, 0.15, 0.5])],
    )
    with closing(
        Backend(
            dict(
                backend="hardware",
                allow_motion=True,
                wide_motion=True,
                host=spec["host"],
                workspace=spec,
            )
        )
    ) as c:
        enable(c)
        c.stop()
        original = device.q.copy()
        device.mode = 6
        wait(lambda: c.read()["physical_teach"]["active"])
        device.q = [0.2, 0.5, 0.19, 0.15]
        device.mode = 5
        wait(lambda: c.read()["attachable"])
        assert c.read()["fine_anchor"] == pytest.approx(original)
        device.q = [0.2, 0.5, 0.14, 0.15]
        wait(lambda: m.near(c.read()["positions"], device.q))
        wait(lambda: c.read()["attachable"])
        assert c.read()["fine_anchor"] == pytest.approx(original)


def test_physical_takeover_does_not_reclaim_or_write(device):
    with closing(backend()) as c:
        enable(c)
        submit(c, [0.1, 0.6, 0.102, 0.2])
        device.mode = 6
        wait(lambda: c.read()["physical_teach"]["active"])
        with pytest.raises(RuntimeError, match="physical control"):
            c.stop()
        assert not any(cmd == "ResetRobot()" for _, cmd in device.log)


def test_unchanged_hold_cannot_consume_new_request_or_rearm_itself(device):
    with closing(backend()) as c:
        enable(c)
        hold = c.read()["positions"]
        with pytest.raises(ValueError, match="settling tolerance"):
            authorize(c, admission.MOVE, hold)
        goal = hold.copy()
        goal[2] += 0.001
        authorize(c, admission.MOVE, goal)
        for _ in range(50):
            c.command(hold)
        assert c.read()["firmware_motion"]["status"] == "prepared"
        assert not any(port == 30003 for port, _ in device.log)
        c.stop()
        c.stop()
        assert sum(cmd == "ResetRobot()" for _, cmd in device.log) == 1
        assert not any(cmd.startswith("JointMovJ") for _, cmd in device.log)


def test_each_firmware_endpoint_requires_a_new_measured_claim(device):
    with closing(backend()) as c:
        enable(c)
        original = device.q.copy()
        goal = [0.1, 0.6, 0.101, 0.2]
        submit(c, goal)
        device.q = goal
        device.mode = 5
        wait(lambda: c.read()["firmware_motion"]["status"] == "succeeded")
        with pytest.raises(RuntimeError, match="fresh position"):
            authorize(c, admission.MOVE, original)
        c.hold_reference()
        with pytest.raises(RuntimeError, match="fresh position"):
            authorize(c, admission.MOVE, original)
        c.command(goal)
        authorize(c, admission.MOVE, original)
        # Even a persistent high-rate stream of old values stays inert.
        for _ in range(60):
            c.command(goal)
        assert sum(cmd.startswith("JointMovJ") for _, cmd in device.log) == 1


def test_admission_deadline_limits_ticket_and_arming(device):
    with closing(backend()) as c:
        key, epoch = admission.load_key(), c.read()["firmware_epoch"]
        with pytest.raises(RuntimeError, match="insufficient"):
            admission._signed_parameters(
                key, epoch, admission.ENABLE, [0.0] * 4, valid_until=time.monotonic() + 0.5
            )
        with pytest.raises(RuntimeError, match="expired"):
            admission._signed_parameters(
                key, epoch, admission.MOVE, device.q, valid_until=time.monotonic() - 0.1
            )
        enable(c)
        q = [0.1, 0.6, 0.101, 0.2]
        expiry = time.monotonic() + 0.05
        _, params = admission._signed_parameters(
            key, c.read()["firmware_epoch"], admission.MOVE, q, valid_until=expiry
        )
        c.configure_parameters(params)
        time.sleep(0.06)
        with pytest.raises(RuntimeError, match="expired"):
            c.command(q)
        assert not any(port == 30003 for port, _ in device.log)


def test_permit_is_checked_again_after_connect(monkeypatch):
    peer, client = socket.socketpair()

    def delayed(*_, **__):
        time.sleep(0.04)
        return client

    monkeypatch.setattr(socket, "create_connection", delayed)
    with peer:
        with pytest.raises(TimeoutError, match="command not sent"):
            protocol.request(
                "127.0.0.1", 29999, "EnableRobot()", send_before=time.monotonic() + 0.02
            )
        assert peer.recv(1024) == b""


def test_stop_while_dashboard_busy_fences_enable_without_waiting_for_manager(device, monkeypatch):
    from concurrent.futures import ThreadPoolExecutor

    entered = threading.Event()
    released = threading.Event()
    original = protocol.read_dashboard

    def slow_dashboard(host):
        readings = original(host)
        entered.set()
        assert released.wait(2)
        return readings

    monkeypatch.setattr(protocol, "read_dashboard", slow_dashboard)
    with closing(backend()) as c, ThreadPoolExecutor(1) as pool:
        op = pool.submit(enable, c)
        assert entered.wait(1.0)
        assert admission.cancel_pending()
        released.set()
        with pytest.raises(RuntimeError, match="cancelled"):
            op.result(timeout=1.0)
        assert not any(cmd == "EnableRobot()" for _, cmd in device.log)
        assert not c.read()["enabled"]


def test_stop_during_firmware_connect_never_sends_target(device, monkeypatch):
    with closing(backend()) as c:
        enable(c)

        def cancel_on_motion(address, timeout):
            sock = device.connect(address, timeout)
            if address[1] == 30003 and any(cmd == "Sync()" for _, cmd in device.log):
                assert admission.cancel_pending()
            return sock

        monkeypatch.setattr(socket, "create_connection", cancel_on_motion)
        with pytest.raises(RuntimeError, match="cancelled"):
            submit(c, [0.1, 0.6, 0.101, 0.2])
        assert not any(cmd.startswith("JointMovJ") for _, cmd in device.log)
        assert c.read()["firmware_motion"]["status"] == "aborted"


@pytest.mark.parametrize("replacement", [1, 2])
def test_changed_controller_identity_never_receives_stop(device, replacement):
    with closing(backend()) as c:
        enable(c)
        device.robot_type = replacement
        wait(lambda: c.device.identity_changed)
        assert not c.read()["connected"]
        with pytest.raises(RuntimeError, match="identity"):
            c.stop()
        assert not any(cmd == "ResetRobot()" for _, cmd in device.log)
        assert c.read()["stop_unconfirmed"]


def test_temporary_physical_takeover_is_still_a_lost_generation(device):
    with closing(backend()) as c:
        enable(c)
        device.mode = 6
        wait(lambda: c.device.takeovers > 0)
        device.mode = 5
        wait(lambda: c.device.read()["robot_mode"] == 5)
        with pytest.raises(RuntimeError, match="ownership"):
            c.stop()
        assert not any(cmd == "ResetRobot()" for _, cmd in device.log)


def test_late_connection_loss_does_not_authorize_stop_from_stale_cache(device):
    with closing(backend()) as c:
        enable(c)
        device.drop = True
        wait(lambda: c.device.connection_lost)
        time.sleep(0.14)
        with pytest.raises(RuntimeError, match="stale feedback"):
            c.stop()
        assert not any(cmd == "ResetRobot()" for _, cmd in device.log)


def test_disable_failure_persists_until_a_confirmed_recovery(device):
    with closing(backend()) as c:
        enable(c)
        c.stop()
        assert not c.device.interrupted
        device.reject_disable = True
        authorize(c, admission.DISABLE)
        with pytest.raises(RuntimeError, match="DisableRobot"):
            c.enable(False)
        assert c.read()["stop_unconfirmed"] and c.device.interrupted
    with closing(backend()) as c:
        assert c.read()["recovery_required"]
        with pytest.raises(RuntimeError):
            enable(c)
        authorize(c, admission.RECOVER)
        c.stop()
        device.reject_disable = False
        authorize(c, admission.DISABLE)
        c.enable(False)
        assert not c.read()["enabled"] and not c.device.interrupted


def test_motion_that_started_and_stalled_is_not_an_idle_rejection(device):
    with closing(backend()) as c:
        enable(c)
        submit(c, [0.1, 0.6, 0.104, 0.2])
        wait(lambda: c.read()["firmware_motion"]["start_observed"])
        device.mode = 5
        wait(lambda: c.read()["robot_mode"] == 5)
        c._deadline = time.monotonic() - 0.01
        state = c.read()
        assert state["recovery_required"]
        assert state["firmware_motion"]["status"] == "aborted"
        assert "运动到位超时" in state["firmware_motion"]["error"]
        assert not state["firmware_motion"].get("no_start")
        assert sum(cmd.startswith("JointMovJ(") for _, cmd in device.log) == 1


def test_unstarted_endpoint_requires_a_confirmed_stop_even_if_application_stalls(device):
    with closing(backend()) as c:
        enable(c)
        device.ack_without_start = True
        submit(c, [0.1, 0.6, 0.104, 0.2])
        c._deadline = time.monotonic() - 0.01
        state = c.read()
        assert state["firmware_motion"]["no_start"]
        assert not state["firmware_motion"].get("stop_confirmed")
        c._deadline -= 1
        state = c.read()
        assert state["recovery_required"] and not state["command_ready"]
        assert "未观察到起动" in state["firmware_motion"]["error"]
        assert sum(cmd.startswith("JointMovJ(") for _, cmd in device.log) == 1


def test_delayed_ack_never_blocks_feedback_and_cannot_succeed_early(device):
    with closing(backend()) as c:
        enable(c)
        device.motion_delay = 0.32
        goal = [0.1, 0.6, 0.101, 0.2]
        submit(c, goal, wait_ack=False)
        wait(lambda: device.mode == 7)
        device.q = goal
        device.mode = 5
        deadline = time.monotonic() + 0.23
        stamps = set()
        while time.monotonic() < deadline:
            c.command(goal)
            state = c.read()
            stamps.add(state["timestamp_ms"])
            assert state["connected"] and state["command_ready"]
            assert not state["firmware_motion"]["acknowledged"]
            assert state["firmware_motion"]["status"] == "running"
            time.sleep(0.01)
        assert len(stamps) > 12
        wait(lambda: c.read()["firmware_motion"]["status"] == "succeeded")
        assert sum(cmd.startswith("JointMovJ") for _, cmd in device.log) == 1


def test_async_ack_timeout_latches_and_closing_never_replays_motion(device):
    with closing(backend()) as c:
        enable(c)
        device.motion_delay = 0.6
        goal = [0.1, 0.6, 0.101, 0.2]
        submit(c, goal, wait_ack=False)
        wait(lambda: device.mode == 7)
        device.q = goal
        device.mode = 5
        wait(lambda: c.read()["recovery_required"])
        motion = c.read()["firmware_motion"]
        assert motion["status"] == "aborted" and "acknowledgement" in motion["error"]
        c.stop()
    assert sum(cmd.startswith("JointMovJ") for _, cmd in device.log) == 1


def test_stop_interrupts_ack_worker_and_abandons_late_reply(device):
    with closing(backend()) as c:
        enable(c)
        device.motion_delay = 0.35
        submit(c, [0.1, 0.6, 0.101, 0.2], wait_ack=False)
        wait(lambda: device.mode == 7)
        start = time.monotonic()
        c.stop()
        assert time.monotonic() - start < 0.27
        c._worker.join(0.1)
        assert not c._worker.is_alive()
        time.sleep(0.35)
        assert c.read()["firmware_motion"]["status"] == "cancelled"
        assert sum(cmd.startswith("JointMovJ") for _, cmd in device.log) == 1
        assert sum(cmd == "ResetRobot()" for _, cmd in device.log) == 1


def test_short_socket_write_aborts_without_a_second_send(monkeypatch, device):
    calls = []
    original = socket.socket.send

    def short(self, data, *args, **kwargs):
        if data.startswith(b"JointMovJ"):
            calls.append(data)
            return original(self, data[:8])
        return original(self, data, *args, **kwargs)

    monkeypatch.setattr(socket.socket, "send", short)
    with closing(backend()) as c:
        enable(c)
        with pytest.raises(RuntimeError, match="short firmware write"):
            submit(c, [0.1, 0.6, 0.101, 0.2])
        assert c.read()["firmware_motion"]["status"] == "aborted"
        assert len(calls) == 1


def test_frozen_connection_age_and_short_freeze(device):
    with closing(backend()) as c:
        device.freeze = True
        time.sleep(0.035)
        sample = c.device.read()
        assert 0.018 < sample["feedback_age"] < 0.12
        device.freeze = False
        wait(lambda: c.device.read()["timestamp_ms"] > sample["timestamp_ms"])
        assert c.device.generation == 1
        device.freeze = True
        time.sleep(0.25)
        frozen = c.device.read()
        assert frozen["feedback_age"] > 0.2 and frozen["feedback_packet_age"] < 0.1
        assert frozen["feedback_frozen"] and frozen["feedback_issue"] is None
        time.sleep(0.3)
        with pytest.raises(RuntimeError, match="source_timestamp_frozen"):
            c.device.read()


def test_vertical_stroke_pairs_only_approved_height_and_back(device):
    from dobot_control.vertical import VerticalStroke

    stroke = VerticalStroke(6, tuple(device.q))
    with closing(
        Backend(
            dict(
                backend="hardware", host="127.0.0.1", allow_motion=True, vertical=stroke.snapshot()
            )
        )
    ) as c:
        enable(c)
        for wrong in ([0.12, 0.6, 0.18, 0.2], [0.1, 0.6, 0.11, 0.2], [0.1, 0.6, 0.19, 0.2]):
            with pytest.raises((ValueError, RuntimeError)):
                authorize(c, admission.MOVE, wrong)
        assert not any(port == 30003 for port, _ in device.log)
        for i, goal in enumerate((stroke.top, list(stroke.origin))):
            if i:
                c.hold_reference()
                c.command(c.read()["positions"])
            submit(c, goal)
            device.q = goal
            device.mode = 5
            wait(lambda: c.read()["firmware_motion"]["status"] == "succeeded")
        commands = [cmd for _, cmd in device.log if cmd.startswith("JointMovJ(")]
        assert (
            len(commands) == 2
            and "SpeedJ=20,AccJ=8" in commands[0]
            and "SpeedJ=5,AccJ=3" in commands[1]
        )
        c.hold_reference()
        c.command(c.read()["positions"])
        with pytest.raises(RuntimeError):
            authorize(c, admission.MOVE, stroke.top)


def test_vertical_stroke_rejects_payload_change_and_outside_axes():
    from dobot_control.vertical import VerticalStroke

    s = protocol.decode(packet([0.1, 0.6, 0.1, 0.2]))
    stroke = VerticalStroke(1, tuple(s["positions"]))
    stroke.check(s)
    stroke.check(dict(s, joint_speed_ratio=1, joint_acceleration_ratio=1), 0)
    with pytest.raises(RuntimeError):
        stroke.check(dict(s, joint_speed_ratio=1, joint_acceleration_ratio=50), 0)
    for change in (
        dict(payload_kg=0.1),
        dict(joint_speed_ratio=100),
        dict(speed_scaling=0),
        dict(positions=[0.11, 0.6, 0.1, 0.2]),
        dict(positions=[0.1, 0.6, 0.11, 0.2]),
        dict(target_positions=[0.1, 0.7, 0.1, 0.2]),
        dict(target_positions=[0.1, 0.6, 0.11, 0.2]),
        dict(velocities=[0.0, 0.0, 0.26, 0.0]),
    ):
        with pytest.raises(RuntimeError):
            stroke.check(dict(s, **change))


def test_fine_path_can_cross_previous_height_without_exceeding_step(device):
    device.q[2] = 0.134
    with closing(
        Backend(dict(backend="hardware", allow_motion=True, wide_motion=True, host="127.0.0.1"))
    ) as c:
        enable(c)
        start = c.read()["positions"]
        with pytest.raises(RuntimeError, match="envelope"):
            authorize(c, admission.MOVE, [start[0] + STEP[0] + 0.0001, start[1], 0.136, start[3]])
        assert not any(cmd.startswith("JointMovJ") for _, cmd in device.log)
        authorize(c, admission.MOVE, [start[0] + 0.03498, start[1], 0.136, start[3]])


def test_cancelled_generation_cannot_be_reused_for_fresh_challenge(device):
    generation = admission.cancel_generation()
    admission.cancel_pending()
    with pytest.raises(RuntimeError, match="cancelled"):
        admission._signed_parameters(
            admission.load_key(), 42, admission.MOVE, device.q, cancel_epoch=generation
        )


def test_jog_at_two_degree_boundary_then_lift_with_encoder_noise(device, monkeypatch):
    """J1 +1, J2 +1 twice, then J3: reproduce the on-site fourth-click failure."""
    from dobot_control import wide

    device.q = m.si([-44.182, 80.537, 96.09, 170.46])
    with closing(
        Backend(dict(backend="hardware", allow_motion=True, wide_motion=True, host="127.0.0.1"))
    ) as c:
        enable(c)
        origin = c.read()["wide_anchor"].copy()

        def jog(i, delta):
            before = c.read()["fine_anchor"].copy()
            goal = before.copy()
            goal[i] += delta * m.SCALE[i]
            submit(c, goal)
            device.q = goal.copy()
            device.mode = 5
            wait(lambda: c.read()["firmware_motion"]["status"] == "succeeded")
            assert c.read()["fine_anchor"] == goal and c.read()["wide_anchor"] == origin
            c.hold_reference()
            c.command(c.read()["positions"])

        for i in (0, 1, 1):
            jog(i, 1)
        hold = c.anchor.copy()
        assert wide.path_allowed(origin, hold, hold)
        assert wide.path_allowed(origin, hold, [hold[0], hold[1] + 0.00001, *hold[2:]], hold)
        original = c.device.prepare

        def noisy(*args):
            cmd = original(*args)
            device.q[1] = hold[1] + 0.000001
            wait(lambda: c.device.read()["positions"][1] > hold[1])
            return cmd

        monkeypatch.setattr(c.device, "prepare", noisy)
        jog(2, 1)
        jog(2, 5)
        jog(2, 5)
        assert c.read()["positions"][2] == pytest.approx(origin[2] + 0.011)
        assert sum(cmd.startswith("JointMovJ") for _, cmd in device.log) == 6
        assert not c.read()["recovery_required"]


def test_external_reposition_uses_current_range_without_moving_the_anchor():
    from dobot_control import wide

    anchor = m.si([-43, 82, 96, 170])
    measured = m.si([-40, 95, 87, -24])
    s = protocol.decode(packet(measured))
    ranges = wide.describe(anchor, s)
    assert ranges["anchor"] == anchor
    assert all(axis["available"] for axis in ranges["axes"])
    assert ranges["axes"][3]["upper"] == pytest.approx(measured[3] + wide.TRAVEL[3])
    wide.WideMove.validate(3, m.si([-40, 95, 88, -24]), anchor, s)

    # An explicit upper-layer cell still applies after a manual reposition.
    area = wide.Workspace(
        "station", (tuple(zip(m.si([-50, 60, 80, 100]), m.si([0, 100, 150, 220]))),)
    )
    for i, axis in enumerate(wide.describe(anchor, s, workspace=area)["axes"]):
        assert not axis["available"] and "工作区" in axis["reason"]
        assert axis["lower"] == axis["upper"] == s["positions"][i]
    with pytest.raises(ValueError, match="工作区"):
        wide.WideMove.validate(3, m.si([-40, 95, 88, -24]), anchor, s, workspace=area)


def test_trial_rejects_external_pose_before_enable_and_after_disable():
    from unittest.mock import Mock

    from dobot_control.trial import TrialBlocked, trial

    robot = Mock()
    robot.info.return_value = dict(
        model="Dobot M1 Pro", backend="hardware", instance_id="fixture", capabilities=["movej"]
    )
    s = robot.query_state.return_value = dict(
        backend="hardware",
        instance_id="fixture",
        connected=True,
        enabled=True,
        mode="idle",
        errors=[],
        feedback_age=0.02,
        wide_motion=True,
        positions=m.si([-40, 95, 87, -24]),
        wide_anchor=m.si([-43, 82, 96, 170]),
    )
    with pytest.raises(TrialBlocked) as blocked:
        trial(robot, "hardware", True)
    assert blocked.value.blockers == ["not_ready", "workcell_status_unknown"]
    s.update(enabled=False, mode="disabled", outside_workcell=True)
    with pytest.raises(TrialBlocked, match="outside_workcell"):
        trial(robot, "hardware", True)
    s.update(outside_workcell=False, stop_unconfirmed=True)
    with pytest.raises(TrialBlocked, match="fault_or_recovery_pending"):
        trial(robot, "hardware", True)
    assert {call[0] for call in robot.method_calls} == {"info", "query_state"}


def test_workspace_needs_same_cell_for_whole_path():
    from dobot_control.wide import Workspace, path_allowed

    spec = dict(
        model="M1 Pro",
        host="127.0.0.1",
        revision="fixture",
        tool="flange",
        cells_si=[
            dict(lower=[0, 0.4, 0.1, -1], upper=[0.4, 0.8, 0.2, 1]),
            dict(lower=[0.3, 0.7, 0.1, -1], upper=[0.8, 1, 0.2, 1]),
        ],
    )
    with pytest.raises(ValueError):
        Workspace.parse(spec, "127.0.0.2")
    space = Workspace.parse(spec, spec["host"])
    a = [0.2, 0.5, 0.16, 0]
    b = [0.6, 0.9, 0.16, 0]
    mid = [0.35, 0.75, 0.16, 0]
    assert not path_allowed(a, a, b, workspace=space)
    assert path_allowed(a, a, mid, workspace=space)
    assert path_allowed(a, mid, b, workspace=space)
    spec["cells_si"][0]["upper"][2] = 0.246
    with pytest.raises(ValueError):
        Workspace.parse(spec, spec["host"])


@pytest.mark.parametrize(
    "axis,sign,cap,acc",
    [
        (1, 1, 10, 4),
        (1, -1, 10, 4),
        (2, 1, 10, 4),
        (2, -1, 10, 4),
        (3, 1, 12, 5),
        (3, -1, 5, 3),
        (4, 1, 8, 4),
        (4, -1, 8, 4),
    ],
)
def test_each_wide_speed_respects_direction_and_final_wire_ratio(axis, sign, cap, acc):
    from dobot_control.wide import WideMove

    origin = m.si([0.0, 60.0, 150.0, 0.0])
    state = protocol.decode(packet(origin, 5))
    target = origin.copy()
    target[axis - 1] += sign * m.SCALE[axis - 1]
    for ratio in range(1, cap + 1):
        move = WideMove.validate(axis, target, origin, state, speed_j=ratio)
        assert move.command().endswith(f",SpeedJ={ratio},AccJ={acc},CP=0)")
        move.check(dict(state, joint_speed_ratio=ratio, joint_acceleration_ratio=acc))
    for bad in (0, False, 1.5, cap + 1):
        with pytest.raises(ValueError):
            WideMove.validate(axis, target, origin, state, speed_j=bad)


def test_backend_uses_declared_cell_without_a_second_body_model(device):
    from dobot_control.wide import WideMove

    device.q = m.si([65, 125, 150, 0])
    profile = dict(
        model="M1 Pro",
        host="127.0.0.1",
        revision="mock",
        tool="flange",
        cells_si=[dict(lower=m.si([55, 110, 130, -20]), upper=m.si([84, 129, 180, 20]))],
    )
    with closing(
        Backend(
            dict(
                backend="hardware",
                allow_motion=True,
                wide_motion=True,
                host="127.0.0.1",
                workspace=profile,
            )
        )
    ) as c:
        enable(c)
        target = m.si([82, 125, 150, 0])
        WideMove.validate(1, target, c.wide_anchor, c.read(), workspace=c.workspace)
        op = next(op for op, cmd in admission.WIDE.items() if cmd == (1, 10))
        with pytest.raises(ValueError):
            authorize(c, op, m.si([85, 125, 150, 0]))
        authorize(c, op, target)
        assert not any(port == 30003 for port, _ in device.log)
        assert c.read()["firmware_motion"]["positions"] == pytest.approx(target)


def test_speed_is_bound_to_one_shot_authorization(device):
    with closing(
        Backend(dict(backend="hardware", allow_motion=True, wide_motion=True, host="127.0.0.1"))
    ) as c:
        enable(c)
        target = [0.1, 0.6, 0.102, 0.2]
        operations = {speed: op for op, (axis, speed) in admission.WIDE.items() if axis == 3}
        _, params = admission._signed_parameters(
            admission.load_key(), c.read()["firmware_epoch"], operations[2], target
        )
        params[admission.TICKET][0] = float(operations[3])
        with pytest.raises(RuntimeError, match="authorization"):
            c.configure_parameters(params)
        assert not any(port == 30003 for port, _ in device.log)
        authorize(c, operations[2], target)
        assert c.read()["firmware_motion"]["speed_j"] == 2
