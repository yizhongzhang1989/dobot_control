"""Native jog on local socket pairs. Never open a real controller connection."""

from contextlib import closing
import socket
import time
import pytest
from dobot_control import admission, jog, model as m, point
from dobot_control.ros2_hardware import Backend
from loopback import Device, wait
from test_hardware import enable, authorize


@pytest.fixture
def rig(paired_env, monkeypatch):
    device = Device()
    device.q = m.si([-25, 80, 160, 20])
    monkeypatch.setattr(socket, "create_connection", device.connect)
    with closing(
        Backend(
            dict(
                backend="hardware",
                host="127.0.0.1",
                allow_motion=True,
                wide_motion=True,
                point_motion=True,
                native_jog=True,
            )
        )
    ) as c:
        enable(c)
        yield c, device


def begin(c, device, axis):
    hold = device.q.copy()
    op = next(k for k, v in admission.JOG.items() if v == axis)
    authorize(c, op, hold)
    goal = jog.review(axis, hold, c.workspace)[0]

    def pulse():
        s = c.read()
        assert not s["errors"], s["errors"]
        _, changes = admission._signed_parameters(
            admission.load_key(),
            s["firmware_epoch"],
            admission.UPDATE,
            goal,
            time.monotonic() + 0.14,
        )
        c.configure_parameters(changes)
        c.command(goal)
        return device.mode == 11

    return pulse


@pytest.mark.parametrize("axis", admission.JOG.values())
def test_jog_one_start_one_stop_and_rearm(rig, axis):
    c, device = rig
    pulse = begin(c, device, axis)
    wait(pulse)
    for _ in range(4):
        assert pulse()
        time.sleep(0.015)
    authorize(c, admission.RELEASE)
    wait(lambda: device.mode == 5)
    wait(lambda: c.read()["firmware_motion"]["status"] == "succeeded")
    cmds = [cmd for _, cmd in device.log if cmd.startswith("MoveJog(")]
    extra = "" if axis.startswith("J") else ",CoordType=0,User=0,Tool=0"
    assert cmds == [f"MoveJog({axis}{extra})", "MoveJog()"]
    assert [v for _, v in device.log if v.startswith(("SpeedFactor(", "MoveJog("))] == [
        "SpeedFactor(1)",
        *cmds,
        "SpeedFactor(100)",
    ]
    assert device.speed_scaling == 100 and c.read()["firmware_motion"]["factor_restored"]
    assert not c.device.local_jog and not c.device.takeovers
    assert c.read()["command_ready"]


def test_no_heartbeat_stops_without_manager_ticks(rig):
    c, device = rig
    wait(begin(c, device, "J3+"))
    wait(lambda: device.mode == 5, timeout=0.35)
    assert device.log[-1][1] == "MoveJog()"
    wait(lambda: c.read()["firmware_motion"]["status"] == "succeeded")


def test_jog_requires_low_speed_feedback_not_just_a_successful_echo(rig):
    c, device = rig
    device.dashboard_override["SpeedFactor(1)"] = ""
    pulse = begin(c, device, "J1-")
    pulse()
    wait(lambda: c.read()["errors"])
    assert not any(v.startswith("MoveJog(") for _, v in device.log)
    assert not c.read()["firmware_motion"]["factor_restored"]


def test_release_during_speed_change_cannot_move_and_restores_factor(rig):
    c, device = rig
    device.speed_delay = 0.06
    pulse = begin(c, device, "J1-")
    pulse()
    wait(lambda: (29999, "SpeedFactor(1)") in device.log)
    authorize(c, admission.RELEASE)
    wait(lambda: c.read()["firmware_motion"]["status"] == "succeeded")
    assert device.speed_scaling == 100
    assert not any(v.startswith("MoveJog(") for _, v in device.log)


def test_hold_timeout_is_not_renewed_by_heartbeats(rig):
    c, device = rig
    pulse = begin(c, device, "J3+")
    wait(pulse)
    t0 = time.monotonic()
    while time.monotonic() - t0 < 1.94:
        assert pulse()
        time.sleep(0.03)
    wait(lambda: device.mode == 5, timeout=0.12)
    wait(lambda: c.read()["firmware_motion"]["status"] == "succeeded")
    task = c.read()["firmware_motion"]
    assert 1990 <= task["jog_duration_ms"] < 2100
    assert task["release_to_stop_ms"] < task["release_to_hold_ms"]
    assert sum(v.startswith("MoveJog(") for _, v in device.log) == 2


def test_default_driver_refuses_even_signed_native_jog(paired_env, monkeypatch):
    device = Device()
    monkeypatch.setattr(socket, "create_connection", device.connect)
    with closing(
        Backend(
            dict(
                backend="hardware",
                host="127.0.0.1",
                allow_motion=True,
                wide_motion=True,
                point_motion=True,
            )
        )
    ) as c:
        enable(c)
        with pytest.raises(RuntimeError):
            begin(c, device, "J3+")
        assert not any(v.startswith("MoveJog(") for _, v in device.log)


def test_release_while_preparing_cannot_move(rig):
    c, device = rig
    device.sync_delay = 0.08
    pulse = begin(c, device, "J1+")
    pulse()
    authorize(c, admission.RELEASE)
    wait(lambda: c.read()["firmware_motion"]["status"] == "succeeded")
    assert not any(cmd.startswith("MoveJog(") for _, cmd in device.log)


@pytest.mark.parametrize("missing", ["jog_reply", "jog_stop_reply"])
def test_missing_echo_stops_once_and_cannot_report_success(rig, missing):
    c, device = rig
    setattr(device, missing, False)
    wait(begin(c, device, "J4-"))
    authorize(c, admission.RELEASE)
    wait(lambda: device.mode == 5, timeout=0.25)
    wait(lambda: c.read()["errors"])
    assert c.read()["firmware_motion"]["status"] == "aborted"
    # The socket peer updates its mode before the next feedback packet.
    # Do not close the driver while it still observes the last jog frame.
    wait(lambda: c.device.read()["robot_mode"] == 5)
    assert [x for _, x in device.log if x.startswith("MoveJog(")] == ["MoveJog(J4-)", "MoveJog()"]


def test_jog_preflight_rejects_unknown_and_unsafe_directions():
    area = point.workspace_for(None, None, True)
    for axis in ("J1+", "X-"):
        jog.review(axis, m.si([-25, 80, 110, 10]), area)
    jog.review("J3+", m.si([-25, 80, 195, 10]), area)
    for axis in ("J5+", "J1+,J2+", "J3+)"):
        with pytest.raises(ValueError):
            jog.review(axis, m.si([-25, 80, 110, 10]), area)
    with pytest.raises(ValueError):
        jog.review("J3+", m.si([-25, 80, 240, 10]), area)


def test_stop_precedes_delayed_start_ack_and_reads_both_echoes(rig):
    c, device = rig
    device.defer_jog_reply = True
    wait(begin(c, device, "J3-"))
    assert not c.read()["firmware_motion"]["acknowledged"]
    authorize(c, admission.RELEASE)
    wait(lambda: device.mode == 5, timeout=0.2)
    wait(lambda: c.read()["firmware_motion"]["status"] == "succeeded")
    task = c.read()["firmware_motion"]
    assert task["acknowledged"] and task["stop_acknowledged"] and task["stop_confirmed"]


def test_jog_travel_bound_and_confirmed_position(rig):
    c, device = rig
    pulse = begin(c, device, "J3+")
    wait(pulse)
    device.q[2] += 0.0052
    wait(lambda: device.mode == 5, timeout=0.12)
    wait(lambda: c.read()["firmware_motion"]["status"] == "succeeded")
    assert c.read()["fine_anchor"] == pytest.approx(device.q)
    assert [v for _, v in device.log if v.startswith("MoveJog")] == ["MoveJog(J3+)", "MoveJog()"]


def test_explicit_stop_fences_native_jog(rig):
    c, device = rig
    wait(begin(c, device, "J2-"))
    c.stop()
    assert not c.read()["command_ready"] and not c.read()["stop_unconfirmed"]
    wire = [v for _, v in device.log]
    assert wire.index("MoveJog()") < wire.index("ResetRobot()")


def test_motion_socket_loss_does_not_claim_a_stop_or_reconnect(rig):
    c, device = rig
    wait(begin(c, device, "J4+"))
    wait(lambda: c.read()["firmware_motion"]["jog_seen"])
    # Lose only the command link: the independent feedback still says JOG.
    c.native_jog.ready.shutdown(socket.SHUT_RDWR)
    wait(lambda: c.read()["stop_unconfirmed"])
    s = c.read()
    assert not s["command_ready"] and s["recovery_required"]
    assert s["firmware_motion"]["status"] == "aborted"
    assert not s["firmware_motion"]["stop_confirmed"]
    assert device.mode == 11
    assert device.speed_scaling == 1
    assert (29999, "SpeedFactor(100)") not in device.log
    with pytest.raises(RuntimeError, match="stop unconfirmed"):
        c.stop()
    assert [v for p, v in device.log if p == 30003] == ["Sync()", "MoveJog(J4+)"]


def test_short_feedback_duplicate_brakes_and_requires_fresh_stop_evidence(rig):
    c, device = rig
    wait(begin(c, device, "J1+"))
    wait(lambda: c.read()["firmware_motion"]["jog_seen"])
    device.freeze = True
    wait(lambda: device.mode == 5, timeout=0.12)
    assert c.read()["firmware_motion"]["status"] == "tracking"
    device.freeze = False
    wait(lambda: c.read()["firmware_motion"]["status"] == "succeeded")
    assert not c.read()["errors"]


def test_wrong_axis_motion_stops_and_latches_fault(rig):
    c, device = rig
    wait(begin(c, device, "J1+"))
    device.q[2] += 0.002
    wait(lambda: device.mode == 5)
    wait(lambda: c.read()["errors"])
    task = c.read()["firmware_motion"]
    assert task["status"] == "aborted" and "偏离" in task["error"]
    assert task["stop_acknowledged"] and task["stop_confirmed"]
    assert sum(cmd == "MoveJog()" for _, cmd in device.log) == 1


def test_second_axis_rejected_and_does_not_replace_active_jog(rig):
    c, device = rig
    wait(begin(c, device, "J3+"))
    with pytest.raises(RuntimeError, match="busy"):
        begin(c, device, "J4+")
    authorize(c, admission.RELEASE)
    wait(lambda: c.read()["firmware_motion"]["status"] == "succeeded")
    assert [cmd for _, cmd in device.log if cmd.startswith("MoveJog(")] == [
        "MoveJog(J3+)",
        "MoveJog()",
    ]
