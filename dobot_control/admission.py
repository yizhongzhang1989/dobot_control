"""Single-use joint and mode requests between the M1 application and its ROS driver."""

import hashlib
import hmac
import json
import math
import os
import secrets
import struct
import time

from . import model as m, wide, point

KEY_ENV = "DOBOT_CONTROL_SESSION_KEY"
CANCEL_ENV = "DOBOT_CONTROL_CANCEL_PATH"
TARGET = "firmware.endpoint"
TICKET = "firmware.ticket"
MAC = "firmware.signature"
ENABLE, DISABLE, MOVE, RECOVER = 1, 2, 3, 4
ADOPT_STOP = 5
ATTACH = 6  # Bind an already powered, stationary device. Never powers it on.
ALARM_DISABLE = 7  # One power-off only; never accepted as an enable or a move.
CLEAR_ERROR = 8  # Operator-confirmed alarm recovery, followed by a verified stop.
RECOVERY_OPS = (RECOVER, ALARM_DISABLE, CLEAR_ERROR)
# The signed operation binds both the joint and its exact requested ratio.
# The driver checks the direction-specific cap again against fresh feedback.
WIDE = {
    axis * 100 + speed: (axis, speed)
    for axis, (up, down) in enumerate(zip(wide.POSITIVE, wide.NEGATIVE), 1)
    for speed in range(1, max(up[0], down[0]) + 1)
}
# Distinct operation range; a single-axis ticket cannot be upgraded to coordinated motion.
WIDE.update({500 + speed: (0, speed) for speed in range(1, point.MAX_SPEED + 1)})
LINEAR = {600 + speed: (0, speed) for speed in range(1, point.MAX_LINEAR_SPEED + 1)}
SINGLE_LINEAR = frozenset(LINEAR)
WIDE.update(LINEAR)
_MOVE_CODES = {(axis, speed, op in LINEAR): op for op, (axis, speed) in WIDE.items()}
PATH_START = {800 + speed: (0, speed) for speed in range(1, 6)}
PATH_NEXT = {base + speed: (speed, base == 820) for base in (810, 820) for speed in range(1, 6)}
# Keep legacy 1..5 tickets; extended IDs cannot overlap single-point AccJ/AccL.
# Older drivers reject these tags. Never reinterpret them as a different motion.
PATH_START.update({201000 + speed: (0, speed) for speed in range(6, 101)})
PATH_NEXT.update(
    {base + speed: (speed, base == 203000) for base in (202000, 203000) for speed in range(6, 101)}
)
_PATH_START_CODES = {speed: op for op, (_, speed) in PATH_START.items()}
_PATH_NEXT_CODES = {pair: op for op, pair in PATH_NEXT.items()}
LINEAR.update(PATH_START)
WIDE.update(PATH_START)
MOVES = frozenset((MOVE, *WIDE))
# Single-point base operation IDs are below 1000. Bind optional AccJ to the same
# signed ticket without adding a writable, persistent hardware parameter.
ACC_STRIDE = 1000
# Older managers reject this distinct tag instead of interpreting AccL as AccJ.
LINEAR_ACC_TAG = 100
# Explicit path rates use a separate namespace; legacy drivers reject it.
PATH_ACC_BASE = 1_000_000

# A jog ticket binds one native direction; updates only renew that same jog.
JOG = {
    720 + i: axis + sign
    for i, (axis, sign) in enumerate(
        (axis, sign) for axis in ("J1", "J2", "J3", "J4", "X", "Y", "Z", "R") for sign in "+-"
    )
}
UPDATE, RELEASE = 710, 711
TICKET_LIFE = 1.5


def path_rates(operation, acc_l):
    if type(acc_l) is not int or not 1 <= acc_l <= point.MAX_ACC_L:
        raise ValueError("Path AccL must be 1..100%")
    if operation in PATH_START:
        kind, speed = 0, PATH_START[operation][1]
    else:
        speed, last = PATH_NEXT[operation]
        kind = 2 if last else 1
    return PATH_ACC_BASE + kind * 10000 + (acc_l - 1) * 100 + speed - 1


def parameter_schema():
    # The reusable plugin accepts typed per-joint double arrays. An atomic
    # request is only an admission ticket: the parameter callback cannot move.
    return {
        name: dict(value=[0.0] * 4, unit=unit, minimum=lo, maximum=hi)
        for name, unit, lo, hi in [
            (TARGET, "SI", -7.0, 7.0),
            (TICKET, "internal", 0.0, float(2**49)),
            (MAC, "internal", 0.0, float(2**32)),
        ]
    }


def load_key():
    try:
        key = bytes.fromhex(os.environ.get(KEY_ENV, ""))
    except ValueError:
        key = b""
    if len(key) != 32:
        raise RuntimeError("writable hardware requires a paired ros2_control launch")
    return key


def cancel_generation():
    path = os.environ.get(CANCEL_ENV)
    if not path:
        raise RuntimeError("missing controller launch cancellation channel")
    return os.stat(path, follow_symlinks=False).st_size


def fault_context(state):
    alarm = state.get("controller_alarm") or {}
    return dict(
        feedback_generation=state.get("feedback_generation"),
        takeover_generation=state.get("takeover_generation"),
        robot_mode=state.get("robot_mode"),
        enabled=state.get("enabled"),
        alarm_since=alarm.get("since_ms"),
        groups=alarm.get("groups"),
    )


def alarm_key(key, context):
    """Scope a clear ticket to the exact alarm reviewed by the operator."""
    encoded = json.dumps(context, sort_keys=True, separators=(",", ":"), allow_nan=False)
    return hmac.digest(key, b"m1-clear-alarm:" + encoded.encode("utf-8"), "sha256")


def cancel_pending(transport=None):
    """Fence in-flight hardware admission before waiting for service or app locks.

    The file is private to this launch; only the generation (size) is observed.
    An absent channel already prevents new sends. Never block an urgent hold
    merely because the original launcher has exited.
    """
    path = os.environ.get(CANCEL_ENV)
    if not path:
        return False
    try:
        fd = os.open(path, os.O_WRONLY | os.O_APPEND | os.O_CLOEXEC | os.O_NOFOLLOW)
        try:
            return os.write(fd, b"\x00") == 1
        finally:
            os.close(fd)
    except OSError:
        # Removing a broken channel prevents a pending command from validating.
        try:
            os.unlink(path)
        except OSError:
            pass
        return False


def _signature(key, ticket, target, generation):
    packed = struct.pack("!8dQ", *ticket, *target, generation)
    return hmac.new(key, packed, hashlib.sha256).digest()[:16]


def _signed_parameters(key, epoch, operation, target, valid_until=None, *, cancel_epoch=None):
    generation = cancel_generation()
    if cancel_epoch is not None and generation != cancel_epoch:
        raise RuntimeError("hardware admission cancelled before signing")
    identifier = secrets.randbits(48) + 1
    now = time.monotonic()
    expires = now + TICKET_LIFE
    if valid_until is not None:
        if (
            type(valid_until) not in (int, float)
            or not math.isfinite(valid_until)
            or valid_until <= now
        ):
            raise RuntimeError("hardware admission deadline expired")
        if operation == ENABLE and valid_until - now < 2.1:
            raise RuntimeError("insufficient enable window")
        expires = min(valid_until, expires)
    ticket = [float(operation), float(identifier), float(epoch), expires]
    target = list(map(float, target))
    mac = list(map(float, struct.unpack("!4I", _signature(key, ticket, target, generation))))
    return identifier, {TARGET: target, TICKET: ticket, MAC: mac}


def verify(changes, key, expected_epoch):
    """Verify a single-use ticket before any hardware state is modified."""
    if set(changes) != {TARGET, TICKET, MAC}:
        raise ValueError("incomplete firmware ticket")
    target = m.vector(changes[TARGET])
    ticket = m.vector(changes[TICKET])
    mac = m.vector(changes[MAC])
    encoded, identifier, epoch, expires = ticket
    acc_j, op = divmod(encoded, ACC_STRIDE)
    if encoded in PATH_START or encoded in PATH_NEXT:
        acc_j, op = 0, encoded
    acc_l = None
    if PATH_ACC_BASE <= encoded < PATH_ACC_BASE + 30000:
        kind, pair = divmod(int(encoded) - PATH_ACC_BASE, 10000)
        acceleration, speed = divmod(pair, 100)
        acc_j, acc_l = 0, acceleration + 1
        op = _PATH_START_CODES[speed + 1] if kind == 0 else _PATH_NEXT_CODES[speed + 1, kind == 2]
    if op in SINGLE_LINEAR and acc_j > LINEAR_ACC_TAG:
        acc_l = int(acc_j - LINEAR_ACC_TAG)
        acc_j = 0
    generation = cancel_generation()
    if (
        encoded != int(encoded)
        or not 0 <= acc_j <= wide.MAX_ACC_J
        or (acc_l is not None and not 1 <= acc_l <= point.MAX_ACC_L)
        or (acc_j and (op not in MOVES or op in LINEAR))
        or (
            op not in (ENABLE, DISABLE, *RECOVERY_OPS, ADOPT_STOP, ATTACH, UPDATE, RELEASE)
            and op not in MOVES
            and op not in PATH_NEXT
            and op not in JOG
        )
        or identifier != int(identifier)
        or not 0 < identifier <= 2**48
        or epoch != expected_epoch
        or not 0 < expires - time.monotonic() <= TICKET_LIFE
        or any(v != int(v) or not 0 <= v < 2**32 for v in mac)
        or not hmac.compare_digest(
            struct.pack("!4I", *map(int, mac)), _signature(key, ticket, target, generation)
        )
    ):
        raise RuntimeError("invalid or expired hardware authorization")
    return int(op), int(identifier), expires, target, generation, int(acc_j) or None, acc_l


def _authorize(
    transport,
    operation,
    target,
    valid_until=None,
    *,
    cancel_epoch=None,
    source=None,
    acc_j=None,
    acc_l=None,
):
    """Request-local, monotonic, non-replayable proof; never renew or retry here."""

    if cancel_epoch is None:
        cancel_epoch = cancel_generation()
    key = load_key()
    # The 20 Hz hardware publisher may lag a completed stop, controller
    # switch or previous one-shot permit. Wait for a new challenge *before*
    # signing; a submitted request is never replayed on error.
    started = time.monotonic()
    state = transport.read()
    while (
        state.get("driver_monotonic", 0) < started
        or (state.get("feedback_frozen") and operation != RECOVER)
        or ((operation in MOVES or operation in JOG) and state.get("firmware_input") != "idle")
        or (
            operation in RECOVERY_OPS
            and any(state.get("ros2_control", {}).get(k) for k in ("stopping", "armed", "claimed"))
        )
    ):
        if time.monotonic() - started > 0.6:
            raise RuntimeError("fresh hardware challenge unavailable")
        time.sleep(0.005)
        state = transport.read()
    if (
        state.get("backend") != "hardware"
        or not state.get("connected")
        or state.get("read_only", True)
    ):
        raise RuntimeError("fresh writable hardware state required")
    if operation == ATTACH and (
        not state.get("attachable")
        or source != (state["feedback_generation"], state["takeover_generation"])
        or not m.near(m.start_positions(state), target)
    ):
        raise RuntimeError("Drive state changed before attaching")
    if operation == ALARM_DISABLE and (
        state.get("robot_mode") != 9
        or not state.get("enabled")
        or source != (state.get("feedback_generation"), state.get("takeover_generation"))
    ):
        raise RuntimeError("报警或设备状态已改变，请核对当前状态")
    if operation == CLEAR_ERROR:
        if state.get("robot_mode") != 9 or source != fault_context(state):
            raise RuntimeError("报警或设备状态已改变，请重新确认")
        key = alarm_key(key, source)
    epoch = state["firmware_epoch"]
    if acc_l is not None:
        if (
            (operation not in SINGLE_LINEAR and operation not in PATH_START)
            or acc_j is not None
            or type(acc_l) is not int
            or not 1 <= acc_l <= point.MAX_ACC_L
        ):
            raise ValueError("Invalid MovL AccL")
        operation = (
            path_rates(operation, acc_l)
            if operation in PATH_START
            else operation + ACC_STRIDE * (LINEAR_ACC_TAG + acc_l)
        )
    if acc_j is not None:
        operation += ACC_STRIDE * wide.acceleration(acc_j, None)
    identifier, changes = _signed_parameters(
        key, epoch, operation, target, valid_until, cancel_epoch=cancel_epoch
    )
    _send(transport, changes)
    return identifier


def _send(transport, changes):
    from rcl_interfaces.srv import SetParametersAtomically
    from rclpy.parameter import Parameter

    if not hasattr(transport, "_m1_admission_client"):
        transport._m1_admission_client = transport.node.create_client(
            SetParametersAtomically,
            "hardware/set_parameters_atomically",
            callback_group=transport.group,
        )
    request = SetParametersAtomically.Request(
        parameters=[
            Parameter(k, Parameter.Type.DOUBLE_ARRAY, v).to_parameter_msg()
            for k, v in changes.items()
        ]
    )
    result = transport.call(transport._m1_admission_client, request).result
    if not result.successful:
        raise RuntimeError("hardware admission rejected: " + result.reason)


def begin_jog(transport, axis, hold, cancel_epoch):
    op = next((k for k, name in JOG.items() if name == axis), None)
    if op is None:
        raise ValueError("Unknown jog direction")
    return _authorize(transport, op, hold, cancel_epoch=cancel_epoch)


def update_jog(transport, stream, goal, release=False, *, valid_until=None):
    deadline = time.monotonic() + 0.2
    if valid_until is not None and not release:
        deadline = min(valid_until, deadline)
    _, changes = _signed_parameters(
        load_key(),
        stream["ticket"],
        RELEASE if release else UPDATE,
        goal,
        deadline,
        cancel_epoch=stream["cancel_epoch"],
    )
    _send(transport, changes)


def authorize_enable(transport, enabled, *, valid_until=None):
    if type(enabled) is not bool:
        raise ValueError("enabled must be boolean")
    return _authorize(transport, ENABLE if enabled else DISABLE, [0.0] * 4, valid_until)


def authorize_attach(transport, snapshot, cancel_epoch):
    return _authorize(
        transport,
        ATTACH,
        m.measured(m.start_positions(snapshot)),
        cancel_epoch=cancel_epoch,
        source=(snapshot["feedback_generation"], snapshot["takeover_generation"]),
    )


def authorize_recovery(transport):
    """Explicit acknowledgement before clearing an interrupted session."""
    return _authorize(transport, RECOVER, [0.0] * 4)


def authorize_clear_error(transport, state, cancel_epoch):
    return _authorize(
        transport, CLEAR_ERROR, [0.0] * 4, source=fault_context(state), cancel_epoch=cancel_epoch
    )


def authorize_alarm_disable(transport, state):
    return _authorize(
        transport,
        ALARM_DISABLE,
        [0.0] * 4,
        source=(state["feedback_generation"], state["takeover_generation"]),
    )


def adopt_stop(transport, positions, *, valid_until, cancel_epoch):
    return _authorize(
        transport, ADOPT_STOP, m.checked(positions), valid_until, cancel_epoch=cancel_epoch
    )


def authorize_target(
    transport,
    positions,
    *,
    valid_until=None,
    wide_axis=None,
    speed_j=None,
    acc_j=None,
    cancel_epoch=None,
    straight=False,
    start_path=False,
    acc_l=None,
):
    operation = MOVE
    if straight and wide_axis != 0:
        raise ValueError("Linear motion requires a reviewed TCP target")
    if wide_axis is not None or speed_j is not None:
        if type(wide_axis) is not int or type(speed_j) is not int:
            raise ValueError("Single-axis motion requires an axis and speed")
        operation = _MOVE_CODES.get((wide_axis, speed_j, straight))
        if operation is None:
            raise ValueError("Unknown M1 Pro axis or speed")
    if acc_l is not None and not straight:
        raise ValueError("AccL requires a linear endpoint")
    if straight and acc_j is not None:
        raise ValueError("AccJ requires a joint endpoint")
    if start_path:
        if not straight or type(speed_j) is not int or speed_j not in _PATH_START_CODES:
            raise ValueError("Path requires a linear first leg with SpeedL 1..100%")
        operation = _PATH_START_CODES[speed_j]
    return _authorize(
        transport,
        operation,
        m.checked(positions),
        valid_until,
        cancel_epoch=cancel_epoch,
        acc_j=acc_j,
        acc_l=acc_l,
    )


def authorize_next_line(transport, epoch, target, speed, last, cancel_epoch, *, acc_l=None):
    if type(speed) is not int or not 1 <= speed <= 100 or type(last) is not bool:
        raise ValueError("Invalid line continuation")
    _, changes = _signed_parameters(
        load_key(),
        epoch,
        path_rates(_PATH_NEXT_CODES[speed, last], acc_l)
        if acc_l is not None
        else _PATH_NEXT_CODES[speed, last],
        m.checked(target),
        cancel_epoch=cancel_epoch,
    )
    _send(transport, changes)
