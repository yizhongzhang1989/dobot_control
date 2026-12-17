"""Four-axis TCP/IP, 2024-04-19. No vendor demo, queued command replay or auto-clear."""

import json
import math
import re
import socket
import struct
import threading
import time

from .model import native, pose, si, vector, fk, xyzr, wrap, near

SIZE = 1440
MODES = (
    "unknown",
    "initializing",
    "brake_open",
    "power_off",
    "disabled",
    "idle",
    "drag",
    "running",
    "recording",
    "error",
    "paused",
    "jog",
)
FRAME_TIMEOUT = 0.20


class RobotIdentityError(ValueError):
    """The peer is no longer the M1 Pro instance observed at startup."""


def read_frame(sock):
    deadline = time.monotonic() + FRAME_TIMEOUT
    data = bytearray()
    while len(data) < SIZE:
        left = deadline - time.monotonic()
        if left <= 0:
            raise TimeoutError("incomplete feedback")
        sock.settimeout(left)
        chunk = sock.recv(SIZE - len(data))
        if not chunk:
            raise ConnectionError("feedback closed")
        data.extend(chunk)
    return data


def decode(data):
    def quad(offset):
        return vector(struct.unpack_from("<4d", data, offset))

    if (
        len(data) != SIZE
        or struct.unpack_from("<H", data)[0] != SIZE
        or struct.unpack_from("<Q", data, 48)[0] != 0x0123456789ABCDEF
    ):
        raise ValueError("bad 1440-byte feedback header")
    mode, stamp = struct.unpack_from("<QQ", data, 24)
    if data[1031] not in (2, 4):
        raise RobotIdentityError(f"not M1 Pro: robot type {data[1031]}")
    if (
        not 1 <= mode < len(MODES)
        or not stamp
        or any(data[k] > 1 for k in (1014, 1015, 1026, 1027, 1028, 1029, 1030))
    ):
        raise ValueError("invalid M1 Pro mode, flags or timestamp")
    x, y, z, r = quad(624)
    mass, cx, cy, cz = quad(1168)
    scale = vector([struct.unpack_from("<d", data, 64)[0]], 1)[0]
    frames_ok = not (data[1012] or data[1013] or any(quad(1200)) or any(quad(1248)))
    errors = []
    if mode == 9 or data[1029]:
        errors.append("controller alarm")
    if not frames_ok:
        errors.append("only zero User/Tool frames supported")
    return dict(
        robot_type=data[1031],
        timestamp_ms=stamp,
        robot_mode=mode,
        mode=MODES[mode],
        enabled=bool(data[1026]),
        positions=si(quad(432)),
        velocities=si(quad(480)),
        efforts=quad(1120),
        target_positions=si(quad(192)),
        tcp_pose=pose(x / 1000, y / 1000, z / 1000, math.radians(r)) if frames_ok else None,
        native_xyzr=[x, y, z, r],
        speed_scaling=scale,
        joint_speed_ratio=data[1016],
        joint_acceleration_ratio=data[1017],
        payload_kg=mass,
        payload_center_mm=[cx, cy, cz],
        user=data[1012],
        tool=data[1013],
        # RunQueuedCmd is the queue executor's run flag, not its depth.
        queue_running=bool(data[1014]),
        paused=bool(data[1015]),
        drag=bool(data[1027]),
        running=bool(data[1028]),
        jog=bool(data[1030]),
        brake=data[1025],
        digital_inputs=struct.unpack_from("<Q", data, 8)[0],
        digital_outputs=struct.unpack_from("<Q", data, 16)[0],
        errors=errors,
    )


def idle(s):
    return (
        s["robot_mode"] in (4, 5)
        and s["enabled"] == (s["robot_mode"] == 5)
        and not any(s[k] for k in ("errors", "paused", "running", "drag", "jog"))
        and (not s["enabled"] or near(s["positions"], s["target_positions"]))
    )


def compatible(s):
    if not s["tcp_pose"]:
        return False
    a, b = xyzr(fk(s["positions"])), xyzr(s["tcp_pose"])
    return near(a[:3], b[:3], [0.002, 0.002, 0.001]) and abs(wrap(a[3] - b[3])) < 0.01


def request(host, port, command, *, send_before=None, guard=None):
    # One outstanding command per connection. Never retry an ambiguous send.
    # A mode transition may take longer than a query. This deadline is only
    # for its acknowledgment; the independent feedback age limit stays fixed.
    timeout = 2.0 if command in {"ResetRobot()", "DisableRobot()", "EnableRobot()"} else 0.4
    deadline = time.monotonic() + timeout
    with socket.create_connection((host, port), timeout=min(0.2, timeout)) as sock:
        if guard is not None:
            guard()
        if send_before is not None:
            remaining = send_before - time.monotonic()
            if not math.isfinite(remaining) or remaining <= 0:
                raise TimeoutError("hardware permit expired while connecting; command not sent")
            sock.settimeout(min(0.2, remaining))
        sock.sendall(command.encode("ascii"))
        return receive_reply(sock, command, deadline)


def receive_reply(sock, command, deadline):
    """One bounded, exactly echoed reply. This function never sends anything."""
    reply = bytearray()
    while b";" not in reply:
        left = deadline - time.monotonic()
        if left <= 0 or len(reply) > 4096:
            raise TimeoutError("missing command terminator")
        sock.settimeout(left)
        chunk = sock.recv(1024)
        if not chunk:
            raise ConnectionError("command connection closed")
        reply.extend(chunk)
    # GetErrorID may contain pretty-printed JSON. Never consume a second reply.
    match = re.fullmatch(r"(-?\d+),\{([^;]*)\},([^;\r\n]+);", reply.decode("ascii").strip())
    if not match or match[3].casefold() != command.casefold():
        raise ValueError("unmatched command reply")
    if int(match[1]):
        raise RuntimeError(f"{command.split('(')[0]} rejected: ErrorID={match[1]}")
    return match[2]


class MotionExchange:
    """One preconnected, single-use firmware endpoint and its asynchronous ACK.

    The preflight worker creates the socket, waits for dispatch and owns recv
    and close. Only the manager's write thread can send bytes. No queue,
    blocking connect/recv, retry or partial-send continuation on that path.
    """

    def __init__(self, host, command):
        self.command = command
        self.payload = command.encode("ascii")
        self.cancelled = False
        self.dispatched = threading.Event()
        self.deadline = None
        self.reply = None
        self.socket = socket.create_connection((host, 30003), timeout=0.2)
        self.socket.setblocking(False)

    def send_once(self, *, send_before, guard):
        if self.cancelled or self.deadline is not None:
            raise RuntimeError("firmware transaction no longer available")
        guard()
        now = time.monotonic()
        if now >= send_before:
            raise TimeoutError("hardware permit expired before dispatch")
        self.deadline = now + 0.4
        if self.socket.send(self.payload) != len(self.payload):
            raise ConnectionError("short firmware write; result unknown, not retried")
        self.dispatched.set()

    def wait_for_reply(self, send_before):
        try:
            with self.socket:
                if not self.dispatched.wait(max(0.0, send_before - time.monotonic())):
                    raise TimeoutError("single-use endpoint expired before dispatch")
                if self.cancelled:
                    return
                receive_reply(self.socket, self.command, self.deadline)
                self.reply = True
        except (OSError, RuntimeError, ValueError) as exc:
            self.reply = exc

    def cancel(self):
        self.cancelled = True
        self.dispatched.set()
        try:
            self.socket.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass


def mode_query(host):
    return int(request(host, 29999, "RobotMode()"))


def read_dashboard(host):
    """Collect independent diagnostics even if one query is rejected by the firmware."""
    readings, failures = {}, {}
    for name in ("RobotMode", "GetAngle", "GetPose", "GetErrorID"):
        try:
            raw = request(host, 29999, name + "()")
            if name == "RobotMode":
                value = int(raw)
                if not 1 <= value < len(MODES):
                    raise ValueError("invalid mode")
            elif name == "GetErrorID":
                value = json.loads(raw)
                if (
                    not isinstance(value, list)
                    or len(value) not in (5, 6, 7)
                    or not all(
                        isinstance(group, list) and all(type(code) is int for code in group)
                        for group in value
                    )
                ):
                    raise ValueError("invalid controller/servo alarm groups")
            else:
                fields = [v.strip() for v in raw.split(",")]
                if name == "GetAngle" and len(fields) == 6:
                    if any(float(v) != 0.0 for v in fields[4:]):
                        raise ValueError("unexpected nonzero auxiliary joints")
                    fields = fields[:4]
                if name == "GetPose" and len(fields) == 5:
                    hand = fields.pop()
                    if hand not in ("Left", "Right"):
                        raise ValueError("invalid M1 Pro arm orientation")
                    readings["arm_orientation"] = hand
                value = vector([float(v) for v in fields])
            readings[name] = value
        except (RuntimeError, ValueError, OSError, RecursionError) as exc:
            failures[name] = str(exc)
    return readings, failures


def dashboard_issues(sample, dashboard, failures):
    """Cross-check the same four-axis readings for diagnostics and explicit enable."""
    issues = []
    if failures:
        issues.append("dashboard queries failed; check DobotStudio Pro > Remote Control > TCP/IP")
    if "RobotMode" in dashboard:
        if dashboard["RobotMode"] != sample["robot_mode"]:
            issues.append("RobotMode differs from 30004 feedback")
    if "GetAngle" in dashboard and not near(si(dashboard["GetAngle"]), sample["positions"]):
        issues.append("GetAngle differs from QActual")
    if "GetPose" in dashboard:
        pose = dashboard["GetPose"]
        tcp = sample["native_xyzr"]
        if (
            not near(pose[:3], tcp[:3], [0.5, 0.5, 0.1])
            or abs(wrap(math.radians(pose[3]) - math.radians(tcp[3]))) > 0.005
        ):
            issues.append("GetPose differs from ToolVectorActual")
    if any(dashboard.get("GetErrorID", [])):
        issues.append("controller or servo reports alarms; inspect dashboard.GetErrorID")
    return issues


def _joint_args(q):
    return ",".join(f"{v:.6f}" for v in native(q))


def verify_target(host, q):
    """Check the firmware FK without queueing a target."""
    raw = request(host, 29999, f"PositiveSolution({_joint_args(q)},0,0)")
    actual = vector([float(v) for v in raw.split(",")])
    expected = xyzr(fk(q))
    if not (
        near([v / 1000 for v in actual[:3]], expected[:3], [0.001, 0.001, 0.0002])
        and abs(wrap(math.radians(actual[3]) - expected[3])) < 0.005
    ):
        raise ValueError("firmware solution disagrees with M1 Pro target")


def joint_command(q, speed=1, acceleration=1):
    """Serialize the already validated joint endpoint and direction-specific ratios."""
    return f"JointMovJ({_joint_args(q)},SpeedJ={speed},AccJ={acceleration},CP=0)"
