"""M1 firmware double shared by wire, native receiver and isolated ROS tests."""

import socket
import struct
import threading
import time

from dobot_control import model as m


def wait(predicate, timeout=3.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if result := predicate():
            return result
        time.sleep(0.01)
    raise AssertionError("firmware feedback did not reach the expected state")


def packet(q, mode=4):
    b = bytearray(1440)
    struct.pack_into("<H", b, 0, 1440)
    struct.pack_into("<QQ", b, 24, mode, time.monotonic_ns() // 1000000)
    struct.pack_into("<Q", b, 48, 0x0123456789ABCDEF)
    b[1031] = 4
    b[1026] = int(mode in (5, 6, 7, 11))
    b[1027] = int(mode == 6)
    b[1030] = int(mode == 11)
    b[1008] = int(q[1] > 0)
    b[1019] = b[1021] = 50
    b[1016] = b[1017] = 50
    struct.pack_into("<d", b, 64, 100.0)
    b[1014] = int(mode in (5, 7))
    for offset in (192, 432):
        struct.pack_into("<4d", b, offset, *m.native(q))
    x, y, z, r = m.xyzr(m.fk(q))
    struct.pack_into("<4d", b, 624, x * 1000, y * 1000, z * 1000, r / m.SCALE[0])
    return b


class Device:
    def __init__(self):
        self.q = [0.1, 0.6, 0.1, 0.2]
        self.target_override = None
        self.velocity_samples = []
        self.mode = 4
        self.log = []
        self.drop = False
        self.freeze = False
        self.ramp = None
        self.vertical_fixture = False
        self.mode_delay = 0.0
        self.disable_wrist_shift = 0.0
        self.enable_shift = [0.0] * 4
        self.reject_stop = False
        self.reject_clear = False
        self.keep_alarm_on_clear = False
        self.reject_disable = False
        self.alarm_on_enable = False
        self.alarm_enabled = False
        self.keep_alarm_on_disable = False
        self.robot_type = 4
        self.reject_query = False
        self.echo_bad = False
        self.motion_delay = 0.0
        self.ack_without_start = False
        self.jog_reply = True
        self.jog_stop_reply = True
        self.defer_jog_reply = False
        self.speed_scaling = 100
        self.linear_ratios = (50, 50)
        self.speed_delay = 0
        self.jog_velocity = None
        self.bad_solution = False
        self.reject_sync = False
        self.sync_delay = 0.0
        self.dashboard_override = {}

    def connect(self, address, timeout):
        a, b = socket.socketpair()
        a.settimeout(timeout)
        threading.Thread(target=self.serve, args=(address[1], b), daemon=True).start()
        return a

    def serve(self, port, s):
        deferred = b""
        with s:
            try:
                if port == 30004:
                    frozen = None
                    samples = None
                    sample_index = 0
                    while not self.drop:
                        dz = 0.0
                        q = self.q
                        if self.ramp:
                            start, goal, when = self.ramp
                            progress = min(1.0, (time.monotonic() - when) / 0.7)
                            q = start.copy()
                            q[2] += (goal[2] - start[2]) * progress
                            dz = (goal[2] - start[2]) / 0.7
                            if progress >= 1.0:
                                self.q = q
                                self.ramp = None
                                self.mode = 5
                                dz = 0.0
                        data = frozen if self.freeze and frozen else packet(q, self.mode)
                        if data is not frozen:
                            if self.mode == 9:
                                data[1026] = int(self.alarm_enabled)
                                data[1029] = 1
                            if self.target_override is not None:
                                struct.pack_into("<4d", data, 192, *m.native(self.target_override))
                            struct.pack_into("<d", data, 64, self.speed_scaling)
                            # Per-command overrides apply during the move; idle
                            # feedback returns to the controller defaults.
                            if self.mode == 7:
                                data[1019], data[1021] = self.linear_ratios
                            if self.mode == 11 and self.jog_velocity:
                                struct.pack_into("<4d", data, 480, *self.jog_velocity)
                            if samples is not self.velocity_samples:
                                samples, sample_index = self.velocity_samples, 0
                            if self.mode == 7 and sample_index < len(samples):
                                struct.pack_into("<4d", data, 480, *samples[sample_index])
                                sample_index += 1
                        if dz:
                            struct.pack_into("<d", data, 496, dz * 1000)
                            if self.vertical_fixture:
                                data[1016] = data[1017] = 1
                        frozen = data
                        data[1031] = self.robot_type
                        s.sendall(data[:13])
                        s.sendall(data[13:])
                        time.sleep(0.008)
                    return
                if s.family in (socket.AF_INET, socket.AF_INET6):
                    s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                while True:
                    cmd = s.recv(4096).decode()
                    if not cmd:
                        return
                    self.log.append((port, cmd))
                    if cmd in ("RobotMode()", "GetAngle()", "GetPose()", "GetErrorID()"):
                        time.sleep(getattr(self, "dashboard_delay", 0.0))
                    error, value = 0, ""
                    if cmd in self.dashboard_override:
                        value = self.dashboard_override[cmd]
                    elif cmd == "GetErrorID()":
                        value = "[[],[],[],[],[]]"
                    elif cmd == "GetAngle()":
                        value = ",".join(map(str, m.native(self.q)))
                    elif cmd == "GetPose()":
                        x, y, z, r = m.xyzr(m.fk(self.q))
                        value = f"{x * 1000},{y * 1000},{z * 1000},{r / m.SCALE[0] - 360}"
                    elif cmd == "RobotMode()":
                        value = str(self.mode)
                        if self.reject_query:
                            error = -1
                    elif cmd in ("SpeedFactor(1)", "SpeedFactor(100)"):
                        ratio = int(cmd[12:-1])
                        if self.speed_delay:
                            threading.Timer(
                                self.speed_delay, setattr, (self, "speed_scaling", ratio)
                            ).start()
                        else:
                            self.speed_scaling = ratio
                    elif cmd == "EnableRobot()":
                        time.sleep(self.mode_delay)
                        self.q = [q + offset for q, offset in zip(self.q, self.enable_shift)]
                        self.alarm_enabled = self.alarm_on_enable
                        self.mode = 9 if self.alarm_on_enable else 5
                    elif cmd == "Sync()":
                        if self.sync_delay:
                            time.sleep(self.sync_delay)
                        if self.reject_sync:
                            error = -1
                    elif cmd == "DisableRobot()":
                        time.sleep(self.mode_delay)
                        if self.reject_disable:
                            error = -1
                        else:
                            self.q[3] += self.disable_wrist_shift
                            self.alarm_enabled = False
                            self.mode = 9 if self.keep_alarm_on_disable else 4
                    elif cmd == "ClearError()":
                        if self.reject_clear:
                            error = -1
                        elif not self.keep_alarm_on_clear:
                            self.mode = 5 if self.alarm_enabled else 4
                            self.dashboard_override.pop("GetErrorID()", None)
                    elif cmd == "ResetRobot()":
                        if self.reject_stop:
                            error = -1
                        elif self.mode != 4 and not (self.keep_alarm_on_clear and self.mode == 9):
                            self.mode = 5
                    elif cmd.startswith("PositiveSolution("):
                        args = [float(v) for v in cmd.split("(")[1].split(",")[:4]]
                        x, y, z, r = m.xyzr(m.fk(m.si(args)))
                        values = [x * 1000, y * 1000, z * 1000, r / m.SCALE[0]]
                        if self.bad_solution:
                            values[2] += 10
                        value = ",".join(map(str, values))
                    elif cmd.startswith("SetArmOrientation("):
                        self.plan_hand = int(cmd.split("(")[1][0])
                    elif cmd.startswith("InverseSolution("):
                        args = [float(v) for v in cmd.split("(")[1].split(",")[:4]]
                        seed = self.q.copy()
                        seed[1] = 1 if getattr(self, "plan_hand", 0) else -1
                        q = m.ik(
                            m.pose(
                                args[0] / 1000, args[1] / 1000, args[2] / 1000, args[3] * m.SCALE[0]
                            ),
                            seed,
                        )
                        value = ",".join(map(str, m.native(q)))
                    elif cmd == "MoveJog()":
                        self.mode = 5
                        if not self.jog_stop_reply:
                            continue
                    elif cmd.startswith("MoveJog("):
                        self.mode = 11
                        if self.defer_jog_reply:
                            deferred = f"0,{{}},{cmd};".encode()
                            continue
                        if not self.jog_reply:
                            continue
                    elif cmd.startswith(("JointMovJ(", "MovL(")):
                        if cmd.startswith("MovL("):
                            options = dict(
                                part.split("=")
                                for part in cmd.rstrip(")").split(",")
                                if "=" in part
                            )
                            self.linear_ratios = (int(options["SpeedL"]), int(options["AccL"]))
                        if not self.ack_without_start:
                            self.mode = 7
                        if self.vertical_fixture:
                            goal = m.si([float(v) for v in cmd.split("(")[1].split(",")[:4]])
                            self.ramp = self.q.copy(), goal, time.monotonic()
                        if self.motion_delay:
                            time.sleep(self.motion_delay)
                        if self.echo_bad:
                            cmd = "Other()"
                    else:
                        error = -10000
                    if deferred:
                        s.sendall(deferred + f"{error},{{{value}}},{cmd};".encode())
                        deferred = b""
                        continue
                    s.sendall(f"{error},{{{value}}},".encode())
                    s.sendall((cmd + ";").encode())
            except OSError:
                return
