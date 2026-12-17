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
    b[1026] = int(mode in (5, 7))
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
        self.mode = 4
        self.log = []
        self.drop = False
        self.freeze = False
        self.ramp = None
        self.vertical_fixture = False
        self.mode_delay = 0.0
        self.disable_wrist_shift = 0.0
        self.reject_stop = False
        self.reject_disable = False
        self.robot_type = 4
        self.reject_query = False
        self.echo_bad = False
        self.motion_delay = 0.0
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
        with s:
            try:
                if port == 30004:
                    frozen = None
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
                cmd = s.recv(4096).decode()
                if not cmd:
                    return
                self.log.append((port, cmd))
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
                elif cmd == "EnableRobot()":
                    time.sleep(self.mode_delay)
                    self.mode = 5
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
                        self.mode = 4
                elif cmd == "ResetRobot()":
                    if self.reject_stop:
                        error = -1
                    else:
                        self.mode = 5
                elif cmd.startswith("PositiveSolution("):
                    args = [float(v) for v in cmd.split("(")[1].split(",")[:4]]
                    x, y, z, r = m.xyzr(m.fk(m.si(args)))
                    values = [x * 1000, y * 1000, z * 1000, r / m.SCALE[0]]
                    if self.bad_solution:
                        values[2] += 10
                    value = ",".join(map(str, values))
                elif cmd.startswith("JointMovJ("):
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
                s.sendall(f"{error},{{{value}}},".encode())
                s.sendall((cmd + ";").encode())
            except OSError:
                return
