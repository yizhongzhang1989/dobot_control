"""Single-axis native jog for an explicitly commissioned manual session."""

import select
import socket
import threading
import time

from . import admission, linear, model as m, protocol, wide


TIMEOUT = 0.15
MAX_HOLD = 2.0
STOP = "MoveJog()"
JOG_FACTOR = 1


def setup_issue(s, *, transition=False):
    # Only the dedicated jog session may observe its temporary override.
    if transition and s.get("speed_scaling") == JOG_FACTOR:
        return wide.setup_issue(s, speed_scaling=JOG_FACTOR)
    return wide.setup_issue(s)


def review(axis, hold, area):
    """Check a bounded travel corridor; MoveJog itself has no endpoint."""
    if axis not in admission.JOG.values() or not area:
        raise ValueError("点动轴或工作区无效")
    q = m.checked(hold)
    sign = 1 if axis[-1] == "+" else -1
    joint = axis.startswith("J")
    index = int(axis[1]) - 1 if joint else "XYZR".index(axis[0])
    step = (m.SCALE[index] if joint else (0.001 if index < 3 else m.SCALE[3])) * 10
    if joint:
        goal = q.copy()
        goal[index] += step * sign
        line = None
    else:
        xyzr = list(linear.flange(q))
        xyzr[index] += step * sign
        goal = m.ik(m.pose(*xyzr), q)
        goal = [a if abs(a - b) < 1e-12 else b for a, b in zip(q, goal)]
        line = linear.plan(q, goal, area)
    if not wide.path_allowed(q, q, m.checked(goal), q, area):
        raise ValueError("该方向没有足够点动及制动空间，请先调整位置或高度")
    return goal, line, index, sign, step


class NativeJog:
    """One direction, one start, one stop. No restart or motion retries."""

    def __init__(self, axis, hold, device, area, cancel_epoch, ticket):
        self.axis, self.origin, self.device, self.area = axis, list(hold), device, area
        self.goal, self.line, self.index, self.sign, self.step = review(axis, hold, area)
        self.command = (
            f"MoveJog({axis})" if not self.line else f"MoveJog({axis},CoordType=0,User=0,Tool=0)"
        )
        self.cancel_epoch = cancel_epoch
        self.source = (device.generation, device.takeovers)
        self.sent = self.origin.copy()
        self.task = dict(
            id=ticket,
            status="tracking",
            jog_axis=axis,
            positions=self.sent,
            acknowledged=False,
            stop_acknowledged=False,
            stop_confirmed=False,
            jog_seen=False,
            stopping=False,
            jog_factor=JOG_FACTOR,
            factor_restored=False,
            peak_si=[0.0] * 4,
            samples=0,
            commands=0,
            error="",
        )
        self.expires = time.monotonic() + 0.6
        self.started = None
        self.factor_phase = "normal"
        self.released_at = None
        self.release_event = threading.Event()
        self.dispatched = threading.Event()
        self.dispatch_lock = threading.Lock()
        self.done = threading.Event()
        self.worker = self.ready = self.error = None

    def release(self):
        if self.released_at is None:
            self.released_at = time.monotonic()
        self.task["stopping"] = True
        self.release_event.set()

    def expired(self):
        now = time.monotonic()
        return (
            self.release_event.is_set()
            or now >= self.expires
            or (self.started is not None and now - self.started >= MAX_HOLD)
            or self.cancel_epoch != admission.cancel_generation()
        )

    def update(self, op, target, expires):
        if op == admission.RELEASE:
            self.release()
            return
        if (
            self.expired()
            or expires <= time.monotonic()
            or expires > time.monotonic() + TIMEOUT
            or (self.task["samples"] and expires <= self.expires)
            or target != self.goal
        ):
            self.release()
            raise ValueError("点动输入已过期或方向改变，请松开后重试")
        self.expires = expires
        self.task["samples"] += 1

    def check(self, s):
        if (
            self.source != (s["feedback_generation"], s["takeover_generation"])
            or not s["enabled"]
            or s["errors"]
            or s["drag"]
            or s["paused"]
            or s["robot_mode"] not in (5, 11)
            or not protocol.compatible(s)
            or setup_issue(s, transition=self.factor_phase != "normal")
            or (self.factor_phase == "limited" and s["speed_scaling"] != JOG_FACTOR)
        ):
            raise RuntimeError("点动期间反馈、坐标或设备状态异常")
        if s["feedback_frozen"] or s["feedback_age"] >= 0.04:
            # A short duplicate is not an alarm. End this jog and wait for
            # distinct fresh samples before confirming a hold.
            self.release()
            return
        if self.started is None:
            if (
                not protocol.idle(s)
                or not m.near(self.origin, m.feedback_reference(s["positions"]), wide.HOLD_NOISE)
                or not wide.path_allowed(
                    self.origin, s["positions"], self.goal, self.origin, self.area
                )
            ):
                raise RuntimeError("点动起点已变化")
            return
        if s["robot_mode"] == 11 or s["jog"]:
            self.task["jog_seen"] = True
        elif self.task["jog_seen"]:
            self.release()
        elif not self.release_event.is_set() and time.monotonic() - self.started > 0.4:
            raise RuntimeError("未观测到点动模式，已请求停止")
        for name in ("positions", "target_positions"):
            q = m.measured(s[name])
            if not self.area.containing(q):
                raise RuntimeError("点动超出工作区")
            if self.line:
                self.line.check(q)
                delta = linear.flange(q)[self.index] - self.line.start[self.index]
            else:
                delta = q[self.index] - self.origin[self.index]
            for i, value in enumerate(q):
                lo, hi = (
                    (self.line.lower[i], self.line.upper[i])
                    if self.line
                    else sorted((self.origin[i], self.goal[i]))
                )
                if not lo - wide.CORRIDOR[i] <= value <= hi + wide.CORRIDOR[i]:
                    raise RuntimeError("点动偏离预检范围")
            if delta * self.sign < -self.step * 0.05:
                raise RuntimeError("点动方向与反馈不一致")
            if delta * self.sign >= self.step * 0.5:
                self.release()
        for i, v in enumerate(s["velocities"]):
            self.task["peak_si"][i] = max(self.task["peak_si"][i], abs(v))

    def write(self, q, guard):
        if self.started is not None or self.expired() or not self.task["samples"] or q != self.goal:
            return
        if self.worker is None:
            self.worker = threading.Thread(target=self.run, daemon=True, name="m1-jog-stop")
            self.worker.start()
            return
        sock = self.ready
        if sock is None or self.factor_phase != "limited":
            return
        s = self.device.read()
        guard(s)
        self.check(s)
        with self.dispatch_lock:
            if (
                self.expired()
                or self.ready is not sock
                or self.done.is_set()
                or self.factor_phase != "limited"
                or s["speed_scaling"] != JOG_FACTOR
            ):
                return
            self.device.local_jog = True
            self.started = time.monotonic()
            try:
                payload = self.command.encode("ascii")
                if sock.send(payload) != len(payload):
                    raise ConnectionError("点动写入不完整，结果未知")
                self.task["commands"] = 1
            except OSError:
                self.release()
                raise
            finally:
                self.dispatched.set()

    def check_active(self, s):
        # A corridor fault requires a stop, not an early exit from the
        # socket owner. Keep the original fault through the stop handshake.
        try:
            self.check(s)
        except (ValueError, RuntimeError) as exc:
            self.error = self.error or str(exc)
            self.release()

    def set_factor(self, *, restore=False):
        before, after = (JOG_FACTOR, 100) if restore else (100, JOG_FACTOR)
        expected = m.feedback_reference(self.sent) if restore else self.origin

        def stationary():
            s = self.device.read()
            if (
                not protocol.idle(s)
                or not s["enabled"]
                or not protocol.compatible(s)
                or s["feedback_frozen"]
                or s["feedback_age"] >= 0.04
                or self.source != (s["feedback_generation"], s["takeover_generation"])
                or not m.near(m.feedback_reference(s["positions"]), expected, wide.HOLD_NOISE)
                or setup_issue(s, transition=True)
            ):
                raise RuntimeError("点动倍率切换时未确认原设备静止")
            return s

        def guard():
            if stationary()["speed_scaling"] != before:
                raise RuntimeError("点动倍率已被其他操作修改")

        if restore and self.started is not None and not self.task["stop_confirmed"]:
            raise RuntimeError("停止未确认，禁止恢复倍率")
        self.factor_phase = "changing"
        previous = stationary()["timestamp_ms"]
        protocol.request(self.device.host, 29999, f"SpeedFactor({after})", guard=guard)
        # A successful echo precedes the new 30004 value on this controller.
        deadline = time.monotonic() + 0.4
        while time.monotonic() < deadline:
            s = stationary()
            if s["timestamp_ms"] > previous and s["speed_scaling"] == after:
                self.factor_phase = "normal" if restore else "limited"
                self.task["factor_restored"] = restore
                return
            time.sleep(0.005)
        raise RuntimeError(f"未确认点动倍率 {after}%，不再发送运动")

    def run(self):
        try:
            with socket.create_connection((self.device.host, 30003), timeout=0.2) as sock:
                if sock.family == socket.AF_INET:
                    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                protocol.connected_request(sock, "Sync()")
                self.check(self.device.preflight())
                if self.expired():
                    return
                self.set_factor()
                sock.setblocking(False)
                self.ready = sock
                while not self.dispatched.wait(0.005):
                    with self.dispatch_lock:
                        if self.started is None and self.expired():
                            self.ready = None
                            break
                if self.started is not None:
                    self.watch(sock)
                    self.confirm_stop()
                self.ready = None
                self.set_factor(restore=True)
        except (OSError, RuntimeError, ValueError) as exc:
            self.error = f"{self.error}; {exc}" if self.error else str(exc)
        finally:
            self.ready = None
            self.device.local_jog = False
            self.done.set()

    def send_stop(self, sock):
        self.release()
        requested = time.monotonic()
        self.task["release_to_stop_ms"] = round((requested - self.released_at) * 1000, 2)
        self.task["jog_duration_ms"] = round((requested - self.started) * 1000, 2)
        sock.settimeout(0.1)
        sock.sendall(STOP.encode("ascii"))

    def watch(self, sock):
        # Stop must not wait for the start ACK. Read the two ordered echoes
        # separately even when TCP joins them in a single receive.
        stopped = None
        buf = bytearray()
        try:
            while not self.task["stop_acknowledged"]:
                now = time.monotonic()
                if stopped is None:
                    self.check_active(self.device.read())
                    if self.expired():
                        stopped = now
                        self.send_stop(sock)
                if (not self.task["acknowledged"] and now - self.started > 0.4) or (
                    stopped is not None and now - stopped > 0.5
                ):
                    raise TimeoutError("点动应答超时，未重发")
                if not select.select([sock], [], [], 0.005)[0]:
                    continue
                chunk = sock.recv(1024)
                if not chunk or len(buf) + len(chunk) > 4096:
                    raise ConnectionError("点动应答中断")
                buf.extend(chunk)
                while b";" in buf:
                    end = buf.index(b";") + 1
                    if not self.task["acknowledged"]:
                        protocol.parse_reply(buf[:end], self.command)
                        self.task["acknowledged"] = True
                    elif stopped is not None and not self.task["stop_acknowledged"]:
                        protocol.parse_reply(buf[:end], STOP)
                        self.task["stop_acknowledged"] = True
                    else:
                        raise ValueError("多余的点动应答")
                    del buf[:end]
        finally:
            if stopped is None:
                self.send_stop(sock)

    def confirm_stop(self):
        first = None
        after = self.device.read()["timestamp_ms"]
        deadline = time.monotonic() + 0.9
        while time.monotonic() < deadline:
            s = self.device.read()
            self.check_active(s)
            if (
                s["timestamp_ms"] <= after
                or self.source != (s["feedback_generation"], s["takeover_generation"])
                or not s["enabled"]
                or s["feedback_frozen"]
                or s["feedback_age"] >= 0.04
                or not protocol.idle(s)
                or not m.near(s["velocities"], [0.0] * 4, (0.012, 0.012, 0.003, 0.09))
            ):
                first = None
            elif (
                not first
                or not m.near(first["positions"], s["positions"], wide.HOLD_NOISE)
                or (first["feedback_clock"]["duplicates"] != s["feedback_clock"]["duplicates"])
            ):
                first = s
            elif s["timestamp_ms"] - first["timestamp_ms"] >= 120:
                self.sent = list(s["target_positions"])
                self.task["stop_confirmed"] = True
                self.task["release_to_hold_ms"] = round(
                    (time.monotonic() - self.released_at) * 1000, 2
                )
                return
            time.sleep(0.008)
        raise RuntimeError("点动停止未确认")

    def monitor(self, s):
        if self.expired():
            self.release()
        if self.done.is_set() or (self.worker is None and self.release_event.is_set()):
            if self.error:
                raise RuntimeError(self.error)
            if self.started is not None and not self.task.get("stop_confirmed"):
                raise RuntimeError("点动停止未确认")
            self.task.update(status="succeeded", positions=self.sent.copy(), stopping=False)
            return True
        if self.started is not None:
            self.check_active(s)
        else:
            self.check(s)
        return False

    def close(self):
        self.release()
        if self.worker is not None:
            self.worker.join(timeout=1.6)
