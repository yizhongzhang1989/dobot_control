"""In-process native FIFO fixture. All ports are socket pairs, no hardware IP."""

from collections import deque
import threading
import time

from robot_application_toolkit.circular_path import CircularArc

from dobot_control import linear, model as m
from loopback import Device


class ResetSocket:
    def __init__(self, sock, reset):
        self.sock, self.reset = sock, reset

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.sock.close()

    def __getattr__(self, name):
        return getattr(self.sock, name)

    def recv(self, size):
        data = self.sock.recv(size)
        if data == b"ResetRobot()":
            self.reset()
        return data


class CurveDevice(Device):
    def __init__(self):
        super().__init__()
        self.queue = deque()
        self.mutex = threading.Lock()
        self.cancel_generation = 0
        self.started = []
        self.finished = []
        self.ack_delay = 0
        self.reject_arc = False
        self.duration = 0.15
        self.trace = []
        self.closed = threading.Event()
        self.worker = threading.Thread(target=self.execute, daemon=True)
        self.worker.start()

    def reset(self):
        with self.mutex:
            self.queue.clear()
            self.cancel_generation += 1
            if self.mode != 4:
                self.mode = 5

    def serve(self, port, sock):
        if port == 29999:
            return super().serve(port, ResetSocket(sock, self.reset))
        if port != 30003:
            return super().serve(port, sock)
        buffer = b""
        with sock:
            try:
                while not self.closed.is_set():
                    part = sock.recv(16384)
                    if not part:
                        return
                    buffer += part
                    while b")" in buffer:
                        raw, buffer = buffer.split(b")", 1)
                        cmd = (raw + b")").decode()
                        self.log.append((port, cmd))
                        error = 0
                        if cmd == "Sync()":
                            if self.queue or self.mode == 7:
                                error = -1
                        elif cmd.startswith(("MovL(", "Arc(")):
                            if self.reject_arc and cmd.startswith("Arc("):
                                error = -1
                            else:
                                with self.mutex:
                                    self.queue.append(cmd)
                        else:
                            error = -10000
                        if self.ack_delay:
                            time.sleep(self.ack_delay)
                        sock.sendall(f"{error},{{}},{cmd};".encode())
            except OSError:
                return

    def execute(self):
        previous_stop = True
        while not self.closed.wait(0.001):
            with self.mutex:
                if not self.queue:
                    continue
                cmd = self.queue.popleft()
                epoch = self.cancel_generation
                start = list(self.q)
                self.started.append(cmd)
            parts = cmd[:-1].split("(")[1].split(",")
            count = 8 if cmd.startswith("Arc(") else 4
            values = list(map(float, parts[:count]))
            options = dict(v.split("=") for v in parts[count:])
            points = [
                [v / 1000 for v in values[i : i + 3]] + [values[i + 3] * m.SCALE[0]]
                for i in range(0, count, 4)
            ]
            a = linear.flange(start)
            end = points[-1]
            arc = CircularArc.through(a[:3], points[0][:3], end[:3]) if count == 8 else None
            began = time.monotonic()
            previous = start
            exact_end = int(options["CP"]) == 0
            while not self.closed.wait(0.004):
                fraction = min(1, (time.monotonic() - began) / self.duration)
                # CP=0 reverses with zero velocity; no timed dwell is added.
                # CP=100 joins do not force either endpoint to zero. This is
                # synthetic kinematics, not a firmware acceleration model.
                if previous_stop and exact_end:
                    fraction = 3 * fraction**2 - 2 * fraction**3
                elif previous_stop:
                    fraction = fraction**2
                elif exact_end:
                    fraction = 2 * fraction - fraction**2
                xyz = (
                    arc.point(fraction)
                    if arc
                    else [x + fraction * (y - x) for x, y in zip(a[:3], end[:3])]
                )
                # MovL interpolates orientation together with translation.
                # Jumping to the final yaw would violate the driver's checked
                # straight path for single moves containing rotation.
                yaw = a[3] + fraction * (end[3] - a[3])
                q = m.ik(m.pose(*xyz, yaw), previous)
                with self.mutex:
                    if epoch != self.cancel_generation:
                        break
                    self.mode = 7
                    self.linear_ratios = int(options["SpeedL"]), int(options["AccL"])
                    self.q = q
                    self.velocity_samples = [
                        m.native([(b - a) / 0.004 for a, b in zip(previous, q)])
                    ] * 10
                    self.trace.append((time.monotonic(), cmd, list(q)))
                    if fraction == 1:
                        previous_stop = exact_end
                        self.finished.append(cmd)
                        if not self.queue:
                            self.mode = 5
                        break
                previous = q

    def close(self):
        self.reset()
        self.closed.set()
        self.drop = True
        self.worker.join(1)
