"""Independent feedback reader and single-flight firmware commands."""

from contextlib import closing
import fcntl
import ipaddress
import os
from pathlib import Path
import socket
import threading
import time

from . import protocol, wide
from .model import near, checked
from ._native import FeedbackClock, Receiver, SpeedWindow, STALE, FREEZE_LIMIT, IdentityError
from .protocol import compatible, idle

WIDE_FREEZE = "大行程中设备时间戳重复超过 500 ms，运动已中断"
STEP = (0.035, 0.035, 0.005, 0.05)
STEP_OBSERVATION = tuple(step + noise for step, noise in zip(STEP, wide.HOLD_NOISE))


class MotionSpeeds:
    """Single-writer 30004 measurements for one ticket, independent of ROS sampling."""

    def __init__(self, ticket, initial, ratios):
        self.ticket = ticket
        self.generation = initial["feedback_generation"]
        self.window = SpeedWindow(initial["timestamp_ms"], initial["positions"], *ratios)
        self.first_repeat = None
        self.snapshot = None

    def record_repeat(self, sample, clock, generation):
        if (
            self.generation != generation
            or (self.first_repeat or {}).get("source_ms") == sample["timestamp_ms"]
        ):
            return
        self.first_repeat = dict(
            clock.stats,
            reason="source_timestamp_frozen",
            source_ms=sample["timestamp_ms"],
            feedback_generation=generation,
            positions=sample["positions"],
            velocities=sample["velocities"],
            robot_mode=sample["robot_mode"],
        )


class Hardware:
    def __init__(self, host, write=False, *, stroke=None):
        self.host = str(ipaddress.IPv4Address(host))
        self.write = write
        self.closed = threading.Event()
        self.sample = (None, 0.0, None, "waiting for feedback")
        self.last_verified = None
        self._receiver = None
        self.identity_changed = False
        self.connection_lost = False
        self.generation = 0
        self.takeovers = 0
        self.clock = FeedbackClock()
        self.last_issue = None
        self.stroke = stroke
        self.stroke_fault = None
        self.wide_move = None
        self.wide_fault = None
        self._motion_speeds = None
        self._meter_receiver = None
        self.stroke_leg = None
        self.guard = None
        if write:
            folder = (
                Path(os.environ.get("XDG_STATE_HOME", Path.home() / ".local/state"))
                / "dobot_control"
            )
            folder.mkdir(mode=0o700, parents=True, exist_ok=True)
            self.guard = (folder / self.host).open("a")
            try:
                fcntl.flock(self.guard, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except OSError:
                self.guard.close()
                raise RuntimeError("another controller owns this address") from None
        self.thread = threading.Thread(target=self._read, daemon=True)
        self.thread.start()

    @property
    def motion_speeds(self):
        return self._motion_speeds

    @motion_speeds.setter
    def motion_speeds(self, capture):
        # No per-packet Python work for the velocity window. Detach from the
        # original connection even if the reader has since reconnected.
        if capture is None:
            if self._meter_receiver is not None:
                window, repeats = self._meter_receiver.finish_meter()
                if window is not None:
                    self._motion_speeds.snapshot = window.snapshot(repeats)
            self._motion_speeds = None
            self._meter_receiver = None
        else:
            receiver = self._receiver
            if (
                receiver is None
                or capture.generation != self.generation
                or self._motion_speeds is not None
            ):
                raise RuntimeError("motion measurement source unavailable or already in use")
            receiver.start_meter(capture.window)
            self._motion_speeds = capture
            self._meter_receiver = receiver

    @property
    def interrupted(self):
        return self.guard is not None and os.fstat(self.guard.fileno()).st_size != 0

    def mark_control(self, pending):
        """The per-address lock also records an unconfirmed hardware session.

        Only store a flag: there is deliberately no saved command to replay.
        """
        if self.guard is None:
            raise RuntimeError("read-only hardware")
        fd = self.guard.fileno()
        os.ftruncate(fd, int(pending))
        os.fsync(fd)
        if pending:
            directory = os.open(Path(self.guard.name).parent, os.O_RDONLY | os.O_DIRECTORY)
            try:
                os.fsync(directory)
            finally:
                os.close(directory)

    def _read(self):
        identity = None
        while not self.closed.is_set():
            try:
                with socket.create_connection((self.host, 30004), timeout=0.3) as sock:
                    self.generation += 1
                    self.connection_lost = False
                    self.clock = FeedbackClock()
                    with closing(Receiver(sock.fileno(), read_only=not self.write)) as receiver:
                        self._receiver = receiver
                        while not self.closed.is_set():
                            try:
                                s, now, self.clock, advanced = receiver.next()
                            except (OSError, ValueError):
                                self.clock = receiver.error_clock
                                raise
                            if identity is None:
                                identity = s["robot_type"]
                            if identity != s["robot_type"]:
                                raise IdentityError("robot type changed")
                            if s["drag"] or s["jog"] or s["robot_mode"] in (6, 8, 11):
                                self.takeovers += 1
                            if not advanced:
                                # Keep the measurement and its original time together
                                # with the updated packet clock in one atomic snapshot.
                                prev, measured, _, _ = self.sample
                                self.sample = prev, measured, self.clock, ""
                                if capture := self.motion_speeds:
                                    capture.record_repeat(s, self.clock, self.generation)
                                if (
                                    self.wide_move is not None
                                    and not self.wide_fault
                                    and now - measured > FREEZE_LIMIT
                                ):
                                    self.wide_fault = WIDE_FREEZE
                                continue
                            s["feedback_generation"] = self.generation
                            s["takeover_generation"] = self.takeovers
                            move = self.wide_move
                            if move is not None and not self.wide_fault:
                                try:
                                    move.check(s)
                                except (ValueError, RuntimeError) as exc:
                                    self.wide_fault = str(exc)
                            if self.stroke and not self.stroke_fault:
                                try:
                                    self.stroke.check(s, self.stroke_leg)
                                    if s["errors"] or s["robot_mode"] not in (4, 5, 7):
                                        raise RuntimeError("Unexpected mode during vertical test")
                                except (ValueError, RuntimeError) as exc:
                                    self.stroke_fault = str(exc)
                            self.last_verified = (s, now)
                            self.sample = s, now, self.clock, ""
            except IdentityError as exc:
                # Even if a later packet looks valid, this session may never
                # target a replacement controller at the same address.
                self.identity_changed = True
                self.sample = None, 0.0, None, str(exc)
                return
            except (OSError, ValueError) as exc:
                self.last_issue = self.clock.issue or dict(reason=str(exc), **self.clock.stats)
                self.connection_lost = isinstance(exc, OSError)
                self.sample = None, 0.0, None, str(exc)
                self.closed.wait(0.5)
            finally:
                self._receiver = None

    def read(self):
        s, when, clock, error = self.sample
        now = time.monotonic()
        age = now - when
        packet_age = now - clock.arrival if clock else float("inf")
        receiver = self._receiver
        if not s or packet_age >= STALE or receiver is None or not receiver.healthy:
            raise RuntimeError(error or "stale feedback: no new packet")
        if age > FREEZE_LIMIT:
            if self.wide_move is not None and not self.wide_fault:
                self.wide_fault = WIDE_FREEZE
            raise RuntimeError(self.wide_fault or "source_timestamp_frozen over 500 ms")
        return dict(
            s,
            feedback_age=age,
            feedback_packet_age=packet_age,
            feedback_frozen=clock.arrival > when,
            feedback_backend="cpp",
            feedback_clock=clock.stats,
            feedback_issue=clock.issue or self.last_issue,
        )

    def stop_evidence(self, ownership):
        if self.identity_changed:
            raise RuntimeError("robot identity changed; stop not sent")
        try:
            s = self.read()
        except RuntimeError:
            # A clean TCP loss can permit a single hold attempt only within
            # the normal age bound and before the first reconnection.
            if not self.connection_lost or not self.last_verified or ownership is None:
                raise
            s, when = self.last_verified
            if time.monotonic() - when >= STALE:
                raise RuntimeError("stale feedback; stop not sent")
        if s["drag"] or s["jog"] or s["robot_mode"] in (6, 8, 11):
            raise RuntimeError("physical control has priority; stop unconfirmed")
        if ownership is not None and ownership != (self.generation, self.takeovers):
            raise RuntimeError("feedback or physical ownership changed; stop not sent")
        return s

    def preflight(self):
        s = self.read()
        if not self.write or not idle(s) or not compatible(s):
            raise RuntimeError("need writable, idle M1 Pro with verified zero frames")
        if protocol.mode_query(self.host) != s["robot_mode"]:
            raise RuntimeError("dashboard and feedback disagree")
        # Require a quiet window of distinct samples, not just one idle flag.
        deadline = time.monotonic() + FREEZE_LIMIT + STALE
        new = self.read()
        window = s
        while True:
            if (
                time.monotonic() >= deadline
                or not idle(new)
                or new["feedback_generation"] != s["feedback_generation"]
                or new["takeover_generation"] != s["takeover_generation"]
                or not near(new["positions"], s["positions"])
            ):
                raise RuntimeError("stationary feedback not confirmed")
            if (
                new["feedback_frozen"]
                or new["feedback_clock"]["duplicates"] != window["feedback_clock"]["duplicates"]
            ):
                window = new
            elif window["feedback_frozen"]:
                window = new
            elif new["timestamp_ms"] - window["timestamp_ms"] >= 64:
                break
            time.sleep(0.008)
            new = self.read()
        if (
            not idle(new)
            or not compatible(new)
            or new["enabled"] != s["enabled"]
            or not near(new["positions"], s["positions"])
        ):
            raise RuntimeError("feedback changed during preflight")
        return new

    def dashboard(self, command, *, send_before=None, guard=None):
        if not self.write:
            raise RuntimeError("read-only hardware")
        protocol.request(self.host, 29999, command + "()", send_before=send_before, guard=guard)
        enabled = {"EnableRobot": True, "DisableRobot": False}.get(command)
        deadline = time.monotonic() + (0.6 if enabled is None else 2.0)
        first = None
        after = self.read()["timestamp_ms"]
        while time.monotonic() < deadline:
            s = self.read()
            if (
                not s["feedback_frozen"]
                and s["timestamp_ms"] > after
                and idle(s)
                and (enabled is None or s["enabled"] == enabled)
            ):
                if (
                    first
                    and first["feedback_clock"]["duplicates"] == s["feedback_clock"]["duplicates"]
                    and near(first["positions"], s["positions"])
                ):
                    if s["timestamp_ms"] - first["timestamp_ms"] >= 80:
                        return s
                else:
                    first = s
            else:
                first = None
            time.sleep(0.008)
        raise RuntimeError(f"{command} not confirmed by stable feedback")

    def _verified_start(self, q):
        """Fence earlier queue entries, then recheck the measured start before dispatch."""
        if not self.write or not idle(self.read()):
            raise RuntimeError("Writable idle device required")
        protocol.verify_target(self.host, q)
        protocol.request(self.host, 30003, "Sync()")
        return self.preflight()

    def prepare(self, q, anchor):
        s = self._verified_start(q)
        if not s["enabled"] or not wide.fine_step_allowed(s["positions"], anchor, q, STEP):
            raise RuntimeError("outside commissioning envelope or disabled")
        checked(s["positions"])
        return protocol.joint_command(q)

    def prepare_vertical(self, stroke, q, index):
        s = self._verified_start(q)
        if not s["enabled"] or s["feedback_clock"]["freeze_faults"]:
            raise RuntimeError("Require uninterrupted fresh feedback for performance test")
        stroke.check(s)
        speed, acc = stroke.endpoint(s["positions"], q, index)
        return protocol.joint_command(q, speed, acc)

    def prepare_wide(self, move):
        if self.wide_move is not move:
            raise RuntimeError("Current single-axis command required")
        s = self._verified_start(move.target)
        move.check(s)
        if self.wide_fault or self.wide_move is not move or not near(s["positions"], move.start):
            raise RuntimeError(self.wide_fault or "Single-axis start changed or request withdrawn")
        return move.command()

    def close(self):
        self.closed.set()
        self.thread.join(1.0)
        if self.guard:
            self.guard.close()
