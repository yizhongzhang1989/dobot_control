"""One reviewed fixed-yaw path. The application can stage only its immediate next leg."""

import math
import threading
import time
import uuid

from . import admission, linear, model as m, point, protocol, wide

PULSE_TIMEOUT = 0.75


def limits(max_speed=100, *, acceleration=False):
    return dict(
        protocol="positions_speed_v1",
        min_speed_l=1,
        max_speed_l=max_speed,
        min_legs=2,
        max_legs=512,
        acc_l_selectable=acceleration,
        min_acc_l=1 if acceleration else None,
        max_acc_l=100 if acceleration else None,
        acceleration_mode="independent" if acceleration else "direction_defaults",
        cp=0,
    )


def leg(start, goal, speed, area, scale=1.0, *, acc_l=None):
    if type(speed) is not int or not 1 <= speed <= point.MAX_LINEAR_SPEED:
        raise ValueError(f"MovL path speed must be 1..{point.MAX_LINEAR_SPEED}%")
    target = point.plan(start, goal, area, speed, scale, straight=True, acc_l=acc_l)
    if target.speed != speed or abs(target.line.end[3] - target.line.start[3]) > sum(m.HOLD_NOISE):
        raise ValueError("MovL path requires constant unwrapped yaw")
    return wide.WideMove(
        0, tuple(start), tuple(goal), tuple(start), speed, target.acceleration, area, target.line
    )


class PreparedLine:
    """Prepare one socket off the manager thread. Only write() can dispatch it."""

    def __init__(self, host, move, expires, last):
        self.move, self.expires, self.last = move, expires, last
        self.exchange = self.error = None
        self.claimed = False
        self.cancelled = threading.Event()
        threading.Thread(target=self.prepare, args=(host,), daemon=True).start()

    def prepare(self, host):
        try:
            protocol.verify_target(host, self.move.target)
            protocol.verify_line_solution(host, self.move, send_before=self.expires)
            if self.cancelled.is_set():
                return
            self.exchange = protocol.MotionExchange(host, self.move.command())
            if self.cancelled.is_set():
                self.exchange.cancel()
            self.exchange.wait_for_reply(self.expires)
        except (OSError, ValueError, RuntimeError) as exc:
            self.error = str(exc)

    def cancel(self):
        self.cancelled.set()
        if self.exchange is not None:
            self.exchange.cancel()


class LinePath:
    def _preview_lines(self, lines):
        if not isinstance(lines, list) or not 2 <= len(lines) <= 512:
            raise ValueError("Expected 2..512 line endpoints")
        with self._lock:
            if not self.point_allowed or not self._lines_supported:
                raise RuntimeError("Manager does not support linear paths")
            state = self.state()
            if problem := point.review_issue(state, 0.12) or wide.setup_issue(state):
                raise RuntimeError(problem)
            if state["frames"]["tcp"]["active"] != "flange":
                raise RuntimeError("Linear paths require flange feedback")
            start = state["wide_joint"]["held"]
            scale = self.parameters.values["motion.step_scale"]
        previous = start
        moves = []
        for item in lines:
            if not isinstance(item, dict) or set(item) not in (
                {"positions", "speed"},
                {"positions", "speed", "acceleration"},
            ):
                raise ValueError("Expected positions, speed and optional acceleration for each leg")
            if "acceleration" in item and (
                not self._line_acceleration or type(item["acceleration"]) is not int
            ):
                raise ValueError("Loaded driver requires supported integer path AccL")
            goal = m.checked(item["positions"])
            if type(item["speed"]) is not int or not 1 <= item["speed"] <= self._line_max_speed:
                raise ValueError(f"Loaded driver supports path SpeedL 1..{self._line_max_speed}%")
            move = leg(
                previous, goal, item["speed"], self.workspace, scale, acc_l=item.get("acceleration")
            )
            moves.append(move)
            previous = goal
        with self._lock:
            latest = self.state()
            if point.identity(latest) != point.identity(state) or not m.near(
                m.start_positions(latest), start
            ):
                raise RuntimeError("Start changed during preview")
            token = uuid.uuid4().hex
            self._line_review = (token, time.monotonic() + 30, point.identity(state), start, moves)
            return dict(
                plan_id=token,
                identity=point.identity(state),
                start=start,
                lines=lines,
                interpolation="MovL",
                motion_authorized=False,
                collision_checked=False,
                planned_ratios=[dict(speed_l=m.speed, acc_l=m.acceleration, cp=0) for m in moves],
            )

    def _start_lines(self, token):
        with self._lock:
            review = self._line_review
            if not review or token != review[0]:
                raise ValueError("Linear path was consumed or replaced")
            self._line_review = None
            _, expires, identity, start, moves = review
            s = self._ready()
            if (
                not self.armed
                or time.monotonic() >= expires
                or point.identity(s) != identity
                or not m.near(m.start_positions(s), start, m.REST_RANGE)
                or point.review_issue(s, 0.12)
                or s.get("feedback_frozen")
            ):
                raise RuntimeError("Linear path requires a fresh armed start and review")
            self._lines = moves
            self._line_records = []
            self._line_pulse = time.monotonic()
            self._line_stamp = 0
            self._staged = 0
            self._line_cancel = admission.cancel_generation()
            return self._submit(
                "line_path", start, list(moves[0].target), self._generation, wide=moves[0]
            )

    def _pulse_lines(self, pulse):
        with self._lock:
            if not isinstance(pulse, dict) or set(pulse) != {"id", "stamp_ns", "cursor"}:
                raise ValueError("Expected a path heartbeat")
            task = self.history.get(pulse["id"])
            cursor, stamp = pulse["cursor"], pulse["stamp_ns"]
            if (
                not task
                or task["kind"] not in ("line_path", "curve_path")
                or task["id"] != self._line_id
                or type(cursor) is not int
                or not 0 <= cursor <= len(self._line_records)
            ):
                raise RuntimeError("Path identity or cursor changed")
            if task is self.active:
                self._require()
                now = time.monotonic()
                if (
                    type(stamp) is not int
                    or stamp <= self._line_stamp
                    or not 0 <= time.time_ns() - stamp < 300_000_000
                    or now - self._line_pulse >= PULSE_TIMEOUT
                ):
                    raise RuntimeError("Path heartbeat expired or out of order")
                self._line_pulse, self._line_stamp = now, stamp
            return dict(
                id=task["id"],
                status=task["status"],
                error=task["error"],
                completed=self._line_records[cursor:],
                segment=task["segment"],
            )

    def _stage_line(self, task, index, epoch, cancel):
        move = self._lines[index]
        try:
            admission.authorize_next_line(
                self.transport,
                epoch,
                move.target,
                move.speed,
                index == len(self._lines) - 1,
                cancel,
                acc_l=move.acceleration if self._line_acceleration else None,
            )
            with self._lock:
                self._require()
                if self.active is not task or self._line_cancel != cancel:
                    return
                self.transport.position(list(move.target))
        except Exception as exc:
            with self._lock:
                if self.active is task and not self.stopping.is_set():
                    self._abort(f"Line handoff failed: {exc}")

    def _advance_lines(self, data, now, fw):
        active = self.active
        i = fw["leg"]
        if i not in (len(self._line_records), len(self._line_records) + 1) or i >= len(self._lines):
            raise RuntimeError("Lost a measured waypoint")
        if i > len(self._line_records):
            previous = fw["previous"]
            if not m.near(previous["positions"], self._lines[i - 1].target):
                raise RuntimeError("Line transition missed its endpoint")
            self._line_records.append(previous)
        move = self._lines[i]
        if not m.near(fw["positions"], move.target, m.HOLD_NOISE):
            raise RuntimeError("Unexpected path endpoint")
        active.update(
            segment=i + 1,
            progress=i / len(self._lines),
            segment_positions=list(move.target),
            firmware_status=fw["status"],
            speed_j=move.speed,
        )
        if fw["status"] == "succeeded":
            if i != len(self._lines) - 1 or not m.near(data["positions"], move.target):
                raise RuntimeError("Unconfirmed final line")
            self._line_records.append(
                dict(
                    positions=data["positions"],
                    timestamp_ms=data["timestamp_ms"],
                    measured_speeds=fw.get("measured_speeds"),
                )
            )
            self._finish("succeeded")
            return
        if fw["status"] in ("aborted", "cancelled") or fw.get("no_start"):
            raise RuntimeError(fw.get("error") or "Linear path interrupted")
        if i + 1 == len(self._lines) or i < self._staged or not fw.get("acknowledged"):
            return
        if data.get("feedback_frozen") or not fw.get("start_observed"):
            return
        # Stage late enough for a 1.5 s single-use ticket, without waiting for a stop.
        if math.dist(linear.flange(data["positions"])[:3], move.line.end[:3]) > 0.0015:
            return
        if self._dispatch_thread.is_alive():
            return
        self._staged = i + 1
        self._dispatch_thread = threading.Thread(
            target=self._stage_line,
            args=(active, i + 1, data["firmware_epoch"], self._line_cancel),
            daemon=True,
            name="m1-stage-line",
        )
        self._dispatch_thread.start()
