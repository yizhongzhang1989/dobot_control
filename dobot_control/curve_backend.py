"""Native curve execution within the existing manager claim and stop lifecycle."""

import secrets
import threading
import time

from . import admission, curve_admission, curved, model as m, point, protocol, wide
from .curve_feedback import CurveFeedback, FEEDBACK_WINDOW
from .curve_queue import CurveQueue, LOOKAHEAD


class NativeCurveBackend:
    def _configure_curve(self, changes):
        identifier, expires, generation, start, segments = curve_admission.verify(
            changes, self.key, self._epoch
        )
        s = self.device.read()
        source = (s["feedback_generation"], s["takeover_generation"])
        if (
            not self.point_allowed
            or not self.armed
            or self._manual
            or self.fault
            or self.unconfirmed
            or self._input != "idle"
            or self._source != source
            or self._task["status"] in ("prepared", "preflight", "running", "tracking")
            or self.anchor is None
            or not s["enabled"]
            or not protocol.idle(s)
            or not protocol.compatible(s)
            or wide.setup_issue(s)
            or generation != self._cancel_epoch
            or not m.near(start, s["positions"], m.REST_RANGE)
            or not m.near(start, self.reference, m.REST_RANGE)
        ):
            raise RuntimeError("Native curve requires the reviewed, claimed idle start")
        if m.near(segments[0]["positions"], start):
            raise ValueError("First native curve endpoint is inside settling tolerance")
        # Keep the parameter callback bounded: full geometry validation runs
        # in the existing preflight worker, before any firmware motion can be
        # prepared. Holding the manager callback lock here starves state
        # publication for large paths.
        self._curve_request = (start, segments, source)
        self._curve = None
        self._curve_queue = None
        self._exchange = self._prepared = None
        self._task = dict(
            id=identifier,
            status="prepared",
            error="",
            positions=m.checked(segments[-1]["positions"]),
            curve=True,
            axis=0,
            segment=0,
            acknowledged=False,
            start_observed=False,
        )
        self._curve_trigger = list(segments[0]["positions"])
        self._start_q = list(start)
        self._input = "consumed"
        self._expires = expires
        self._permit = None
        self._cancel_epoch = generation
        self._admission_op = curve_admission.START
        self._admission_id = identifier
        self._admission_source = source
        self._admission_position = list(s["positions"])
        self._admission_enabled = s["enabled"]
        self._epoch = secrets.randbits(48) + 1
        self._stop_proof = self._interrupted_move = self._verified_hold = self._stop_candidate = (
            None
        )
        self.device.wide_fault = None
        self.device.wide_move = None

    def _curve_guard(self, *, initial=False):
        s = self.device.read()
        if (
            self.closed
            or not self.armed
            or self.fault
            or self.unconfirmed
            or self._manual
            or self._cancel_epoch != admission.cancel_generation()
            or self._source != (self.device.generation, self.device.takeovers)
            or self._task["status"] not in ("preflight", "running")
            or self._curve is None
            or self.device.wide_move is not self._curve
            or not protocol.compatible(s)
            or s["feedback_packet_age"] >= 0.12
        ):
            raise RuntimeError("Native curve authority or source withdrawn")
        self._check_wide(s, running=True)
        if initial:
            if time.monotonic() >= self._expires:
                raise RuntimeError("Native curve start ticket expired")
            self._before_send()
            if not m.near(s["positions"], self._start_q, m.REST_RANGE):
                raise RuntimeError("Native curve start changed in preflight")
        return s

    def _prepare_curve(self, task, request):
        prepared = None
        try:
            start, segments, source = request
            curve = CurveFeedback(curved.plan(start, segments, self.workspace), source)
            with self._mutex:
                if self.closed or self._task is not task or task["status"] != "preflight":
                    return
                self._curve = curve
                self.device.wide_move = curve
            self._reset_after_drag(task, self._expires)
            self._curve_guard(initial=True)
            first = curve.moves[0]
            self.device._verified_start(first.target)
            # Fix and verify the firmware's planning hand once. Every later
            # primitive is analytically checked for the same elbow/yaw and
            # continuous joint workspace; no Sync enters the running queue.
            protocol.verify_line(
                self.device.host,
                first,
                send_before=self._expires,
                guard=lambda: self._curve_guard(initial=True),
            )
            prepared = CurveQueue(self.device.host, [x.command() for x in curve.moves])
        except (OSError, RuntimeError, ValueError) as exc:
            prepared = exc
        with self._mutex:
            if self.closed or self._task is not task or task["status"] != "preflight":
                if isinstance(prepared, CurveQueue):
                    prepared.cancel()
                return
            self._prepared = prepared

    def _command_curve(self, q):
        task = self._task
        if q != self._curve_trigger:
            if task["status"] == "prepared" and q == self.reference:
                return
            raise RuntimeError("Native curve has no matching claimed position trigger")
        if task["status"] == "prepared":
            if time.monotonic() >= self._expires:
                raise RuntimeError("Native curve start ticket expired")
            if self._worker and self._worker.is_alive():
                raise RuntimeError("Previous native preflight is still active")
            self.reference = q
            task["status"] = "preflight"
            self._worker = threading.Thread(
                target=self._prepare_curve, args=(task, self._curve_request), daemon=True
            )
            self._worker.start()
            return
        if task["status"] not in ("preflight", "running"):
            return
        if task["status"] == "preflight":
            with self._mutex:
                pending, self._prepared = self._prepared, None
            if pending is None:
                return
            if isinstance(pending, Exception):
                raise pending
            self._curve_queue = pending
            s = self._curve_guard(initial=True)
            self._deadline = (
                time.monotonic()
                + 2
                + sum(point.timeout(x.start, x.target, x.speed, True) for x in self._curve.moves)
            )
            self._settled = None
            self._after = s["timestamp_ms"]
            task.update(
                status="running",
                start_positions=self._start_q.copy(),
                queue_running_at_send=s["queue_running"],
            )
        self._curve_guard()
        segment = self._curve.current_segment()
        self._curve.allow(min(len(self._curve.moves), segment + LOOKAHEAD))
        self._curve_queue.write(segment, guard=self._curve_guard, send_before=self._deadline)

    def _monitor_curve(self, s):
        queue = self._curve_queue.snapshot()
        if queue["error"]:
            raise RuntimeError(queue["error"])
        now = time.monotonic()
        if now >= self._deadline:
            raise RuntimeError("Native curve completion timed out")
        task = self._task
        progress = self._curve.snapshot(window=FEEDBACK_WINDOW)
        task.update(
            native_queue=queue,
            curve_feedback=progress,
            segment=progress["segment"],
            acknowledged=queue["acknowledged"] == len(self._curve.moves),
        )
        task["start_observed"] |= s["robot_mode"] == 7 or not m.near(s["positions"], self._start_q)
        if not (
            task["acknowledged"]
            and task["start_observed"]
            and not s["feedback_frozen"]
            and progress["segment"] == len(self._curve.moves) - 1
            and s["timestamp_ms"] > self._after
            and protocol.idle(s)
            and m.near(s["positions"], task["positions"])
            and m.near(s["target_positions"], task["positions"])
            and m.near(s["velocities"], [0.0] * 4, m.REST_SPEED)
        ):
            self._settled = None
            return
        if self._settled is None or not m.near(s["positions"], self._settled[1], m.REST_RANGE):
            self._settled = (s["timestamp_ms"], list(s["positions"]))
        if s["timestamp_ms"] - self._settled[0] >= 120:
            task["status"] = "succeeded"
            self.anchor = list(task["positions"])
            self.device.wide_move = None
            self._curve_queue.cancel()
