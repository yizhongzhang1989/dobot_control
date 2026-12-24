"""Reviewed native curve requests over the existing ROS motion transaction API."""

import copy
import time
import uuid

from . import curved, model as m, point, wide


def loaded_capacity(state):
    # Original native_curve_v1 managers have a fixed 512-segment capacity.
    # Updating only the application must not advertise more than that driver.
    value = state.get("native_curve_max_segments", 512)
    if type(value) is not int or value < 2:
        raise ValueError("Loaded native curve capacity must be an integer >= 2")
    return min(value, curved.MAX_SEGMENTS)


def limits(max_segments=curved.MAX_SEGMENTS):
    return dict(
        protocol="native_curve_v1",
        min_speed_l=1,
        max_speed_l=100,
        min_acc_l=1,
        max_acc_l=100,
        acc_l_selectable=True,
        min_legs=2,
        max_legs=max_segments,
        interpolation=["MovL", "Arc"],
        cp=[0, 100],
        constant_yaw=True,
        feedback_identity="measured_geometry",
    )


class CurvePath:
    def _preview_curves(self, segments, *, start=None):
        with self._lock:
            if not self.point_allowed or not self._curves_supported:
                raise RuntimeError("Loaded manager does not support native_curve_v1")
            if isinstance(segments, list) and len(segments) > self._curve_max_segments:
                raise ValueError(
                    f"Loaded manager supports at most {self._curve_max_segments} native curve "
                    f"segments; received {len(segments)}"
                )
            state = self.state()
            if problem := point.review_issue(state, 0.12) or wide.setup_issue(state):
                raise RuntimeError(problem)
            if state["frames"]["tcp"]["active"] != "flange":
                raise RuntimeError("Native curves require flange feedback")
            held = state["wide_joint"]["held"]
            start = list(held) if start is None else m.checked(start)
            if not m.near(start, held, m.REST_RANGE):
                raise RuntimeError("Frozen native curve start differs from measured hold")
        segments = copy.deepcopy(segments)
        moves = curved.plan(start, segments, self.workspace)
        with self._lock:
            latest = self.state()
            if point.identity(latest) != point.identity(state) or not m.near(
                m.start_positions(latest), start
            ):
                raise RuntimeError("Native curve start changed during preview")
            token = uuid.uuid4().hex
            self._curve_review = (
                token,
                time.monotonic() + 30,
                point.identity(state),
                start,
                moves,
                segments,
            )
            return dict(
                plan_id=token,
                identity=point.identity(state),
                start=start,
                segments=segments,
                interpolation="native_curve_v1",
                motion_authorized=False,
                collision_checked=False,
                planned_ratios=[
                    dict(speed_l=x.speed, acc_l=x.acceleration, cp=x.cp) for x in moves
                ],
            )

    def _start_curves(self, token):
        with self._lock:
            review = self._curve_review
            if not review or token != review[0]:
                raise ValueError("Native curve preview was consumed or replaced")
            self._curve_review = None
            _, expires, identity, start, moves, segments = review
            state = self._ready()
            if (
                not self.armed
                or time.monotonic() >= expires
                or point.identity(state) != identity
                or not m.near(m.start_positions(state), start, m.REST_RANGE)
                or point.review_issue(state, 0.12)
            ):
                raise RuntimeError("Native curve needs a fresh armed start and review")
            self._lines = moves
            self._curve_segments = segments
            self._line_records = []
            self._line_pulse = time.monotonic()
            self._line_stamp = 0
            return self._submit(
                "curve_path", start, list(moves[0].target), self._generation, wide=moves[0]
            )

    def _advance_curves(self, data, now, fw):
        del now
        if not fw.get("curve") or fw["status"] in ("aborted", "cancelled"):
            raise RuntimeError(fw.get("error") or "Native curve interrupted")
        feedback = fw.get("curve_feedback")
        if not feedback:
            return
        index = feedback["segment"]
        if type(index) is not int or not 0 <= index < len(self._lines):
            raise RuntimeError("Native curve segment identity mismatch")
        self.active.update(
            segment=index + 1,
            progress=(index + feedback["fraction"]) / len(self._lines),
            firmware_status=fw["status"],
            native_queue=fw.get("native_queue"),
        )
        count = len(self._lines) if fw["status"] == "succeeded" else max(0, index - 1)
        offset = feedback.get("record_offset", 0)
        records = feedback["records"]
        if type(offset) is not int or not 0 <= offset <= len(self._lines):
            raise RuntimeError("Invalid native curve feedback offset")
        if len(self._line_records) < count and not (
            offset <= len(self._line_records) and count <= offset + len(records)
        ):
            raise RuntimeError("Native curve feedback window missed segments")
        for i in range(len(self._line_records), count):
            record = records[i - offset]
            if record["segment"] != i:
                raise RuntimeError("Native curve record order changed")
            endpoint = record["endpoint"] or {}
            self._line_records.append(
                dict(
                    segment=i,
                    positions=endpoint.get("positions"),
                    timestamp_ms=endpoint.get("timestamp_ms"),
                    endpoint_observed=endpoint.get("within_tolerance", False),
                    distance_m=endpoint.get("distance_m"),
                    velocity_m_s=endpoint.get("velocity_m_s"),
                    velocity_interval_ms=endpoint.get("velocity_interval_ms"),
                    observations=copy.deepcopy(record.get("observations")),
                    measured_speeds=copy.deepcopy(record["measured_speeds"]),
                )
            )
        if fw["status"] == "succeeded":
            if not m.near(data["positions"], self._lines[-1].target):
                raise RuntimeError("Native curve did not finish at its final endpoint")
            self.active["completed"] = copy.deepcopy(self._line_records)
            self._finish("succeeded")
