"""Ordered 30004 observations for an admitted native curve.

Firmware exposes no executing-command index. Segment identity is therefore
derived from measured geometry; missing endpoints remain explicitly missing.
Command echoes and requested ratios are never substituted for measurements.
"""

import copy
import math
import threading

from . import curved, linear, model as m, wide

FEEDBACK_WINDOW = 64


def projection(move, q):
    point = linear.flange(q)
    line = move.line
    if isinstance(line, curved.Arc):
        fraction, _ = line.circle.nearest(point[:3])
        expected = line.circle.point(fraction)
    else:
        delta = [b - a for a, b in zip(line.start[:3], line.end[:3])]
        length2 = sum(v * v for v in delta)
        if length2 <= 1e-18:
            raise ValueError("A native curve segment must have nonzero length")
        fraction = max(
            0, min(1, sum((p - a) * d for p, a, d in zip(point, line.start, delta)) / length2)
        )
        expected = [a + fraction * d for a, d in zip(line.start, delta)]
    distance = math.dist(point[:3], expected[:3])
    return fraction, distance


class CurveFeedback:
    """A corridor shared by the hardware reader and manager, under one lock."""

    axis = 0
    line = True

    def __init__(self, moves, source):
        self.moves = tuple(moves)
        self.start = self.origin = moves[0].start
        self.target = moves[-1].target
        self.workspace = moves[0].workspace
        self.source = source
        self.lock = threading.RLock()
        self.allowed = 1
        self.active = False
        self.segment = 0
        self.fraction = 0.0
        self.last_stamp = None
        self.last_q = None
        self.records = [
            dict(segment=i, endpoint=None, measured_speeds=None, observations=None)
            for i in range(len(moves))
        ]
        self._rates = [None] * len(moves)

    def allow(self, count):
        with self.lock:
            if not self.allowed <= count <= len(self.moves):
                raise ValueError("Native queue extent cannot move backwards")
            self.allowed = count
            self.active = True

    def _matches(self, q, *, ordered=False):
        candidates = []
        stop = self.allowed
        if ordered:
            # Geometrically close future arcs must not skip a feature reversal.
            # The firmware has no primitive ID: only an actual bottom sample
            # permits progression beyond a CP=0 point. Corridor validation can
            # still cover all submitted primitives, including target feedback.
            for index in range(self.segment, self.allowed):
                if self.moves[index].cp == 0:
                    stop = index + 1
                    if (self.records[index]["endpoint"] or {}).get("within_tolerance"):
                        stop = min(stop + 1, self.allowed)
                    break
        for index in range(max(0, self.segment - 1), stop):
            move = self.moves[index]
            try:
                move.line.check(q)
            except RuntimeError:
                continue
            if any(
                not lo - t <= v <= hi + t
                for lo, hi, t, v in zip(move.line.lower, move.line.upper, wide.CORRIDOR, q)
            ):
                continue
            fraction, distance = projection(move, q)
            candidates.append((distance, index, fraction))
        if not candidates:
            raise RuntimeError("Measured TCP left the submitted native curve corridor")
        # Prefer the nearest geometry, and the earliest segment in an exact
        # overlap (feature descent/ascent). A later frame disambiguates it.
        return min(candidates, key=lambda row: (round(row[0], 9), row[1] < self.segment, row[1]))

    def check(self, s, *, running=False):
        del running  # Explicit start state, not presence of an unrelated speed window.
        with self.lock:
            if (s["feedback_generation"], s["takeover_generation"]) != self.source:
                raise RuntimeError("Native curve measurement source changed")
            if (
                s.get("errors")
                or s["robot_mode"] not in (5, 7)
                or not s["enabled"]
                or any(s[k] for k in ("paused", "drag", "jog", "user", "tool"))
                or s["speed_scaling"] != 100
                or s["payload_kg"]
                or any(s["payload_center_mm"])
                or s.get("hand_type") != int(self.start[1] > 0)
            ):
                raise RuntimeError("Native curve mode, frame, payload or global ratio changed")
            ratios = {(50, 50)} | {(x.speed, x.acceleration) for x in self.moves[: self.allowed]}
            if any(
                pair not in ratios
                for pair in (
                    (s["joint_speed_ratio"], s["joint_acceleration_ratio"]),
                    (s["linear_speed_ratio"], s["linear_acceleration_ratio"]),
                )
            ):
                raise RuntimeError("Native curve reported an unrequested firmware ratio")
            # The 30004 reader checks before publishing its snapshot. A ROS
            # consumer may consequently inspect the preceding, already checked
            # frame after the reader has advanced. The Receiver owns device
            # clock regression detection; never re-ingest older snapshots.
            if self.active and self.last_stamp is not None and s["timestamp_ms"] <= self.last_stamp:
                return
            for key in ("positions", "target_positions"):
                if not wide.inside(self.origin, s[key], workspace=self.workspace):
                    raise RuntimeError("Native curve left the configured workspace")
                if self.active:
                    self._matches(s[key])
                elif not m.near(s[key], self.start):
                    raise RuntimeError("Native curve start changed before dispatch")
            if not self.active or s["timestamp_ms"] == self.last_stamp:
                return
            previous_stamp = self.last_stamp
            self.last_stamp = s["timestamp_ms"]
            _, index, fraction = self._matches(s["positions"], ordered=True)
            # A descent/ascent overlaps exactly. Once the exact bottom was
            # measured, select the upward segment when the observed velocity
            # and increasing Z establish that the reversal really occurred.
            if index == self.segment and fraction < self.fraction and index + 1 < self.allowed:
                next_move = self.moves[index + 1]
                next_fraction, distance = projection(next_move, s["positions"])
                if (self.records[index]["endpoint"] or {}).get(
                    "within_tolerance"
                ) and distance < 0.0015:
                    next_move.line.check(s["positions"])
                    rising = s["velocities"][2] > 0 or (
                        self.last_q and s["positions"][2] > self.last_q[2] + 1e-6
                    )
                    if rising and next_move.line.end[2] > next_move.line.start[2]:
                        index, fraction = index + 1, next_fraction
            if index >= self.segment:
                self.fraction = max(self.fraction, fraction) if index == self.segment else fraction
                self.segment = index
            self._record(index, s)
            xyz = linear.flange(s["positions"])[:3]
            observation = self.records[index]["observations"]
            if observation is None:
                observation = self.records[index]["observations"] = dict(
                    samples=0,
                    first_ms=s["timestamp_ms"],
                    last_ms=s["timestamp_ms"],
                    min_xyz_m=list(xyz),
                    max_xyz_m=list(xyz),
                    max_gap_ms=0,
                )
            observation["samples"] += 1
            observation["max_gap_ms"] = max(
                observation["max_gap_ms"], s["timestamp_ms"] - observation["last_ms"]
            )
            observation["last_ms"] = s["timestamp_ms"]
            for axis, value in enumerate(xyz):
                observation["min_xyz_m"][axis] = min(observation["min_xyz_m"][axis], value)
                observation["max_xyz_m"][axis] = max(observation["max_xyz_m"][axis], value)
            measured_velocity = None
            if previous_stamp is not None and self.last_q is not None:
                dt = (s["timestamp_ms"] - previous_stamp) / 1000
                measured_velocity = [
                    (b - a) / dt for a, b in zip(linear.flange(self.last_q)[:3], xyz)
                ]
            # Keep the nearest genuine endpoint sample on both sides of a
            # join; discrete feedback need not land on the exact join itself.
            for i in range(max(0, index - 1), min(index + 2, self.allowed)):
                if i == index + 1 and self.moves[index].cp == 0:
                    continue
                distance = math.dist(linear.flange(s["positions"])[:3], self.moves[i].line.end[:3])
                previous = self.records[i]["endpoint"]
                if previous is None or distance < previous["distance_m"]:
                    self.records[i]["endpoint"] = dict(
                        positions=list(s["positions"]),
                        timestamp_ms=s["timestamp_ms"],
                        distance_m=distance,
                        within_tolerance=m.near(s["positions"], self.moves[i].target),
                        velocity_m_s=measured_velocity,
                        velocity_interval_ms=None
                        if previous_stamp is None
                        else s["timestamp_ms"] - previous_stamp,
                    )
            self.last_q = list(s["positions"])

    def _record(self, index, s):
        if s["robot_mode"] != 7:
            return  # Idle defaults are not movement-rate evidence.
        rates = self._rates[index]
        if rates is None:
            rates = self._rates[index] = dict(
                samples=0, speed_l=set(), acc_l=set(), override_seen=set()
            )
        rates["samples"] += 1
        rates["speed_l"].add(s["linear_speed_ratio"])
        rates["acc_l"].add(s["linear_acceleration_ratio"])
        rates["override_seen"].add(s["speed_scaling"])
        self.records[index]["measured_speeds"] = dict(
            source="30004",
            identity_source="measured_geometry",
            samples=rates["samples"],
            **{k: sorted(rates[k]) for k in ("speed_l", "acc_l", "override_seen")},
        )

    def current_segment(self):
        with self.lock:
            return self.segment

    def snapshot(self, *, window=None):
        with self.lock:
            start = 0 if window is None else max(0, self.segment - window)
            end = len(self.records) if window is None else min(len(self.records), self.segment + 2)
            return dict(
                segment=self.segment,
                fraction=self.fraction,
                record_offset=start,
                records=copy.deepcopy(self.records[start:end]),
            )
