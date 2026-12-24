"""Fixed-yaw native MovL/Arc geometry; preview only, with continuous workspace bounds."""

import math
from dataclasses import dataclass

from robot_application_toolkit.circular_path import CircularArc

from . import linear, model as m, protocol, wide

# Complete reviewed path capacity, independent of the 16-command firmware
# lookahead. 1,024 segments cover a 200-feature rounded route and fit the
# existing 256 KiB ROS request envelope. The signed parameter uses at most
# 12,292 doubles, below the hardware adapter's 65,536-element bound.
MAX_SEGMENTS = 1024
ROW_SIZE = 12


@dataclass(frozen=True)
class Arc:
    start: tuple
    end: tuple
    via: tuple
    lower: tuple
    upper: tuple
    samples: tuple
    circle: CircularArc

    def check(self, q):
        p = linear.flange(q)
        fraction, _ = self.circle.nearest(p[:3])
        projected = self.circle.point(fraction)
        if any(
            abs(x - y) > t for x, y, t in zip(p[:3], projected, (0.0015, 0.0015, 0.0006))
        ) or abs(p[3] - self.start[3]) > math.radians(1):
            raise RuntimeError("TCP 偏离已检查的圆弧")


def arc_plan(start, via, goal, area):
    a, b, v = map(linear.flange, (start, goal, via))
    if max(abs(v[3] - a[3]), abs(b[3] - a[3])) > 1e-7:
        raise ValueError("Native curve path requires constant unwrapped yaw")
    circle = CircularArc.through(a[:3], v[:3], b[:3])
    if circle.sweep > math.pi + 1e-9:
        raise ValueError("Only arcs of at most 180 degrees are supported")
    delta = [b[j] - a[j] for j in (0, 1)]
    distance = math.hypot(*delta)
    if distance < 1e-7:
        raise ValueError("Curve needs a nonzero horizontal projection")
    direction = [d / distance for d in delta]
    # The XY projection must follow the same line as its endpoints. This gives
    # the same analytic elbow/polar bounds as MovL, independently of arc Z.
    side = (-direction[1], direction[0])
    if any(
        abs(sum(axis[j] * side[j] for j in (0, 1))) > 1e-7
        for axis in (circle.x_axis, circle.y_axis)
    ):
        raise ValueError("Only vertical-plane feature arcs are supported")

    def extrema(axis):
        alpha = sum(circle.x_axis[j] * axis[j] for j in range(3))
        beta = sum(circle.y_axis[j] * axis[j] for j in range(3))
        critical = math.atan2(beta, alpha) % math.pi
        angles = [0.0, circle.sweep]
        angles.extend(t for t in (critical, critical + math.pi) if 0 < t < circle.sweep)
        return [circle.point(t / circle.sweep) for t in angles]

    along = extrema((*direction, 0))
    projections = [sum((p[j] - a[j]) * direction[j] for j in (0, 1)) for p in along]
    if min(projections) < -1e-8 or max(projections) > distance + 1e-8:
        raise ValueError("Arc reverses beyond its horizontal endpoints")
    envelope = linear.plan(start, goal, area)
    low, high = list(envelope.lower), list(envelope.upper)
    heights = [p[2] for p in extrema((0, 0, 1))]
    low[2], high[2] = min(heights), max(heights)
    if not set(area.containing(low)).intersection(area.containing(high)):
        raise ValueError("Circular arc exceeds a continuous workspace cell")
    samples, previous = [], start
    for p in circle.samples(0.004):
        q = m.ik(m.pose(*p, a[3]), previous)
        if abs(linear.flange(q)[3] - a[3]) > 1e-7:
            raise ValueError("Circular arc changes the wrist revolution")
        samples.append(tuple(q))
        previous = q
    if not m.near(samples[-1], goal, [1e-7] * 4):
        raise ValueError("Circular endpoint changes the kinematic branch")
    if not m.near(m.ik(m.pose(*v), start), via, [1e-7] * 4):
        raise ValueError("Circular via point changes the kinematic branch")
    return Arc(a, b, v, tuple(low), tuple(high), tuple(samples), circle)


@dataclass(frozen=True)
class Segment(wide.WideMove):
    cp: int = 0

    def command(self):
        if isinstance(self.line, Arc):
            return protocol.arc_command(
                self.line.via, self.line.end, self.speed, self.acceleration, blend=self.cp
            )
        return protocol.linear_command(self.line.end, self.speed, self.acceleration, blend=self.cp)


def plan(start, segments, area):
    """Validate all native segments before accepting an explicit curved-path request."""
    start = m.checked(start)
    if not isinstance(segments, list) or not 2 <= len(segments) <= MAX_SEGMENTS:
        count = len(segments) if isinstance(segments, list) else "non-list"
        raise ValueError(f"Expected 2..{MAX_SEGMENTS} native curve path segments; received {count}")
    previous, moves = start, []
    for item in segments:
        required = {"positions", "speed", "acceleration", "cp"}
        if not isinstance(item, dict) or set(item) not in (required, required | {"via"}):
            raise ValueError("Expected positions, speed, acceleration, cp and optional via")
        if any(
            type(item[k]) is not int or not 1 <= item[k] <= 100 for k in ("speed", "acceleration")
        ):
            raise ValueError("Native curve SpeedL and AccL must be 1..100%")
        if type(item["cp"]) is not int or item["cp"] not in (0, 100):
            raise ValueError("Curve joins require CP=100; exact endpoints require CP=0")
        goal = m.checked(item["positions"])
        if abs(linear.flange(goal)[3] - linear.flange(start)[3]) > 1e-7:
            raise ValueError("Native curve path must preserve yaw")
        line = (
            arc_plan(previous, m.checked(item["via"]), goal, area)
            if "via" in item
            else linear.plan(previous, goal, area)
        )
        move = Segment(
            0,
            tuple(previous),
            tuple(goal),
            tuple(start),
            item["speed"],
            item["acceleration"],
            area,
            line,
            item["cp"],
        )
        if moves and moves[-1].cp:

            def tangent(segment, end):
                path = segment.line
                if isinstance(path, Arc):
                    return path.circle.tangent(int(end))
                d = [b - a for a, b in zip(path.start[:3], path.end[:3])]
                length = math.sqrt(sum(v * v for v in d))
                return [v / length for v in d]

            if math.dist(tangent(moves[-1], True), tangent(move, False)) > 1e-5:
                raise ValueError(
                    "Blended native segments must be tangent, not arbitrary corner cuts"
                )
        moves.append(move)
        previous = goal
    if moves[-1].cp != 0:
        raise ValueError("The last native segment must end at an exact stop")
    return moves


def pack(start, segments):
    """Bounded numeric ROS payload; every value is covered by the launch MAC."""
    data = list(start)
    for s in segments:
        data.extend(
            [
                int("via" in s),
                s["speed"],
                s["acceleration"],
                s["cp"],
                *s["positions"],
                *s.get("via", [0] * 4),
            ]
        )
    return list(map(float, data))


def unpack(data):
    if (
        not isinstance(data, (list, tuple))
        or not 4 + 2 * ROW_SIZE <= len(data) <= 4 + MAX_SEGMENTS * ROW_SIZE
        or (len(data) - 4) % ROW_SIZE
    ):
        raise ValueError("Invalid native curve payload length")
    if any(type(v) not in (int, float) or not math.isfinite(v) for v in data):
        raise ValueError("Nonfinite native curve payload")
    start = m.checked(data[:4])
    segments = []
    for i in range(4, len(data), ROW_SIZE):
        row = data[i : i + ROW_SIZE]
        if row[0] not in (0, 1) or any(v != int(v) for v in row[:4]):
            raise ValueError("Invalid native segment tags")
        segment = dict(
            positions=list(row[4:8]), speed=int(row[1]), acceleration=int(row[2]), cp=int(row[3])
        )
        if row[0]:
            segment["via"] = list(row[8:12])
        elif any(row[8:12]):
            raise ValueError("A line cannot hide circular via coordinates")
        segments.append(segment)
    return start, segments
