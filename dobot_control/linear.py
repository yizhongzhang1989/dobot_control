"""M1 Pro MovL: one native line, with a continuous, same-elbow IK envelope."""

from dataclasses import dataclass
import math

from . import model as m


def flange(q):
    x, y, z, _ = m.xyzr(m.fk(q))
    return (x, y, z, q[0] + q[1] + q[3])


@dataclass(frozen=True)
class Line:
    start: tuple
    end: tuple
    lower: tuple
    upper: tuple
    samples: tuple

    def check(self, q):
        p = flange(q)
        # Project onto the finite line, including unwrapped yaw. A wrist turn
        # or a change of elbow must not be hidden by equivalent TCP poses.
        diff = [x - y for x, y in zip(p, self.start)]
        delta = [x - y for x, y in zip(self.end, self.start)]
        tol = (0.0015, 0.0015, 0.0006, math.radians(1))
        numerator = sum(a * b / t**2 for a, b, t in zip(delta, diff, tol))
        denom = sum((a / t) ** 2 for a, t in zip(delta, tol))
        ratio = min(1, max(0, numerator / denom))
        if any(abs(b - ratio * a) > t for a, b, t in zip(delta, diff, tol)):
            raise RuntimeError("TCP 偏离已检查的直线")


def plan(start, goal, area):
    a, b = flange(start), flange(goal)
    if start[1] * goal[1] <= 0 or min(abs(start[1]), abs(goal[1])) < math.radians(3):
        raise ValueError("直线靠近伸直奇异点或改变肘位，请先用关节定位")
    if abs(b[3] - a[3]) >= math.pi - 1e-6:
        raise ValueError("直线旋转方向不唯一，请减小 R 的变化量")
    # XY distance from the origin is convex along a line: its maximum is
    # at an end, its minimum at the projection of the origin. Split there
    # so both elbow angle and polar angle are monotone on each interval.
    dx, dy = b[0] - a[0], b[1] - a[1]
    length2 = dx * dx + dy * dy
    n = max(
        1, math.ceil(math.dist(a[:3], b[:3]) / 0.004), math.ceil(abs(b[3] - a[3]) / math.radians(3))
    )
    times = {i / n for i in range(n + 1)}
    if length2:
        closest = -(a[0] * dx + a[1] * dy) / length2
        if 0 < closest < 1:
            times.add(closest)
    samples = [tuple(start)]
    lower, upper = list(start), list(start)
    for t in sorted(times)[1:]:
        p = tuple(x + (y - x) * t for x, y in zip(a, b))
        try:
            q = m.ik(m.pose(*p), samples[-1])
        except ValueError as exc:
            raise ValueError("直线中途不可达，请调整目标或先用关节定位") from exc
        if abs(flange(q)[3] - p[3]) > 1e-6:
            raise ValueError("直线路径会引起腕轴绕转")
        prev = samples[-1]
        theta = sorted(v[0] + v[1] / 2 for v in (prev, q))
        elbow = sorted((prev[1], q[1]))
        yaw = sorted((flange(prev)[3], p[3]))
        # q1 = theta - q2/2; q4 = yaw - theta - q2/2. These boxes
        # contain the entire interval, not just its sampled endpoints.
        for k, bounds in enumerate((lower, upper)):
            for j, value in enumerate(
                (
                    theta[k] - elbow[1 - k] / 2,
                    elbow[k],
                    sorted((prev[2], q[2]))[k],
                    yaw[k] - theta[1 - k] - elbow[1 - k] / 2,
                )
            ):
                bounds[j] = (min if k == 0 else max)(bounds[j], value)
        samples.append(tuple(q))
    if not m.near(samples[-1], goal, [1e-8] * 4):
        raise ValueError("直线终点肘位或腕轴角度不一致")
    if not set(area.containing(lower)).intersection(area.containing(upper)):
        raise ValueError("直线中途超出同一工作区，请调整路径")
    return Line(a, b, tuple(lower), tuple(upper), tuple(samples))
