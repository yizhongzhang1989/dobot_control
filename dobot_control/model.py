"""Dobot M1 Pro: native J1/J2/J3/J4 order, SI everywhere above the wire."""

import math

NAMES = ["joint1", "joint2", "joint3", "joint4"]
SCALE = (math.pi / 180, math.pi / 180, 0.001, math.pi / 180)
# Conservative *command* envelope, not inferred hard stops.
LIMITS = [(-85, 85, 180), (-130, 130, 180), (5, 245, 1000), (-360, 360, 1000)]
BOUNDS = [tuple(x * k for x in row) for row, k in zip(LIMITS, SCALE)]
RATE = (0.4, 0.4, 0.04, 0.6)
TOL = (0.001, 0.001, 0.0001, 0.0015)


def vector(x, n=4):
    if (
        not isinstance(x, (tuple, list))
        or len(x) != n
        or not all(type(v) in (int, float) and math.isfinite(v) for v in x)
    ):
        raise ValueError(f"expected {n} finite numbers")
    return list(x)


def checked(q):
    q = vector(q)
    if any(not lo <= v <= hi for v, (lo, hi, _) in zip(q, BOUNDS)):
        raise ValueError("outside M1 Pro command envelope")
    return q


def si(values):
    return [v * k for v, k in zip(vector(values), SCALE)]


def native(q):
    return [v / k for v, k in zip(vector(q), SCALE)]


def pose(x, y, z, r):
    return dict(position=[x, y, z], orientation=[0.0, 0.0, math.sin(r / 2), math.cos(r / 2)])


def fk(q):
    a, b, z, c = q
    return pose(
        0.2 * (math.cos(a) + math.cos(a + b)), 0.2 * (math.sin(a) + math.sin(a + b)), z, a + b + c
    )


def xyzr(p):
    if not isinstance(p, dict) or set(p) != {"position", "orientation"}:
        raise ValueError("expected position and orientation")
    x, y, z = vector(p["position"], 3)
    i, j, k, w = vector(p["orientation"])
    if abs(i) + abs(j) > 1e-7 or abs(k * k + w * w - 1) > 1e-6:
        raise ValueError("SCARA requires a unit yaw-only xyzw quaternion")
    return [x, y, z, 2 * math.atan2(k, w)]


def wrap(x):
    return math.atan2(math.sin(x), math.cos(x))


def ik(p, seed):
    x, y, z, r = xyzr(p)
    cosine = (x * x + y * y) / 0.08 - 1
    if not -1 <= cosine <= 1 + 1e-12:
        raise ValueError("unreachable XY")
    b = math.copysign(math.acos(min(1.0, cosine)), seed[1])
    a = math.atan2(y, x) - b / 2
    return checked([a, b, z, seed[3] + wrap(r - a - b - seed[3])])


def flange_solutions(xyzr_si):
    """All distinct absolute joint readings for a base-frame flange pose.

    For inspection only: a continuous planner must not silently switch elbows
    or unwind the wrist when the local IK branch ends.
    """
    x, y, z, r = vector(xyzr_si)
    if not BOUNDS[2][0] <= z <= BOUNDS[2][1]:
        raise ValueError("法兰高度超出 J3 指令范围")
    radius = math.hypot(x, y)
    if radius > 0.4 + 1e-12:
        raise ValueError("平面目标超出 400 mm 臂展")
    # Equal 200 mm links: the endpoint azimuth bisects the elbow angle.
    # The same straight arm can round to either side of 400 mm in FK.
    bend = 0.0 if abs(radius - 0.4) <= 4 * math.ulp(0.4) else 2 * math.acos(min(1.0, radius / 0.4))
    solutions = []
    for b in (bend, -bend) if bend else (0.0,):
        a = math.atan2(y, x) - b / 2
        wrist = math.remainder(math.remainder(r, math.tau) - a - b, math.tau)
        for c in (wrist - math.tau, wrist, wrist + math.tau):
            q = [a, b, z, c]
            # Snap only floating-point roundoff at exact model boundaries.
            if all(lo - 1e-12 <= v <= hi + 1e-12 for v, (lo, hi, _) in zip(q, BOUNDS)):
                solutions.append([min(hi, max(lo, v)) for v, (lo, hi, _) in zip(q, BOUNDS)])
    if not solutions:
        raise ValueError("两种肘位均超出 J1/J2 指令范围")
    return solutions


def near(a, b, tol=TOL):
    return all(abs(x - y) <= t for x, y, t in zip(a, b, tol, strict=True))
