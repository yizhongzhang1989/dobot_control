"""Read-only M1 Pro joint-space screening; not a general collision certificate.

Dimensions are conservative planar envelopes of the vendor ROS model. See
docs/path-preview.md for the coordinate mapping, exclusions and tolerances.
"""

import math

from . import model as m

ARM = 0.200
MAST_X = -0.120
FOREARM = 0.034
CARRIAGE = 0.089
MARGIN = 0.008
MAX_POINTS = 32
SAMPLES = 32


def _distance(a, b, x):
    """Distance from (x, 0) to the finite elbow-to-wrist segment."""
    vx, vy = math.cos(a + b), math.sin(a + b)
    dx, dy = ARM * math.cos(a) - x, ARM * math.sin(a)
    t = min(ARM, max(0.0, -dx * vx - dy * vy))
    return math.hypot(dx + t * vx, dy + t * vy)


def clearance(a, b, z):
    # Project the forearm and wrist against the swept stationary housings.
    # Use a larger lower housing below 75 mm, including the base plate.
    mast = 0.076 if z >= 0.075 else 0.112
    foot = 0.076 if z >= 0.075 else 0.141
    wrist_x = ARM * (math.cos(a) + math.cos(a + b))
    wrist_y = ARM * (math.sin(a) + math.sin(a + b))
    return min(
        (_distance(a, b, MAST_X) - mast - FOREARM - MARGIN, "forearm_mast"),
        (_distance(a, b, 0.0) - CARRIAGE - FOREARM - MARGIN, "forearm_carriage"),
        (math.hypot(wrist_x - MAST_X, wrist_y) - foot - 0.009 - MARGIN, "wrist_base"),
    )


def screen(start, goal):
    """Conservatively check *any* ordering of monotone joint progress.

    At most 400 mm/rad of point motion for J1, 200 mm/rad for J2.
    Subdivide until every box is separated or a witness/budget limit is hit.
    No interpolation assumption about the physical firmware is required.
    """
    x, y, z, _ = m.checked(start)
    a, b, h, _ = m.checked(goal)
    low = min(z, h)
    pending = [(x, a, y, b)]
    minimum = math.inf
    pair = None
    checks = 0
    while pending:
        x0, x1, y0, y1 = pending.pop()
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        d, kind = clearance(cx, cy, low)
        checks += 1
        dx, dy = ARM * abs(x1 - x0), ARM * 0.5 * abs(y1 - y0)
        bound = d - dx - dy
        if bound > 0:
            if bound < minimum:
                minimum, pair = bound, kind
            continue
        if d <= 0 or dx + dy < 0.0005 or checks >= 512:
            return dict(
                status="risk" if d <= 0 else "uncertain",
                pair=kind,
                witness=[cx, cy, low],
                clearance_m=d if d <= 0 else bound,
            )
        if dx >= dy:
            pending.extend([(x0, cx, y0, y1), (cx, x1, y0, y1)])
        else:
            pending.extend([(x0, x1, y0, cy), (x0, x1, cy, y1)])
    return dict(status="clear", pair=pair, clearance_m=minimum, witness=None)


def require_clear(start, goal):
    result = screen(start, goal)
    if result["status"] != "clear":
        raise ValueError("名义自碰撞预检未通过，请核对路径：" + result["pair"])


def _snapshot(info, state):
    if (
        info.get("model") != "Dobot M1 Pro"
        or info.get("joint_names") != m.NAMES
        or info.get("instance_id") != state.get("instance_id")
        or not info.get("instance_id")
        or info.get("backend") != state.get("backend")
        or not state.get("connected")
        or state.get("joint_names") != m.NAMES
        or state.get("motion")
        or state.get("streaming")
        or state.get("mode") not in ("idle", "disabled")
        or state.get("errors")
        or state.get("stop_unconfirmed")
        or state.get("recovery_required")
    ):
        raise RuntimeError("需要同一台空闲、反馈正常的 M1 Pro")
    age = state.get("feedback_age")
    if type(age) not in (float, int) or not 0 <= age < 0.2:
        raise RuntimeError("需要新鲜关节反馈")
    return dict(
        instance_id=info["instance_id"],
        frames_revision=state["frames"]["revision"],
        feedback_generation=state.get("feedback_generation"),
        takeover_generation=state.get("takeover_generation"),
        start=m.checked(state["positions"]),
        model="m1-body-envelope-v1",
        motion_authorized=False,
    )


def preview_flange(info, state, xyzr_si):
    """Enumerate end poses only. A selected path still needs its own sweep check."""
    snapshot = _snapshot(info, state)
    candidates = []
    for q in m.flange_solutions(xyzr_si):
        candidates.append(dict(positions=q, **screen(q, q)))
    return dict(snapshot, candidates=candidates)


def preview(info, state, waypoints):
    """Freeze a measured start and return simulation data, never a motion permit."""
    snapshot = _snapshot(info, state)
    if not isinstance(waypoints, list) or not 1 <= len(waypoints) <= MAX_POINTS:
        raise ValueError(f"需要 1–{MAX_POINTS} 个四轴关节点")
    start = snapshot["start"]
    path = [start] + [m.checked(q) for q in waypoints]
    segments = []
    samples = [start]
    for i, (source, target) in enumerate(zip(path, path[1:])):
        result = screen(source, target)
        segment = [
            [a + (b - a) * j / SAMPLES for a, b in zip(source, target)]
            for j in range(1, SAMPLES + 1)
        ]
        segment[-1] = target
        samples.extend(segment)
        result.update(
            index=i + 1,
            end_sample=(i + 1) * SAMPLES,
            near_singularity=min(source[1], target[1]) <= math.radians(1)
            and max(source[1], target[1]) >= -math.radians(1),
        )
        segments.append(result)
    return dict(
        snapshot,
        segments=segments,
        samples=samples,
        step_count=SAMPLES,
        clear=all(item["status"] == "clear" for item in segments),
    )
