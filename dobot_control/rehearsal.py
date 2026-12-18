"""Read-only joint interpolation and inverse kinematics for visualization."""

import math

from . import model as m

MAX_POINTS = 32
SAMPLES = 32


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
        start=m.measured(m.start_positions(state)),
        model="m1-joint-preview-v1",
        collision_checked=False,
        motion_authorized=False,
    )


def preview_flange(info, state, xyzr_si):
    """Enumerate kinematic solutions without a motion or collision verdict."""
    snapshot = _snapshot(info, state)
    candidates = [dict(positions=q) for q in m.flange_solutions(xyzr_si)]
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
        segment = [
            [a + (b - a) * j / SAMPLES for a, b in zip(source, target)]
            for j in range(1, SAMPLES + 1)
        ]
        segment[-1] = target
        samples.extend(segment)
        result = dict(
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
    )
