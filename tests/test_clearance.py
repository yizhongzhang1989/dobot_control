"""Nominal collision screening is independent of any live device or command port."""

import math

import pytest

from dobot_control import clearance as c, model as m


def q(a, b, z=150, r=0):
    return m.si([a, b, z, r])


def test_flange_branches_and_wrist_turns_are_distinct_absolute_poses():
    target = m.xyzr(m.fk(q(-30, 60, r=-30)))
    solutions = m.flange_solutions(target)
    assert {tuple(round(x) for x in m.native(v)) for v in solutions} == {
        (-30, 60, 150, -30),
        (-30, 60, 150, 330),
        (30, -60, 150, 30),
        (30, -60, 150, -330),
    }
    for pose in solutions:
        x, y, z, r = m.xyzr(m.fk(pose))
        assert [x, y, z, m.wrap(r - target[3])] == pytest.approx([*target[:3], 0])
    # At full extension both elbows coincide, but -360, 0 and +360 are distinct.
    for a in (-85, 10, 85):
        target = m.xyzr(m.fk(q(a, 0, 245)))
        solutions = m.flange_solutions(target)
        assert [v[3] for v in solutions] == pytest.approx([-math.tau, 0, math.tau])
        assert all(v[1] == 0 for v in solutions)


def test_flange_review_exposes_other_branch_without_changing_local_planner():
    for pose, seed in [(q(80, 80, r=10), q(0, -15)), (q(10, 45, r=-350), q(10, 45, r=355))]:
        target = m.fk(pose)
        with pytest.raises(ValueError):
            m.ik(target, seed)
        assert any(m.near(v, pose) for v in m.flange_solutions(m.xyzr(target)))
    for bad in [[0.401, 0, 0.1, 0], [0, 0, 0.1, 0], [0.3, 0, 0.246, 0], [0.4, 0, 0.1, math.nan]]:
        with pytest.raises(ValueError):
            m.flange_solutions(bad)


def test_individually_legal_joints_may_fold_into_mast():
    safe = q(65, 125)
    risk = q(82, 125)
    assert c.screen(safe, safe)["status"] == "clear"
    assert c.screen(safe, risk)["pair"] == "forearm_mast"
    with pytest.raises(ValueError, match="自碰撞"):
        c.require_clear(safe, risk)
    c.require_clear(q(-65, -125), q(-60, -125))


def test_two_safe_endpoints_do_not_prove_the_sweep():
    start, end = q(85, 0), q(0, 130)
    for pose in (start, end):
        c.require_clear(pose, pose)
    assert c.clearance(start[0], end[1], 0.15)[0] < 0
    for a, b in [(start, end), (end, start)]:
        with pytest.raises(ValueError, match="自碰撞"):
            c.require_clear(a, b)


def test_singularity_is_a_warning_without_changing_measured_pose():
    start = q(0, 60)
    info = dict(model="Dobot M1 Pro", backend="hardware", joint_names=m.NAMES, instance_id="rig")
    state = dict(
        info,
        connected=True,
        mode="idle",
        feedback_age=0.05,
        positions=start.copy(),
        frames={"revision": 1},
    )
    plan = c.preview(info, state, [q(0, -60), q(0, -60, 190, 220)])
    assert plan["clear"] and not plan["motion_authorized"]
    assert [item["near_singularity"] for item in plan["segments"]] == [True, False]
    assert plan["samples"][0] == state["positions"] == start
    assert plan["samples"][-1] == q(0, -60, 190, 220)
    for bad in [
        dict(feedback_age=0.21),
        dict(instance_id="other"),
        dict(stop_unconfirmed=True),
        dict(motion={"id": "abc"}),
    ]:
        with pytest.raises(RuntimeError):
            c.preview(info, dict(state, **bad), [q(0, 30)])
    for invalid in [[], [q(0, 30)] * 33, [[math.nan, 0, 0.1, 0]], [q(86, 0)]]:
        with pytest.raises(ValueError):
            c.preview(info, state, invalid)
