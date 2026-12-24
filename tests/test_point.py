"""Kinematics, independent-axis path bounds and calibrated TCP endpoints."""

from pathlib import Path
import struct
from xml.etree import ElementTree as ET

import pytest

from dobot_control import model as m, point, wide
from dobot_control.frames import FrameModel
from dobot_control.ros2_launch import robot_description


def test_full_path_tickets_bind_all_rates_and_do_not_collide(paired_env):
    from dobot_control import admission, line_path

    start = m.si([-25, 70, 150, 5])
    goal = start.copy()
    goal[2] -= 0.01
    key = admission.load_key()
    all_path = set(admission.PATH_START) | set(admission.PATH_NEXT)
    assert len(all_path) == 300
    assert not set(admission.PATH_START).intersection(admission.PATH_NEXT)
    other = (
        set(admission.SINGLE_LINEAR) | set(admission.JOG) | {admission.UPDATE, admission.RELEASE}
    )
    for op in admission._MOVE_CODES.values():
        for acc in range(1, 101):
            tag = acc + admission.LINEAR_ACC_TAG if op in admission.SINGLE_LINEAR else acc
            other.add(op + admission.ACC_STRIDE * tag)
    assert not all_path.intersection(other)
    for speed in range(1, 101):
        move = line_path.leg(start, goal, speed, wide.MODEL_WORKSPACE)
        assert f"SpeedL={speed}," in move.command()
        for op in [
            admission._PATH_START_CODES[speed],
            admission._PATH_NEXT_CODES[speed, False],
            admission._PATH_NEXT_CODES[speed, True],
        ]:
            _, changes = admission._signed_parameters(key, 42, op, goal)
            decoded, _, _, q, _, acc_j, acc_l = admission.verify(changes, key, 42)
            assert decoded == op and q == goal and acc_j is acc_l is None
            changes[admission.TICKET][0] += 1
            with pytest.raises(RuntimeError, match="authorization"):
                admission.verify(changes, key, 42)
    for bad in (0, 101, True, 50.0):
        with pytest.raises(ValueError):
            line_path.leg(start, goal, bad, wide.MODEL_WORKSPACE)


def test_path_acceleration_tickets_bind_independent_pairs(paired_env):
    from dobot_control import admission, line_path

    key = admission.load_key()
    q = m.si([-25, 70, 150, 5])
    goal = q.copy()
    goal[2] -= 0.01
    encoded = set()
    for speed in range(1, 101):
        for acc in range(1, 101):
            for op in (
                admission._PATH_START_CODES[speed],
                admission._PATH_NEXT_CODES[speed, False],
                admission._PATH_NEXT_CODES[speed, True],
            ):
                code = admission.path_rates(op, acc)
                assert code not in encoded
                encoded.add(code)
                _, changes = admission._signed_parameters(key, 42, code, goal)
                decoded, _, _, target, _, acc_j, acc_l = admission.verify(changes, key, 42)
                assert (decoded, target, acc_j, acc_l) == (op, goal, None, acc)
    assert len(encoded) == 30000 and min(encoded) >= admission.PATH_ACC_BASE
    for acc in (1, 35, 100):
        move = line_path.leg(q, goal, 70, wide.MODEL_WORKSPACE, acc_l=acc)
        assert f"SpeedL=70,AccL={acc}," in move.command()
    for bad in (0, 101, True, 50.0):
        with pytest.raises(ValueError):
            admission.path_rates(admission._PATH_START_CODES[50], bad)
        with pytest.raises(ValueError):
            line_path.leg(q, goal, 70, wide.MODEL_WORKSPACE, acc_l=bad)
    for code in (
        admission.PATH_ACC_BASE - 1,
        admission.PATH_ACC_BASE + 30000,
        admission.PATH_ACC_BASE + 0.5,
    ):
        _, changes = admission._signed_parameters(key, 42, code, goal)
        with pytest.raises(RuntimeError, match="authorization"):
            admission.verify(changes, key, 42)
    _, changes = admission._signed_parameters(key, 42, admission.PATH_ACC_BASE, goal)
    changes[admission.TICKET][0] += 100  # AccL tampering keeps the same speed and endpoint.
    with pytest.raises(RuntimeError, match="authorization"):
        admission.verify(changes, key, 42)


def test_official_visuals_preserve_controller_kinematics():
    xml = ET.fromstring(robot_description())
    meshes = xml.findall("link/visual/geometry/mesh")
    assert len(meshes) == 5
    counts = []
    for item in meshes:
        url = item.get("filename")
        assert url.startswith("package://dobot_control/meshes/")
        data = (
            Path(__file__).parents[1] / "dobot_control/assets/model/meshes" / Path(url).name
        ).read_bytes()
        count = struct.unpack_from("<I", data, 80)[0]
        assert len(data) == 84 + count * 50
        counts.append(count)
    assert counts == [25346, 5524, 10564, 6718, 446]
    assert [j.get("name") for j in xml.findall("joint")] == ["joint3", "joint1", "joint2", "joint4"]
    for name in ["joint2", "joint4"]:
        assert xml.find(f"joint[@name='{name}']/origin").get("xyz") == "0.2 0 0"


def test_tcp_reference_and_tool_preserve_elbow_and_absolute_wrist():
    model = FrameModel(reference=m.pose(0.03, 0.02, 0.01, 0.4))
    model.commit_frames(*model.validate_frames(tool=m.pose(0.015, -0.005, 0.02, 0.15), revision=0))
    initial = m.si([-37, 90, 135, 295])
    goal = m.si([-25, 80, 150, 300])
    tcp = model.fk(goal)
    assert point.target_for(model, initial, pose=tcp) == pytest.approx(goal)
    x, y, z, r = m.xyzr(tcp)
    from math import cos, sin

    local = m.pose(
        (x - 0.03) * cos(0.4) + (y - 0.02) * sin(0.4),
        -(x - 0.03) * sin(0.4) + (y - 0.02) * cos(0.4),
        z - 0.01,
        r - 0.4,
    )
    assert point.target_for(model, initial, pose=local, frame="reference") == pytest.approx(goal)
    with pytest.raises(ValueError):
        point.target_for(model, initial, pose=m.pose(0.5, 0, 0.12, 0))


@pytest.mark.parametrize("axis", range(4))
@pytest.mark.parametrize("side", (0, 1))
def test_limit_noise_only_applies_to_feedback(axis, side):
    edge = m.si([0, 45, 100, 0])
    edge[axis] = m.BOUNDS[axis][side]
    delta = m.TOL[axis] * (1 if side else -1)
    raw = edge.copy()
    raw[axis] += 0.5 * delta
    assert m.measured(raw) == edge
    assert raw != edge
    with pytest.raises(ValueError, match="command envelope"):
        m.checked(raw)
    raw[axis] += delta
    with pytest.raises(ValueError, match=f"J{axis + 1} 反馈位置"):
        m.measured(raw)


def test_full_model_workspace_and_direct_low_moves():
    area = point.workspace_for(None, None, True)
    limits = point.limits(area)
    assert m.native(limits["lower"]) == pytest.approx([-85, -130, 5, -360])
    assert m.native(limits["upper"]) == pytest.approx([85, 130, 245, 360])
    start = m.si([-60, 80, 100, -160])
    goal = m.si([60, 20, 90, 160])
    for a, b in [(start, goal), (goal, start), (start, m.si([82, 20, 100, 0]))]:
        target = point.plan(a, b, area, 100)
        assert target.goal == tuple(b) and target.speed == 100
    for straight in (False, True):
        a, b = m.si([79, 35, 60, 340]), m.si([80, 35, 58, 341])
        requested = 5 if straight else 10
        target = point.plan(a, b, area, requested, straight=straight)
        assert target.goal == tuple(b) and bool(target.line) == straight
        assert target.speed == requested
    assert point.plan(b, a, area, 100, straight=True).speed == 100
    assert point.plan(a, b, area, 100, straight=True).speed == 100
    for v in [-1, 0, True, 101, 1.5]:
        with pytest.raises(ValueError):
            point.plan(start, goal, area, v)
    for bad in ([86, 20, 100, 0], [0, 131, 100, 0], [0, 20, 246, 0], [0, 20, 100, -361]):
        with pytest.raises(ValueError):
            point.plan(start, m.si(bad), area, 10)


def test_reject_incompatible_workspace_and_disabled_configuration():
    with pytest.raises(ValueError):
        robot_description(backend="hardware", point_motion=True)
    a = m.si([-10, 40, 150, 0])
    b = m.si([10, 40, 150, 0])
    cells = tuple(
        tuple(zip(m.si([lo, 0, 80, -90]), m.si([hi, 100, 200, 90])))
        for lo, hi in [(-15, -3), (3, 15)]
    )
    with pytest.raises(ValueError):
        point.plan(a, b, wide.Workspace("separated", cells), 10)
    # The controller checks kinematics; it does not classify a link sweep.
    full = wide.Workspace("full", (tuple(row[:2] for row in m.BOUNDS),))
    goal = m.si([85, 130, 150, 0])
    assert point.plan(m.si([60, 120, 150, 0]), goal, full, 10).goal == tuple(goal)


def test_upper_layer_can_define_its_own_low_cell():
    area = wide.Workspace(
        "fixture", (tuple(zip(m.si([-50, 20, 30, -90]), m.si([50, 110, 120, 90]))),)
    )
    a, b = m.si([-30, 70, 50, 0]), m.si([-25, 70, 45, 0])
    assert point.plan(a, b, area, 10).goal == tuple(b)
    with pytest.raises(ValueError, match="工作区"):
        point.plan(a, m.si([-25, 70, 121, 0]), area, 10)


def test_line_checks_interior_bend_and_tracks_a_straight_tcp_not_a_joint_chord():
    area = point.workspace_for(None, None, True)
    start = m.si([-65, 60, 150, 5])
    end = m.si([35, 60, 180, -95])
    leg = point.plan(start, end, area, 10, straight=True)
    line = leg.line
    assert line.upper[1] > 110 * m.SCALE[1]
    for q in line.samples:
        line.check(q)
        x, y, z, r = m.xyzr(m.fk(q))
        t = (z - start[2]) / (end[2] - start[2])
        assert [x, y, z, r] == pytest.approx(
            [a + t * (b - a) for a, b in zip(line.start, line.end)]
        )
    with pytest.raises(RuntimeError, match="偏离"):
        line.check([(a + b) / 2 for a, b in zip(start, end)])
    beyond_old_range = m.si([42, 60, 180, -102])
    assert (
        point.plan(start, beyond_old_range, area, 10, straight=True).line.upper[1]
        > 115 * m.SCALE[1]
    )
    restricted = list(wide.MODEL_LIMITS)
    restricted[1] = (-115 * m.SCALE[1], 115 * m.SCALE[1])
    with pytest.raises(ValueError, match="中途"):
        point.plan(
            start,
            beyond_old_range,
            wide.Workspace("fixture", (tuple(restricted),)),
            10,
            straight=True,
        )
    with pytest.raises(ValueError, match="奇异"):
        point.plan(start, m.si([0, 1, 150, 0]), area, 10, straight=True)


def test_rapid_does_not_turn_speed_or_distance_into_midway_stops():
    area = point.workspace_for(None, None, True)
    start, end = m.si([22, -70, 140, 27]), m.si([-34, 86, 140, 10])
    for speed in (1, 10, 20):
        leg = point.plan(start, end, area, speed)
        assert leg.goal == tuple(end) and leg.line is None
    assert point.timeout(start, end, 1) > 80
    with pytest.raises(ValueError, match="单步"):
        point.plan(start, end, area, 10, scale=0.5)


def test_acceleration_is_per_joint_target_not_a_tcp_override():
    start = m.si([20, 60, 120, 0])
    end = m.si([20, 60, 100, 0])
    area = point.workspace_for(None, None, True)
    for acc in [1, 32, 100]:
        assert point.plan(start, end, area, 50, acc_j=acc).acceleration == acc
    assert point.plan(start, end, area, 50).acceleration == 3
    assert point.plan(end, start, area, 50).acceleration == 5
    with pytest.raises(ValueError, match="AccJ"):
        point.plan(start, end, area, 5, straight=True, acc_j=10)


@pytest.mark.parametrize("sign, hand", [(1, 1), (-1, 0)])
def test_wrong_firmware_hand_is_rejected_before_motion(monkeypatch, sign, hand):
    from dobot_control import protocol, linear

    start = m.si([-25 * sign, 70 * sign, 150, 5])
    goal = m.si([-24 * sign, 68 * sign, 155, 6])
    area = point.workspace_for(None, None, True)
    line = linear.plan(start, goal, area)
    move = wide.WideMove(0, tuple(start), tuple(goal), tuple(start), 2, 5, area, line)
    seen = []

    def wrong(host, port, command, **kwargs):
        seen.append(command)
        return "44,-68,155,74" if sign == 1 else "-44,68,155,-62"

    monkeypatch.setattr(protocol, "request", wrong)
    with pytest.raises(RuntimeError, match="逆解"):
        protocol.verify_line("127.0.0.1", move, send_before=1, guard=lambda: None)
    assert seen[:2] == [f"SetArmOrientation({hand})", "Sync()"]
    assert len(seen) == 3 and seen[-1].startswith("InverseSolution(")


def test_separate_tcp_ratios_require_exact_direction_and_type():
    a, b = [0.1, 0.6, 0.12, 0.2], [0.1, 0.6, 0.10, 0.2]
    area = point.workspace_for(None, None, True)
    for start, goal, speed, acc in [
        (a, b, 5, 3),
        (b, a, 12, 5),
        (a, [0.14, 0.6, 0.12, 0.16], 20, 5),
    ]:
        default = point.plan(start, goal, area, speed, straight=True)
        assert (default.speed, default.acceleration) == (speed, acc)
        for value in (1, acc, 30, 100):
            manual = point.plan(start, goal, area, speed, straight=True, acc_l=value)
            assert manual.acceleration == value and manual.acc_j is None
        for value in (0, True, 1.0, 101, "1"):
            with pytest.raises(ValueError, match="AccL"):
                point.plan(start, goal, area, speed, straight=True, acc_l=value)
        with pytest.raises(ValueError, match="未自动降速"):
            point.plan(start, goal, area, 101, straight=True)
    with pytest.raises(ValueError, match="AccL"):
        point.plan(a, b, area, 20, acc_l=2)


@pytest.mark.parametrize("axis", range(4))
@pytest.mark.parametrize("sign", [-1, 1])
def test_full_tcp_range_preserves_requested_ratios_and_signed_identity(paired_env, axis, sign):
    from dobot_control import admission

    start = m.si([-25, 70, 150, 5])
    xyzr = list(m.xyzr(m.fk(start)))
    xyzr[axis] += sign * (0.01 if axis < 3 else 0.05)
    goal = m.ik(m.pose(*xyzr), start)
    area = point.workspace_for(None, None, True)
    key = admission.load_key()
    for speed in range(1, 101):
        acc = 101 - speed  # independent control, including both extremes
        target = point.plan(start, goal, area, speed, straight=True, acc_l=acc)
        assert (target.speed, target.acceleration) == (speed, acc)
        operation = admission._MOVE_CODES[(0, speed, True)]
        encoded = operation + (admission.LINEAR_ACC_TAG + acc) * admission.ACC_STRIDE
        _, changes = admission._signed_parameters(key, 42, encoded, target.goal)
        op, _, _, actual, _, acc_j, acc_l = admission.verify(changes, key, 42)
        assert admission.LINEAR[op] == (0, speed)
        assert actual == list(target.goal) and acc_j is None and acc_l == acc
        changes[admission.TICKET][0] += admission.ACC_STRIDE
        with pytest.raises(RuntimeError, match="authorization"):
            admission.verify(changes, key, 42)
    limits = point.limits(area, linear_acceleration=True)
    assert limits["max_linear_speed"] == limits["max_linear_acceleration"] == 100
    assert all(
        v["max_speed_l"] == v["max_acc_l"] == 100 for v in limits["linear_directions"].values()
    )
    assert not set(admission.SINGLE_LINEAR).intersection(
        set(admission.JOG)
        | set(admission.PATH_START)
        | set(admission.PATH_NEXT)
        | {admission.UPDATE, admission.RELEASE}
    )
