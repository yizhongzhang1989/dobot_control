"""Native curved-path geometry and wire encoding, with no hardware connections."""

import copy

import pytest

from dobot_control import curved, model, protocol, wide


def path():
    seed = [0.1, 1, 0.10, -0.1]

    def q(x, z):
        return model.ik(model.pose(x, 0.02, z, 1), seed)

    start = q(0.25, 0.10)
    return start, [
        dict(positions=q(0.25, 0.11), speed=30, acceleration=35, cp=100),
        dict(positions=q(0.27, 0.11), via=q(0.26, 0.12), speed=60, acceleration=50, cp=100),
        dict(positions=q(0.27, 0.10), speed=25, acceleration=30, cp=0),
    ]


def test_native_arc_preserves_yaw_branch_envelope_and_tangent_joins():
    start, segments = path()
    moves = curved.plan(start, segments, wide.MODEL_WORKSPACE)
    assert len(moves) == 3
    arc = moves[1].line
    assert arc.upper[2] == pytest.approx(0.12)
    assert arc.lower[2] == pytest.approx(0.11)
    assert arc.circle.point(0.5) == pytest.approx([0.26, 0.02, 0.12])
    for q in arc.samples:
        arc.check(q)
    command = moves[1].command()
    assert command.startswith("Arc(260.000000,20.000000,120.000000,")
    assert command.endswith("User=0,Tool=0,SpeedL=60,AccL=50,CP=100)")
    assert moves[-1].command().endswith("CP=0)")
    assert protocol.linear_command([0.1, 0.2, 0.3, 0], 1, 1).endswith("CP=0)")


def test_endpoints_inside_are_insufficient_when_crest_leaves_workspace():
    start, segments = path()
    cell = list(wide.MODEL_LIMITS)
    cell[2] = (0.005, 0.115)
    with pytest.raises(ValueError, match="workspace"):
        curved.plan(start, segments, wide.Workspace("test", (tuple(cell),)))


def test_round_trip_covers_all_primitives_and_rates():
    start, segments = path()
    assert curved.unpack(curved.pack(start, segments)) == (start, segments)
    for rate in (1, 50, 60, 100):
        changed = copy.deepcopy(segments)
        for row in changed:
            row.update(speed=rate, acceleration=rate)
        moves = curved.plan(start, changed, wide.MODEL_WORKSPACE)
        assert all(f"SpeedL={rate},AccL={rate}" in m.command() for m in moves)


@pytest.mark.parametrize(
    "key,value", [("speed", 0), ("speed", 101), ("acceleration", True), ("cp", 50), ("cp", 100.0)]
)
def test_invalid_command_settings_rejected(key, value):
    start, segments = path()
    segments[1][key] = value
    with pytest.raises(ValueError):
        curved.plan(start, segments, wide.MODEL_WORKSPACE)


def test_wrong_tangent_and_final_blend_rejected():
    start, segments = path()
    del segments[1]["via"]
    with pytest.raises(ValueError, match="tangent"):
        curved.plan(start, segments, wide.MODEL_WORKSPACE)
    start, segments = path()
    segments[-1]["cp"] = 100
    with pytest.raises(ValueError, match="exact stop"):
        curved.plan(start, segments, wide.MODEL_WORKSPACE)


def test_wrong_yaw_and_unexpected_via_rejected():
    start, segments = path()
    segments[1]["via"][3] += 0.1
    with pytest.raises(ValueError, match="yaw"):
        curved.plan(start, segments, wide.MODEL_WORKSPACE)
    start, segments = path()
    data = curved.pack(start, segments)
    data[12] = 1
    with pytest.raises(ValueError, match="hide"):
        curved.unpack(data)


def test_arc_feedback_outside_curve_rejected():
    start, segments = path()
    arc = curved.plan(start, segments, wide.MODEL_WORKSPACE)[1].line
    q = model.ik(model.pose(0.26, 0.02, 0.11, 1), start)
    with pytest.raises(RuntimeError, match="圆弧"):
        arc.check(q)
