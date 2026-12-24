"""Synthetic 30004 observations never substitute sent targets for measurements."""

import copy

import pytest

from dobot_control import curved, model, protocol, wide
from dobot_control.curve_feedback import CurveFeedback
from loopback import packet
from test_curved import path


def sample(q, stamp, speed=50, acceleration=50):
    s = protocol.decode(packet(q, 7))
    s.update(
        timestamp_ms=stamp,
        feedback_generation=1,
        takeover_generation=0,
        hand_type=int(q[1] > 0),
        speed_scaling=100,
        linear_speed_ratio=speed,
        linear_acceleration_ratio=acceleration,
    )
    return s


def fixture():
    start, segments = path()
    moves = curved.plan(start, segments, wide.MODEL_WORKSPACE)
    return CurveFeedback(moves, (1, 0)), moves


def test_geometry_progress_and_rates_are_real_samples_including_last_leg():
    feedback, moves = fixture()
    feedback.allow(len(moves))
    stamp = 1000
    for i, move in enumerate(moves):
        for q in move.line.samples[1:]:
            stamp += 8
            feedback.check(sample(q, stamp, move.speed, move.acceleration))
        assert feedback.segment == i
    result = feedback.snapshot()
    assert result["segment"] == 2
    for i, record in enumerate(result["records"]):
        assert record["endpoint"]["within_tolerance"]
        assert record["endpoint"]["positions"] == pytest.approx(moves[i].target)
        rates = record["measured_speeds"]
        assert rates["source"] == "30004" and rates["samples"] > 0
        assert moves[i].speed in rates["speed_l"]
        assert moves[i].acceleration in rates["acc_l"]
        assert rates["override_seen"] == [100]


def test_missing_join_stays_missing_and_duplicate_frames_are_not_samples():
    feedback, moves = fixture()
    feedback.allow(3)
    feedback.check(sample(moves[0].start, 1000))
    before = feedback.snapshot()
    feedback.check(sample(moves[0].start, 1000))
    assert feedback.snapshot() == before
    feedback.check(sample(moves[1].line.samples[len(moves[1].line.samples) // 2], 1008, 60, 50))
    result = feedback.snapshot()
    assert result["segment"] == 1
    assert not result["records"][0]["endpoint"]["within_tolerance"]
    assert result["records"][2]["measured_speeds"] is None


@pytest.mark.parametrize(
    "changes",
    [
        {"feedback_generation": 2},
        {"takeover_generation": 1},
        {"speed_scaling": 15},
        {"tool": 1},
        {"user": 1},
        {"enabled": False},
        {"paused": True},
        {"drag": True},
        {"payload_kg": 0.1},
        {"linear_speed_ratio": 99},
    ],
)
def test_changed_sources_interlocks_and_ratios_are_rejected(changes):
    feedback, moves = fixture()
    feedback.allow(3)
    s = sample(moves[0].start, 1000)
    s.update(changes)
    with pytest.raises(RuntimeError):
        feedback.check(s)


def test_cannot_accept_later_unsent_corridor_or_outside_arc():
    feedback, moves = fixture()
    feedback.allow(1)
    with pytest.raises(RuntimeError, match="corridor"):
        feedback.check(sample(moves[2].target, 1000))
    feedback.allow(3)
    q = model.ik(model.pose(0.26, 0.02, 0.11, 1), moves[0].start)
    with pytest.raises(RuntimeError, match="corridor"):
        feedback.check(sample(q, 1008))


def test_exact_bottom_then_upward_measurement_identifies_overlapping_return():
    feedback, moves = fixture()
    start, segments = path()
    # Continue vertically upwards, then return on the same arch; the bottom
    # is the exact CP=0 point. Only observed reversal can identify the ascent.
    segments += [dict(positions=list(moves[-1].start), speed=25, acceleration=30, cp=0)]
    feedback = CurveFeedback(curved.plan(start, segments, wide.MODEL_WORKSPACE), (1, 0))
    feedback.allow(4)
    stamp = 1000
    for move in feedback.moves[:3]:
        for q in move.line.samples[1:]:
            feedback.check(sample(q, stamp, move.speed, move.acceleration))
            stamp += 8
    for q in feedback.moves[-1].line.samples[1:]:
        s = sample(q, stamp, 25, 30)
        s["velocities"][2] = 0.01
        feedback.check(s)
        stamp += 8
    assert feedback.snapshot()["segment"] == 3
    assert feedback.snapshot()["records"][3]["measured_speeds"]["samples"] > 1


def test_record_snapshot_does_not_alias_the_reader():
    feedback, moves = fixture()
    feedback.allow(3)
    feedback.check(sample(moves[0].start, 1000))
    saved = copy.deepcopy(feedback.snapshot())
    tampered = feedback.snapshot()
    tampered["records"][0]["endpoint"]["positions"][0] += 1
    assert feedback.snapshot() == saved


def test_ros_previous_snapshot_cannot_regress_the_30004_reader():
    feedback, moves = fixture()
    feedback.allow(3)
    earlier = sample(moves[0].start, 1000)
    feedback.check(earlier)
    feedback.check(sample(moves[0].target, 1008, 30, 35))
    saved = feedback.snapshot()
    feedback.check(earlier)
    assert feedback.snapshot() == saved
    earlier["feedback_generation"] = 2
    with pytest.raises(RuntimeError, match="source"):
        feedback.check(earlier)


def test_observed_height_and_endpoint_velocity_use_measurements_only():
    feedback, moves = fixture()
    feedback.allow(3)
    start, end = moves[0].start, moves[0].target
    feedback.check(sample(start, 1000))
    feedback.check(sample(end, 1200, moves[0].speed, moves[0].acceleration))
    record = feedback.snapshot()["records"][0]
    from dobot_control.linear import flange

    a, b = flange(start), flange(end)
    assert record["endpoint"]["velocity_m_s"] == pytest.approx(
        [(y - x) / 0.2 for x, y in zip(a[:3], b[:3])]
    )
    assert record["endpoint"]["velocity_interval_ms"] == 200
    obs = record["observations"]
    assert obs["samples"] == 2 and obs["max_gap_ms"] == 200
    assert obs["max_xyz_m"][2] == max(a[2], b[2])
    assert feedback.snapshot()["records"][2]["observations"] is None


def test_future_overlapping_lift_cannot_skip_an_unobserved_exact_feature():
    start, segments = path()
    moves = curved.plan(start, segments, wide.MODEL_WORKSPACE)
    segments += [dict(positions=list(moves[-1].start), speed=25, acceleration=30, cp=0)]
    feedback = CurveFeedback(curved.plan(start, segments, wide.MODEL_WORKSPACE), (1, 0))
    feedback.allow(4)
    feedback.segment = 1
    # The return line ends at exactly the arc/descent join. It must not win
    # segment identity even if a measurement is closer to its geometry.
    assert feedback._matches(moves[-1].start, ordered=True)[1] < 3
    feedback.segment = 2
    feedback.check(sample(moves[2].line.samples[1], 1000, 25, 30))
    assert feedback.segment == 2
    assert not (feedback.records[2]["endpoint"] or {}).get("within_tolerance")
    assert feedback.records[3]["observations"] is None
    feedback.check(sample(moves[2].target, 1008, 25, 30))
    up = sample(feedback.moves[3].line.samples[1], 1016, 25, 30)
    up["velocities"][2] = 0.01
    feedback.check(up)
    assert feedback.segment == 3
