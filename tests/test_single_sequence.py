"""Single native TCP geometry: no fake second point, no hidden tool-path change."""

import math

import numpy as np
import pytest
from robot_application_toolkit.motion_sequence import CartesianSegment, CartesianSequence
from scipy.spatial.transform import Rotation

from dobot_control import model as m, wide
from dobot_control.moveit_sequence import native_path


def request(
    *, yaw=0.0, delta=(0, 0, 0.005), offset=(0, 0, 0), via=None, speed=1.0, acceleration=1.0
):
    start = [0.1, 1.0, 0.1, -0.1]
    pose = m.fk(start)
    orientation = (
        Rotation.from_quat(pose["orientation"]) * Rotation.from_euler("z", yaw)
    ).as_quat()
    point = np.asarray(pose["position"]) + Rotation.from_quat(pose["orientation"]).apply(offset)
    goal = CartesianSegment(
        tuple((point + delta).tolist()), tuple(orientation.tolist()), speed, acceleration, via=via
    )
    return CartesianSequence(
        "arm",
        "base_link",
        "flange",
        tuple(m.NAMES),
        tuple(start),
        (goal,),
        target_offset=offset,
        pipeline="dobot_native",
    )


@pytest.mark.parametrize("rate", range(1, 101))
def test_single_rate_and_acceleration_are_not_clamped(rate):
    start, segments, moves = native_path(
        request(speed=rate / 100, acceleration=rate / 100), wide.MODEL_WORKSPACE
    )
    assert len(segments) == len(moves) == 1
    assert moves[0].speed == moves[0].acceleration == rate
    assert moves[0].goal[2] == pytest.approx(start[2] + 0.005)


@pytest.mark.parametrize("delta", [(0, 0, 0), (0, 0, 0.005)])
def test_single_axial_tcp_preserves_rotation_and_translation(delta):
    sequence = request(yaw=math.radians(5), delta=delta, offset=(0, 0, -0.035))
    start, rows, moves = native_path(sequence, wide.MODEL_WORKSPACE)
    assert len(rows) == 1
    assert rows[0]["positions"][3] - start[3] == pytest.approx(math.radians(5))
    assert moves[0].line.samples[0] == tuple(start)


def test_eccentric_tcp_rotation_is_rejected_but_translation_is_supported():
    with pytest.raises(ValueError, match="偏心 TCP"):
        native_path(request(yaw=0.02, offset=(0.01, 0, -0.03)), wide.MODEL_WORKSPACE)
    _, _, moves = native_path(request(offset=(0.01, 0.02, -0.03)), wide.MODEL_WORKSPACE)
    assert len(moves) == 1


def test_single_circular_request_and_no_motion_are_explicit_rejections():
    with pytest.raises(ValueError, match="单段序列只支持"):
        native_path(request(via=(0.2, 0.2, 0.11)), wide.MODEL_WORKSPACE)
    with pytest.raises(ValueError, match="当前到位容差"):
        native_path(request(delta=(0, 0, 0)), wide.MODEL_WORKSPACE)


@pytest.mark.parametrize("samples", [False, True])
def test_single_observation_preserves_actual_values_duplicates_and_missing_samples(samples):
    from contextlib import nullcontext
    from types import SimpleNamespace
    from robot_application_toolkit.sequence_evidence import SequenceEvidence
    from dobot_control.single_sequence import NativePointRun

    sequence = request(speed=0.2, acceleration=0.3)
    _, rows, _ = native_path(sequence, wide.MODEL_WORKSPACE)
    actual = rows[0]["positions"]
    state = dict(
        firmware_motion=dict(id="native"),
        timestamp_ms=10,
        robot_mode=7,
        linear_speed_ratio=50,
        linear_acceleration_ratio=60,
        speed_scaling=75,
    )
    task = dict(
        status="running",
        completed=[
            dict(positions=actual, timestamp_ms=123, joint_velocities=[0.01, -0.02, 0.0, 0.03])
        ],
    )
    evidence = SequenceEvidence()
    evidence.begin(
        "goal",
        joint_names=m.NAMES,
        base_frame="base_link",
        link="flange",
        target_offset=sequence.target_offset,
    )
    robot = SimpleNamespace(
        _lock=nullcontext(),
        _ticket="native",
        state=lambda: state,
        motion=lambda _: task,
        sequence_lease=SimpleNamespace(renew=lambda _: None),
    )
    run = NativePointRun(robot, "native", "goal", evidence, sequence)
    if samples:
        run.poll()
        state.update(timestamp_ms=11, linear_speed_ratio=100, linear_acceleration_ratio=100)
        run.poll()
        run.poll()  # Repeated feedback is not a fault and not another sample.
    state.update(robot_mode=5)
    task.update(status="succeeded")
    run.poll()
    run.poll()
    records = evidence.get("goal")["completed"]
    assert len(records) == 1 and records[0]["timestamp_ms"] == 123
    assert records[0]["joint_velocities"] == task["completed"][0]["joint_velocities"]
    assert records[0]["observed_rates"] == (
        dict(
            source="30004",
            sampling="controller_snapshot",
            samples=2,
            values=dict(speed=[50, 100], acceleration=[60, 100], global_speed=[75]),
        )
        if samples
        else None
    )
