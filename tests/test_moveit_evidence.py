"""Keep exact stops distinct from measured tangent joins in standard evidence."""

from contextlib import nullcontext
from types import SimpleNamespace

import pytest
from robot_application_toolkit.sequence_evidence import SequenceEvidence

from dobot_control import model as m
from dobot_control.moveit_sequence import NativeSequenceProvider, NativeSequenceRun


def test_native_contract_does_not_claim_timed_execution_or_pilz():
    from robot_application_toolkit.sequence_capabilities import describe_profile, validate_profile

    profile = NativeSequenceProvider(
        SimpleNamespace(
            _curve_max_segments=1024,
            _curves_supported=True,
            point_allowed=True,
            linear_acceleration=True,
        )
    ).profile()
    validate_profile(profile, 4)
    assert profile["execution"]["controller"] == "native_command_queue"
    assert profile["planned_trajectory_timing"] == "untimed_geometry"
    assert "Pilz" not in describe_profile(profile)["implementation"]
    assert profile["min_items"] == 1 and profile["single_item_planners"] == ["LIN"]
    assert "支持单段 LIN" in describe_profile(profile)["capacity"]


def test_point_only_firmware_advertises_one_lin_without_curve_capability():
    from robot_application_toolkit.sequence_capabilities import validate_profile

    provider = NativeSequenceProvider(
        SimpleNamespace(
            _curve_max_segments=0,
            _curves_supported=False,
            point_allowed=True,
            linear_acceleration=True,
        )
    )
    profile = validate_profile(provider.profile(), 4)
    assert profile["min_items"] == profile["max_items"] == 1
    assert profile["planners"] == ["LIN"] and profile["blending"] == "none"


def test_native_rates_normalize_observations_without_losing_mixed_values():
    from copy import deepcopy

    from dobot_control.moveit_sequence import normalized_rates

    raw = dict(source="30004", samples=31, speed_l=[50, 100], acc_l=[50], override_seen=[100.0])
    original = deepcopy(raw)
    assert normalized_rates(raw) == dict(
        source="30004",
        samples=31,
        values=dict(speed=[50, 100], acceleration=[50], global_speed=[100.0]),
    )
    assert raw == original
    assert normalized_rates(dict(raw, source="command")) is None
    assert normalized_rates(dict(raw, samples=0)) is None
    assert normalized_rates(dict(raw, speed_l=[True]))["values"].get("speed") is None


def test_command_limit_error_identifies_joint_value_and_unchanged_bounds():
    with pytest.raises(ValueError, match=r"J1=86\.0000°.*\[-85\.0000, 85\.0000\]°"):
        m.checked([86 * m.SCALE[0], 0, 0.1, 0])


def test_disconnected_admission_rejects_before_joint_comparison_or_lease():
    robot = SimpleNamespace(
        _curves_supported=True,
        _lock=nullcontext(),
        state=lambda: dict(
            positions=[], connected=False, stop_unconfirmed=False, recovery_required=False
        ),
    )
    provider = NativeSequenceProvider(robot)
    with pytest.raises(RuntimeError, match="反馈已断开"):
        with provider.execution(SimpleNamespace(), "goal", lambda: None):
            pytest.fail("Disconnected admission must not reach the motion context")
    assert provider.evidence.get("goal") is None


@pytest.mark.parametrize("blend", [False, True])
@pytest.mark.parametrize("offset", [0.000314, 0.004, None])
def test_tangent_measurement_does_not_require_exact_stop_or_invent_an_endpoint(blend, offset):
    target = [0.1, 1.0, 0.10, -0.1]
    actual = [*target[:2], target[2] + (offset or 0), target[3]]
    record = dict(
        segment=0,
        positions=actual if offset is not None else None,
        endpoint_observed=False,
        distance_m=offset,
        timestamp_ms=1000,
    )
    sequence = SimpleNamespace(
        target_offset=[0, 0, -0.03],
        segments=[SimpleNamespace(blend_radius=0.001 if blend else 0.0)],
    )
    robot = SimpleNamespace(
        sequence_lease=SimpleNamespace(renew=lambda _: None),
        _pulse_lines=lambda _: dict(completed=[record], status="succeeded"),
    )
    evidence = SequenceEvidence()
    evidence.begin(
        "goal",
        joint_names=m.NAMES,
        base_frame="base_link",
        link="flange",
        target_offset=sequence.target_offset,
    )
    run = NativeSequenceRun(robot, "native", "goal", evidence, sequence, [dict(positions=target)])
    assert run.poll() == "succeeded"
    observed = evidence.get("goal")["completed"][0]
    assert observed["endpoint_observed"] is (blend and offset == 0.000314)
    assert observed["endpoint_kind"] == ("tangent_join" if blend else "exact_stop")
    assert observed["native_endpoint_within_tolerance"] is False
    assert record["endpoint_observed"] is False  # Native feedback is unchanged.
    if offset is not None:
        assert observed["constrained_pose"]["position"][2] == pytest.approx(actual[2] - 0.03)
        assert observed["positions"] == actual
    else:
        assert "constrained_pose" not in observed
