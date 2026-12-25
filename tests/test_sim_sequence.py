"""The timed sequence provider is simulation only, including its planning references."""

from types import SimpleNamespace

import pytest
from robot_application_toolkit.sequence_capabilities import validate_profile

from dobot_control.sim_sequence import SimSequenceProvider
from test_controller import controller  # noqa: F401


def test_timed_provider_cannot_be_constructed_for_hardware():
    with pytest.raises(ValueError, match="simulation-only"):
        SimSequenceProvider(SimpleNamespace(hardware=True, backend="hardware"))


def test_simulation_profile_declares_configured_rates_and_no_firmware_samples(controller):  # noqa: F811
    provider = SimSequenceProvider(controller)
    profile = validate_profile(provider.profile(), 4)
    assert profile["max_items"] == 1 and profile["single_item_planners"] == ["LIN", "CIRC"]
    assert profile["observation"]["source"] == "ros2_control.simulated_state"
    assert profile["observation"]["rates"] == []
    assert profile["execution"]["controller"] == "follow_joint_trajectory"
    assert (
        profile["rate_basis"]["joint_acceleration"]
        == controller.parameters.values["motion.joint_acceleration_limits"]
    )
