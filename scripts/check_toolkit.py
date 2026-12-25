"""Fail before building when a toolkit checkout lacks the ROS adapter contract."""

from pathlib import Path
import sys


def check(root):
    package = root / "robot_application_toolkit/robot_application_toolkit"
    required = [
        root / name / "package.xml"
        for name in (
            "robot_runtime_common",
            "robot_status_redis",
            "robot_application_interfaces",
            "robot_python_hardware",
        )
    ]
    required.extend(
        package / (name + ".py")
        for name in (
            "cartesian_preview",
            "configuration_parameters",
            "control_transport",
            "control_lease",
            "motion_planning",
            "motion_sequence",
            "moveit_client",
            "moveit_process",
            "moveit_server",
            "sequence_errors",
            "sequence_evidence",
            "ros2_control",
            "ros_control",
            "ros_parameters",
            "ros_state",
            "tcp_configuration",
            "scara_geometry",
            "scara_calibration",
        )
    )
    missing = [str(p.relative_to(root)) for p in required if not p.is_file()]
    if missing:
        raise SystemExit(
            "Incompatible toolkit checkout; ROS parameters, TCP and MoveIt sequences are required. Missing: "
            + ", ".join(missing)
        )
    if "class RosControlUnavailable(" not in (package / "ros_state.py").read_text():
        raise SystemExit(
            "Update robot_application_toolkit: ROS discovery error support is required"
        )
    for module in ("control_transport", "configuration_parameters"):
        if "shared_commands" not in (package / f"{module}.py").read_text():
            raise SystemExit("Update robot_application_toolkit: shared M1 commands are required")
    plugin = root / "robot_python_hardware/src/system.cpp"
    source = plugin.read_text() if plugin.is_file() else ""
    for capability in ("verified_stop_recovery", "passive_observer"):
        if capability not in source:
            raise SystemExit(f"Update robot_python_hardware: {capability} support is required")


if __name__ == "__main__":
    check(Path(sys.argv[1]))
