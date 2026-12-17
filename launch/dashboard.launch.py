"""Connect to an existing ROS controller without owning it."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration

from dobot_control.ros2_launch import _default_python


def start(context):
    def option(name):
        return LaunchConfiguration(name).perform(context)

    port = option("dashboard_port")
    if not port.isdecimal() or not 1 <= int(port) <= 65535:
        raise ValueError("dashboard_port must be a valid nonzero port")
    command = [
        option("python"),
        "-m",
        "dobot_control.web",
        "--namespace",
        option("namespace"),
        "--port",
        port,
    ]
    if option("allow_motion") == "true":
        command.append("--allow-motion")
    return [ExecuteProcess(cmd=command, output="screen")]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("namespace", default_value="/dobot"),
            DeclareLaunchArgument("dashboard_port", default_value="8096"),
            DeclareLaunchArgument("allow_motion", default_value="false", choices=["true", "false"]),
            DeclareLaunchArgument("python", default_value=_default_python()),
            OpaqueFunction(function=start),
        ]
    )
