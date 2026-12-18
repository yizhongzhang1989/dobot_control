"""DDS fixture subprocess. The only supported firmware address is loopback."""

import argparse
import os

from launch import LaunchDescription, LaunchService
from launch.actions import ExecuteProcess

from dobot_control.admission import CANCEL_ENV, KEY_ENV
from dobot_control.ros2_launch import manager_actions


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("namespace")
    parser.add_argument("backend", choices=("sim", "hardware"))
    parser.add_argument("controllers")
    parser.add_argument("python")
    for option in ("app", "wide", "point", "jog"):
        parser.add_argument("--" + option, action="store_true")
    args = parser.parse_args()
    if os.getenv("ROBOT_TEST_ROS") != "1" or os.getenv("ROS_LOCALHOST_ONLY") != "1":
        parser.error("an isolated ROS test environment is required")
    env = {k: os.environ[k] for k in (KEY_ENV, CANCEL_ENV)} if KEY_ENV in os.environ else {}
    host = "127.0.0.1"
    nodes = manager_actions(
        args.namespace,
        args.backend,
        host,
        bool(env),
        args.python,
        controllers=args.controllers,
        session_env=env,
        wide_motion=args.wide,
        point_motion=args.point,
        native_jog=args.jog,
    )
    if args.app:
        if args.backend != "hardware" or not env:
            parser.error("the test application requires a paired loopback driver")
        nodes.append(
            ExecuteProcess(
                cmd=[
                    args.python,
                    "-m",
                    "dobot_control.runtime",
                    "--namespace",
                    args.namespace,
                    "--backend",
                    args.backend,
                    "--host",
                    host,
                    "--allow-motion",
                ],
                additional_env=env,
                output="screen",
            )
        )
    service = LaunchService(argv=[], noninteractive=True)
    service.include_launch_description(LaunchDescription(nodes))
    return service.run()


if __name__ == "__main__":
    raise SystemExit(main())
