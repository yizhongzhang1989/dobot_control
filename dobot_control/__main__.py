"""Headless station entry and standalone simulator, both using ros2_control."""

import argparse
import ipaddress
import os
import re
import sys


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--port", type=int)
    parser.add_argument("--ros", action="store_true")
    parser.add_argument("--ros-namespace", default="/dobot")
    parser.add_argument("--backend", choices=("sim", "hardware"), default="sim")
    parser.add_argument("--host", type=ipaddress.IPv4Address, default="192.168.1.6")
    parser.add_argument("--tcp-config-json")
    args = parser.parse_args(argv)
    if args.ros and args.port is not None:
        parser.error("start dobot_dashboard separately for ROS")
    if not args.ros and args.backend != "sim":
        parser.error("hardware requires --ros")
    if not re.fullmatch(r"(?:/[A-Za-z_][A-Za-z_0-9]*)+", args.ros_namespace):
        parser.error("use an absolute non-root ROS namespace")
    if args.port is not None and not 1 <= args.port <= 65535:
        parser.error("port must be in 1..65535")
    # The station owns the process, interpreter, domain and namespace. Its
    # hardware path deliberately has no write opt-in or extra ROS arguments.
    command = [
        "ros2",
        "launch",
        "dobot_control",
        "control.launch.py",
        f"namespace:={args.ros_namespace}",
        f"backend:={args.backend}",
        f"host:={args.host}",
        "allow_motion:=false",
        f"python:={sys.executable}",
    ]
    if not args.ros:
        command.append(f"dashboard_port:={args.port or 8096}")
    if args.tcp_config_json:
        from .frames import FrameModel

        FrameModel.from_startup(args.tcp_config_json)
        command.append("tcp_config_json:=" + args.tcp_config_json)
    os.execvp("ros2", command)


if __name__ == "__main__":
    main()
