#!/usr/bin/env bash
set -eo pipefail
if [[ $# != 1 || ! -f "$1/ros2/robot_application_toolkit/package.xml" ]]; then
    echo "usage: bash scripts/build.sh PATH_TO_ROBOT_APPLICATION_TOOLKIT" >&2
    exit 2
fi
toolkit="$(realpath "$1")"
cd "$(dirname "$0")/.."
python3 scripts/check_toolkit.py "$toolkit/ros2"
DOBOT_BUILD_ONLY=1 source scripts/env.sh
"${DOBOT_CONTROL_PYTHON:-python3}" -c 'import aiohttp, redis, scipy; from control_msgs.action import FollowJointTrajectory; from moveit_msgs.action import MoveGroupSequence'
colcon build --paths . "$toolkit"/ros2/* --packages-up-to dobot_control
