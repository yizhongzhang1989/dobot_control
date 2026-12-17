# Source in bash. Keeps caller's DDS settings and never opens hardware.
dobot_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
if [[ -x "$dobot_root/.venv/bin/python" ]]; then
    export DOBOT_CONTROL_PYTHON="${DOBOT_CONTROL_PYTHON:-$dobot_root/.venv/bin/python}"
fi
if [[ -f "$dobot_root/.runtime/ros/opt/ros/humble/share/control_msgs/local_setup.bash" ]]; then
    source "$dobot_root/.runtime/ros/opt/ros/humble/share/control_msgs/local_setup.bash"
fi
if [[ -d "$dobot_root/.runtime/python" ]]; then
    export PYTHONPATH="$dobot_root/.runtime/python${PYTHONPATH:+:$PYTHONPATH}"
fi
if [[ "${DOBOT_BUILD_ONLY:-0}" != 1 && -f "$dobot_root/install/setup.bash" ]]; then
    source "$dobot_root/install/setup.bash"
fi
unset dobot_root
