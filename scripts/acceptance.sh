#!/usr/bin/env bash
# Firmware-emulation tests bind to loopback. No test uses a physical device.
set -eo pipefail
cd "$(dirname "$0")/.."
if [[ "${ROS_LOCALHOST_ONLY:-}" != 1 || ! "${ROS_DOMAIN_ID:-}" =~ ^[1-9][0-9]{0,2}$ ||
      "$ROS_DOMAIN_ID" == 42 || "$ROS_DOMAIN_ID" -gt 232 ]]; then
    echo "Set ROS_LOCALHOST_ONLY=1 and choose a free test ROS_DOMAIN_ID (1..232 except 42)." >&2
    exit 2
fi
export ROBOT_TEST_ROS=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 OPENBLAS_NUM_THREADS=1
export ROBOT_TEST_BROWSER="${ROBOT_TEST_BROWSER:-1}"
export DOBOT_CONTROL_PYTHON="${DOBOT_CONTROL_PYTHON:-$PWD/.venv/bin/python}"
if [[ ! -x "$DOBOT_CONTROL_PYTHON" ]]; then
    echo "Bootstrap this project or specify DOBOT_CONTROL_PYTHON" >&2
    exit 2
fi
ros2 pkg prefix robot_python_hardware
ros2 pkg prefix dobot_control
"$DOBOT_CONTROL_PYTHON" - <<'PY'
import os
import rclpy
from robot_application_toolkit.ros_parameters import RobotParameterServer
if os.environ["ROBOT_TEST_BROWSER"]=="1":
    from playwright.sync_api import sync_playwright
    with sync_playwright() as p:
        browser=p.chromium.launch()
        browser.close()
rclpy.init()
node=rclpy.create_node("m1_acceptance_check")
try:
    for _ in range(6):
        rclpy.spin_once(node,timeout_sec=.1)
    others=[name for name in node.get_node_names() if name!=node.get_name() and not name.startswith("_ros2cli")]
    if others:
        raise SystemExit("Choose an unused DDS domain: "+", ".join(others[:5]))
finally:
    node.destroy_node()
    rclpy.shutdown()
PY
bash scripts/test.sh
integration=(
    tests/dds_manager.py tests/dds_jtc.py tests/dds_point.py tests/dds_clear_fault.py
    tests/dds_motion.py tests/dds.py tests/calibration_dds.py
)
if [[ "$ROBOT_TEST_BROWSER" == 1 ]]; then
    integration+=(tests/dds_dashboard.py tests/browser_faults.py tests/browser_wide.py tests/browser_smoothing.py)
fi
"$DOBOT_CONTROL_PYTHON" -m pytest -q --tb=short "${integration[@]}"
