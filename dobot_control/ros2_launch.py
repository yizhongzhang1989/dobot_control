"""Dobot ros2_control launch. Generating a description has no device side effects."""

from __future__ import annotations

import atexit
import ipaddress
import json
import os
from pathlib import Path
import re
import secrets
import subprocess
import sys
import tempfile
from xml.etree import ElementTree as ET

from . import model
from .wide import Workspace
from .admission import CANCEL_ENV, KEY_ENV


def _session_environment():
    folder = tempfile.TemporaryDirectory(prefix="dobot-session-")
    atexit.register(folder.cleanup)
    marker = Path(folder.name) / "cancel"
    marker.touch(mode=0o600)
    return {KEY_ENV: secrets.token_hex(32), CANCEL_ENV: str(marker)}


def _validate(namespace, backend, host, allow_motion):
    if backend not in {"sim", "hardware"} or type(allow_motion) is not bool:
        raise ValueError("expected sim/hardware and boolean allow_motion")
    if not re.fullmatch(r"(?:/[A-Za-z_][A-Za-z_0-9]*)+", namespace):
        raise ValueError("namespace must be an absolute non-root ROS namespace")
    ipaddress.IPv4Address(host)


def _description_path():
    return Path(__file__).parent / "assets/model/m1pro.urdf"


def robot_description(
    namespace="/dobot",
    backend="sim",
    host="192.168.1.6",
    allow_motion=False,
    python_paths=(),
    *,
    vertical=None,
    wide_motion=False,
    point_motion=False,
    native_jog=False,
    workspace=None,
):
    """Kinematic tree order differs from the manager's native J1, J2, J3, J4 order."""
    _validate(namespace, backend, host, allow_motion)
    if type(native_jog) is not bool or (native_jog and not point_motion):
        raise ValueError("native_jog requires explicit point_motion")
    if point_motion and (
        not wide_motion or backend != "hardware" or not allow_motion or vertical is not None
    ):
        raise ValueError("point_motion requires writable hardware with wide_motion")
    if workspace is not None:
        if not wide_motion or backend != "hardware" or not allow_motion or vertical is not None:
            raise ValueError("A surveyed workspace requires a dedicated wide-motion manager")
        Workspace.parse(workspace, host)
    robot = ET.parse(_description_path()).getroot()
    # The application publishes flange -> tcp dynamically for the selected tool.
    for path in ("joint[@name='zero_tool']", "link[@name='tcp']"):
        element = robot.find(path)
        if element is not None:
            robot.remove(element)
    system = ET.SubElement(robot, "ros2_control", name="DobotM1Pro", type="system")
    hardware = ET.SubElement(system, "hardware")
    ET.SubElement(hardware, "plugin").text = "robot_python_hardware/System"
    parameters = {
        "namespace": namespace,
        "backend_module": "dobot_control.ros2_hardware",
        "backend_config": json.dumps(
            dict(
                backend=backend,
                host=host,
                allow_motion=allow_motion,
                vertical=vertical,
                wide_motion=wide_motion,
                point_motion=point_motion,
                native_jog=native_jog,
                workspace=workspace,
            )
        ),
        "python_paths": json.dumps(list(map(str, python_paths))),
        "command_rate_hz": "125",
    }
    for k, v in parameters.items():
        ET.SubElement(hardware, "param", name=k).text = v
    for name, (lower, upper, _) in zip(model.NAMES, model.BOUNDS, strict=True):
        item = robot.find(f"joint[@name='{name}']")
        if item is None or item.get("type") != ("prismatic" if name == "joint3" else "revolute"):
            raise ValueError("M1 Pro URDF joint identity or type mismatch")
        limit = item.find("limit")
        if (
            limit is None
            or abs(float(limit.get("lower")) - lower) > 1e-8
            or abs(float(limit.get("upper")) - upper) > 1e-8
        ):
            raise ValueError("M1 Pro software limits and URDF disagree")
        joint = ET.SubElement(system, "joint", name=name)
        command = ET.SubElement(joint, "command_interface", name="position")
        for k, v in (("min", lower), ("max", upper)):
            ET.SubElement(command, "param", name=k).text = str(v)
        for key in ("position", "velocity", "effort"):
            ET.SubElement(joint, "state_interface", name=key)
    return ET.tostring(robot, encoding="unicode")


def _python_paths(python):
    # Native plugin embeds the ROS Python ABI, but the selected app interpreter
    # may be a project virtualenv. Reject mismatches before manager startup.
    version, paths = json.loads(
        subprocess.check_output(
            [python, "-c", "import sys,json; print(json.dumps([sys.version_info[:2],sys.path]))"],
            text=True,
            timeout=10.0,
        )
    )
    if version != list(sys.version_info[:2]):
        raise ValueError("controller and ROS Python major/minor versions must match")
    root = Path(__file__).resolve().parents[1]
    return list(dict.fromkeys([str(root), *(p for p in paths if p and Path(p).is_dir())]))


def _default_python():
    explicit = os.environ.get("DOBOT_CONTROL_PYTHON")
    manifest = os.environ.get("MMC_DEPENDENCIES_FILE")
    if not explicit and manifest:
        path = Path(manifest).expanduser().resolve(strict=True)
        root = path.parent.parent
        for item in json.loads(path.read_text())["dependencies"]:
            if item["name"] == "dobot_control":
                source = (root / item["submodule_path"]).resolve()
                if not source.is_relative_to(root):
                    raise ValueError("dobot_control must be a workstation submodule")
                candidate = source / ".venv/bin/python"
                if candidate.is_file():
                    return str(candidate)
                break
    local = Path(__file__).resolve().parents[1] / ".venv/bin/python"
    return explicit or (str(local) if local.is_file() else sys.executable)


def _supervise(process, *, required=True):
    from launch.actions import EmitEvent, RegisterEventHandler
    from launch.event_handlers import OnProcessExit
    from launch.events import Shutdown

    def exited(event, context):
        if context.is_shutdown:
            return []
        if event.returncode:
            raise RuntimeError(f"M1 Pro ROS process failed (exit {event.returncode})")
        if required:
            return [EmitEvent(event=Shutdown(reason="M1 Pro ROS control process exited"))]
        return []

    return RegisterEventHandler(OnProcessExit(target_action=process, on_exit=exited))


def manager_actions(
    namespace,
    backend,
    host,
    allow_motion,
    python,
    *,
    controllers=None,
    session_env=None,
    vertical=None,
    wide_motion=False,
    point_motion=False,
    native_jog=False,
    workspace=None,
):
    """Launch a manager with feedback active and both motion controllers inactive."""
    from ament_index_python.packages import get_package_share_directory
    from launch_ros.actions import Node
    from launch_ros.parameter_descriptions import ParameterValue

    _validate(namespace, backend, host, allow_motion)
    if (
        backend == "hardware"
        and allow_motion
        and not all((session_env or {}).get(k) for k in (KEY_ENV, CANCEL_ENV))
    ):
        raise ValueError("writable M1 Pro manager requires a paired ROS application")
    if controllers is None:
        controllers = (
            Path(get_package_share_directory("dobot_control")) / "config/ros2_controllers.yaml"
        )
    xml = robot_description(
        namespace,
        backend,
        host,
        allow_motion,
        _python_paths(python),
        vertical=vertical,
        wide_motion=wide_motion,
        point_motion=point_motion,
        native_jog=native_jog,
        workspace=workspace,
    )
    description = ParameterValue(xml, value_type=str)
    manager = Node(
        package="controller_manager",
        executable="ros2_control_node",
        namespace=namespace,
        parameters=[
            str(Path(controllers).resolve(strict=True)),
            {"robot_description": description},
        ],
        output="screen",
        additional_env=session_env or {},
        sigterm_timeout="10",
    )
    publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        namespace=namespace,
        parameters=[{"robot_description": description, "frame_prefix": namespace[1:] + "/"}],
        output="screen",
    )
    common = [
        "--controller-manager",
        namespace + "/controller_manager",
        "--controller-manager-timeout",
        "30",
    ]
    spawners = [
        Node(
            package="controller_manager",
            executable="spawner",
            namespace=namespace,
            arguments=[*args, *common],
            output="screen",
        )
        for args in [
            ("joint_state_broadcaster",),
            ("joint_trajectory_controller", "forward_position_controller", "--inactive"),
        ]
    ]
    return [
        _supervise(manager),
        _supervise(publisher),
        *(_supervise(s, required=False) for s in spawners),
        manager,
        publisher,
        *spawners,
    ]


def description(*, vertical=None, **defaults):
    """Use directly in control.launch.py or include in a parent LaunchService."""
    from launch import LaunchDescription
    from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
    from launch.substitutions import LaunchConfiguration

    values = dict(
        namespace="/dobot",
        backend="sim",
        host="192.168.1.6",
        allow_motion="false",
        wide_motion="false",
        point_motion="false",
        native_jog="false",
        workspace_file="",
        dashboard_port="0",
        python=_default_python(),
        tcp_config_json="",
        settings_file="",
    )
    if set(defaults) - values.keys():
        raise ValueError("unexpected M1 Pro launch options")
    for key, value in defaults.items():
        if value is not None:
            values[key] = str(value).lower() if type(value) is bool else str(value)

    def build(context):
        args = {name: LaunchConfiguration(name).perform(context) for name in values}
        ns = args["namespace"]
        if ns and not ns.startswith("/"):
            ns = "/" + ns
        backend, host, python = args["backend"], args["host"], args["python"]
        if args["allow_motion"] not in ("true", "false"):
            raise ValueError("allow_motion must be true or false")
        allow = args["allow_motion"] == "true"
        if args["wide_motion"] not in ("true", "false"):
            raise ValueError("wide_motion must be true or false")
        wide = args["wide_motion"] == "true"
        if wide and (not allow or backend != "hardware" or vertical is not None):
            raise ValueError(
                "Wide single-axis motion requires a dedicated writable hardware instance"
            )
        if args["point_motion"] not in ("true", "false"):
            raise ValueError("point_motion must be true or false")
        _validate(ns, backend, host, allow)
        if args["native_jog"] not in ("true", "false"):
            raise ValueError("native_jog must be true or false")
        workspace = None
        if args["workspace_file"]:
            workspace = json.loads(Path(args["workspace_file"]).read_text(encoding="utf8"))
            if workspace is None:
                raise ValueError("Empty commissioning workspace")
        port = args["dashboard_port"] or "0"
        if not port.isdecimal() or not 0 <= int(port) <= 65535:
            raise ValueError("dashboard_port must be 0 (off) or a valid TCP port")
        # Per-launch authorization material is private to these two processes;
        # it never appears on parameter topics, CLI arguments or the robot URDF.
        session_env = _session_environment() if allow and backend == "hardware" else {}
        if vertical is not None and (backend != "hardware" or not allow or int(port)):
            raise ValueError("Benchmark requires an isolated headless hardware session")
        actions = manager_actions(
            ns,
            backend,
            host,
            allow,
            python,
            session_env=session_env,
            vertical=vertical,
            wide_motion=wide,
            point_motion=args["point_motion"] == "true",
            native_jog=args["native_jog"] == "true",
            workspace=workspace,
        )
        cmd = [
            python,
            "-m",
            "dobot_control.runtime",
            "--namespace",
            ns,
            "--backend",
            backend,
            "--host",
            host,
        ]
        for name in ("tcp_config_json", "settings_file"):
            if args[name]:
                cmd.extend(["--" + name.replace("_", "-"), args[name]])
        if allow and backend == "hardware":
            cmd.append("--allow-motion")
        app = ExecuteProcess(
            cmd=cmd, output="screen", additional_env=session_env, sigterm_timeout="10"
        )
        actions.extend([_supervise(app), app])
        if int(port):
            cmd = [python, "-m", "dobot_control.web", "--namespace", ns, "--port", port]
            if allow and backend == "hardware":
                cmd.append("--allow-motion")
            actions.append(ExecuteProcess(cmd=cmd, output="screen"))
        return actions

    return LaunchDescription(
        [
            *(DeclareLaunchArgument(name, default_value=value) for name, value in values.items()),
            OpaqueFunction(function=build),
        ]
    )
