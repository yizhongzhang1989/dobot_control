"""Isolated ROS processes with local-only firmware sockets; no physical host option."""

from contextlib import contextmanager, ExitStack
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import threading
import uuid

from dobot_control.admission import KEY_ENV
from loopback import Device

ROOT = Path(__file__).resolve().parents[1]


@contextmanager
def firmware():
    """Simulated controller with the same fragmented frames as the wire tests."""
    device = Device()
    shutdown = threading.Event()
    threads = []

    def serve(sock, port):
        while not shutdown.is_set():
            try:
                connection, _ = sock.accept()
            except TimeoutError:
                continue
            except OSError:
                return
            threading.Thread(target=device.serve, args=(port, connection), daemon=True).start()

    with ExitStack() as stack:
        for port in (29999, 30003, 30004):
            sock = stack.enter_context(socket.socket())
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            # No fallback if occupied. Never hand an unverified peer a command.
            sock.bind(("127.0.0.1", port))
            sock.listen()
            sock.settimeout(0.25)
            t = threading.Thread(target=serve, args=(sock, port), daemon=True)
            t.start()
            threads.append(t)
        try:
            yield device
        finally:
            shutdown.set()
            for t in threads:
                t.join(timeout=0.5)


@contextmanager
def manager(tmp_path, backend="sim", write=False, *, app=False, wide=False):
    from robot_application_toolkit.ros2_control import Ros2ControlTransport

    assert os.environ.get("ROBOT_TEST_ROS") == "1"
    assert os.environ.get("ROS_LOCALHOST_ONLY") == "1"
    assert os.environ["ROS_DOMAIN_ID"] not in ("0", "42")
    ns = "/m1_manager_" + uuid.uuid4().hex[:8]
    source = """
import os, sys
from launch import LaunchDescription,LaunchService
from dobot_control.ros2_launch import manager_actions,KEY_ENV,CANCEL_ENV
from launch.actions import ExecuteProcess
ns,backend,config,python,app,wide=sys.argv[1:]
env={k:os.environ[k] for k in (KEY_ENV,CANCEL_ENV)} if KEY_ENV in os.environ else {}
service=LaunchService(argv=[],noninteractive=True)
nodes=manager_actions(ns,backend,'127.0.0.1',bool(env),python,controllers=config,session_env=env,wide_motion=wide=="True")
if app=="True":
    assert backend=="hardware" and env
    nodes.append(ExecuteProcess(cmd=[python,"-m","dobot_control.runtime","--namespace",ns,
                  "--backend","hardware","--host","127.0.0.1","--allow-motion"],
                  additional_env=env,output="screen"))
service.include_launch_description(LaunchDescription(nodes))
raise SystemExit(service.run())
"""
    env = dict(
        os.environ,
        XDG_STATE_HOME=str(tmp_path),
        PYTHONPATH=str(ROOT) + os.pathsep + os.getenv("PYTHONPATH", ""),
    )
    if not write:
        env.pop(KEY_ENV, None)
    with (tmp_path / "manager.log").open("w") as output:
        proc = subprocess.Popen(
            [
                os.getenv("DOBOT_ROS_PYTHON", "/usr/bin/python3"),
                "-c",
                source,
                ns,
                backend,
                str(ROOT / "config/ros2_controllers.yaml"),
                sys.executable,
                str(app),
                str(wide),
            ],
            cwd=tmp_path,
            env=env,
            start_new_session=True,
            stdout=output,
            stderr=subprocess.STDOUT,
        )
    transport = None
    try:
        if app:
            from dobot_control.client import M1RosClient

            transport = M1RosClient(ns, timeout=8.0)
            assert transport.info()["control_framework"] == "ros2_control"
        else:
            transport = Ros2ControlTransport(
                ns, joint_names=("joint1", "joint2", "joint3", "joint4")
            )
            transport.ready(10.0)
        assert proc.poll() is None
        yield transport
    finally:
        # DDS shutdown can hold the GIL longer than the feedback watchdog. Keep
        # the loopback responder scheduled until the manager has deactivated.
        try:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
            assert proc.wait(timeout=8) == 0, (tmp_path / "manager.log").read_text()[-1800:]
            assert "Failed shutting down hardware" not in (tmp_path / "manager.log").read_text()
        finally:
            if transport:
                transport.close()
