"""Isolated ROS processes with local-only firmware sockets; no physical host option."""

from contextlib import contextmanager, ExitStack
import math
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


def assert_sim_snapshot(info, state):
    """The generic teleop validator requires a velocity stream; M1 uses discrete moves."""
    from dobot_control import model as m

    assert info["api_version"] == "1.0" and info["backend"] == "sim"
    assert {"movej", "movel", "movec", "trajectory", "stop"} <= set(info["capabilities"])
    assert not {"servo_joints", "servo_pose", "servo_twist"}.intersection(info["capabilities"])
    assert info["joint_names"] == state["joint_names"] == m.NAMES
    assert info["control_rate_hz"] == 125
    assert [(v["lower"], v["upper"], v["velocity"]) for v in info["joint_limits"]] == m.BOUNDS
    for key in ("positions", "target_positions"):
        m.checked(state[key])
    for key in ("velocities", "efforts"):
        m.vector(state[key])
    m.xyzr(state["tcp_pose"])
    assert state["connected"] is True and state["enabled"] is False and state["errors"] == []
    assert 0 <= state["feedback_age"] < math.inf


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


def _curve_firmware_worker(connection):
    # Long ROS request conversion in the test client must not pause the wire
    # producer. The real robot is also independent of that Python interpreter.
    from curve_device import CurveDevice

    global Device
    Device = CurveDevice
    with firmware() as device:
        try:
            connection.send(True)
            while True:
                operation, name, value = connection.recv()
                if operation == "close":
                    break
                if operation == "get":
                    connection.send(getattr(device, name))
                else:
                    setattr(device, name, value)
                    connection.send(None)
        finally:
            device.close()
            connection.close()


@contextmanager
def curve_firmware_process():
    import multiprocessing

    context = multiprocessing.get_context("spawn")
    connection, child = context.Pipe()
    process = context.Process(target=_curve_firmware_worker, args=(child,))
    process.start()
    child.close()

    class Remote:
        def __getattr__(self, name):
            connection.send(("get", name, None))
            assert connection.poll(5), "Isolated firmware did not reply"
            return connection.recv()

        def __setattr__(self, name, value):
            connection.send(("set", name, value))
            assert connection.poll(5), "Isolated firmware did not reply"
            connection.recv()

    try:
        assert connection.poll(5) and connection.recv(), "Isolated firmware did not start"
        yield Remote()
    finally:
        if process.is_alive():
            connection.send(("close", None, None))
        process.join(5)
        if process.is_alive():
            process.kill()
            process.join(2)
        connection.close()
        assert process.exitcode == 0


@contextmanager
def manager(
    tmp_path,
    backend="sim",
    write=False,
    *,
    app=False,
    wide=False,
    point=False,
    jog=False,
    controllers=None,
):
    from robot_application_toolkit.ros2_control import Ros2ControlTransport

    assert os.environ.get("ROBOT_TEST_ROS") == "1"
    assert os.environ.get("ROS_LOCALHOST_ONLY") == "1"
    assert os.environ["ROS_DOMAIN_ID"] not in ("0", "42")
    ns = "/m1_manager_" + uuid.uuid4().hex[:8]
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
                str(ROOT / "tests/loopback_manager.py"),
                ns,
                backend,
                str(controllers or ROOT / "config/ros2_controllers.yaml"),
                sys.executable,
                *[
                    flag
                    for flag, enabled in (
                        ("--app", app),
                        ("--wide", wide),
                        ("--point", point),
                        ("--jog", jog),
                    )
                    if enabled
                ],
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
