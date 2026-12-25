"""Shared setup for tests with a signed, process-local control channel."""

import secrets
import signal
import socket
import subprocess
import sys

import pytest

from dds_support import firmware, manager
from dobot_control.admission import CANCEL_ENV, KEY_ENV
from loopback import wait


@pytest.fixture
def paired_env(tmp_path, monkeypatch):
    monkeypatch.setenv("XDG_STATE_HOME", str(tmp_path))
    marker = tmp_path / "cancel"
    marker.touch()
    monkeypatch.setenv(CANCEL_ENV, str(marker))
    monkeypatch.setenv(KEY_ENV, secrets.token_hex(32))


@pytest.fixture
def wide_dashboard(tmp_path, paired_env, request):
    """Real DDS and HTTP, 127.0.0.1-only simulator. No physical command endpoints."""
    from robot_application_toolkit.client import RobotClient

    with (
        firmware() as device,
        manager(
            tmp_path,
            "hardware",
            True,
            app=True,
            wide=True,
            point=bool(getattr(request, "param", False)),
            jog=getattr(request, "param", None) == "jog",
        ) as robot,
    ):
        with socket.socket() as sock:
            sock.bind(("127.0.0.1", 0))
            port = sock.getsockname()[1]
        proc = subprocess.Popen(
            [
                sys.executable,
                "-m",
                "dobot_control.web",
                "--namespace",
                robot.namespace,
                "--port",
                str(port),
                "--allow-motion",
            ],
            start_new_session=True,
        )
        web = RobotClient(f"http://127.0.0.1:{port}", timeout=5)
        web.test_process = proc

        def connected():
            try:
                return "wide_joint" in web.info()["capabilities"]
            except OSError:
                return False

        try:
            wait(connected)
            yield device, robot, web
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
            proc.wait(timeout=6)
