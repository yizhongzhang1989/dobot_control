"""Run ROS-installed console scripts with the same Python as control.launch.py."""

import os
import sys

from .ros2_launch import _default_python


def _run(module):
    # colcon's generated shebang usually selects /usr/bin/python3. Keep the
    # project's virtualenv path intact: resolving its symlink loses site-packages.
    python = _default_python()
    os.execvp(python, [python, "-m", "dobot_control." + module, *sys.argv[1:]])


def dashboard():
    _run("web")


def runtime():
    _run("runtime")


def trial():
    _run("trial")
