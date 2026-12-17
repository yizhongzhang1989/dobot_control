"""Run one measured vertical test stage; a preview never grants control."""

import argparse
import ipaddress
from contextlib import closing, contextmanager
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import threading
import time
import uuid

from . import model as m
from ._native import Receiver
from .cli import diagnose
from .hardware import idle, compatible
from .performance_metrics import analyze, write_report, write_summary
from .vertical import VerticalStroke, STAGES, FIXED


def _save(path, data):
    with path.open("x", encoding="utf-8") as f:
        json.dump(data, f, ensure_ascii=False, allow_nan=False, indent=2)


def _checked(s, stroke, *, disabled=False):
    if (
        s["robot_type"] != 4
        or not idle(s)
        or not compatible(s)
        or s["enabled"] == disabled
        or s.get("errors")
        or s.get("stop_unconfirmed")
        or s.get("recovery_required")
        or s.get("motion")
        or s.get("feedback_age", 0.0) >= 0.1
    ):
        raise RuntimeError("Need confirmed M1 Pro stationary feedback, no queue or errors")
    stroke.check(s)


def preflight(host, stage, expected):
    report = diagnose(host, 150)
    if report["blockers"]:
        raise RuntimeError("; ".join(report["blockers"]))
    start = report["feedback"]
    stroke = VerticalStroke(stage, tuple(start["positions"]))
    _checked(start, stroke, disabled=True)
    if expected is not None and not m.near(
        stroke.origin, m.si(expected), (0.002, 0.002, 0.00055, 0.003)
    ):
        raise RuntimeError("Robot differs from the reviewed starting pose")
    return stroke, report


@contextmanager
def _controller(host, stroke, folder):
    from robot_application_toolkit.ros_state import RosRobotClient

    if os.environ.get("ROS_LOCALHOST_ONLY") != "1" or os.getenv("ROS_DOMAIN_ID", "0") in (
        "0",
        "42",
    ):
        raise RuntimeError("Choose an isolated local DDS domain")
    ns = "/m1_vertical_" + uuid.uuid4().hex[:12]
    source = """from launch import LaunchService
from dobot_control.ros2_launch import description
import sys,json
ns,host,profile,python=sys.argv[1:]
ls=LaunchService(argv=[],noninteractive=True)
ls.include_launch_description(description(namespace=ns,backend="hardware",host=host,python=python,
                                          allow_motion=True,vertical=json.loads(profile)))
raise SystemExit(ls.run())
"""
    with (folder / "manager.log").open("x") as f:
        p = subprocess.Popen(
            [
                "/usr/bin/python3",
                "-c",
                source,
                ns,
                host,
                json.dumps(stroke.snapshot()),
                sys.executable,
            ],
            start_new_session=True,
            stdin=subprocess.DEVNULL,
            stdout=f,
            stderr=subprocess.STDOUT,
        )
    robot = None
    try:
        robot = RosRobotClient(ns, timeout=8.0)
        info = robot.info()
        s = robot.query_state()
        if (
            info.get("model") != "Dobot M1 Pro"
            or info["backend"] != "hardware"
            or info.get("control_framework") != "ros2_control"
            or info["instance_id"] != s["instance_id"]
            or info.get("vertical_stroke") != stroke.snapshot()
            or s["read_only"]
            or "shared_commands" not in info["capabilities"]
            or s["ros2_control"]["claimed"]
        ):
            raise RuntimeError("Station or benchmark identity mismatch")
        _checked(s, stroke, disabled=True)
        if not m.near(s["positions"], stroke.origin, FIXED):
            raise RuntimeError("Start changed during launch")
        yield robot
    finally:
        # Keep the DDS context alive while the manager confirms deactivation.
        # A zero exit code alone does not prove that all hardware shut down.
        try:
            if p.poll() is None:
                p.send_signal(signal.SIGINT)
            if p.wait(timeout=12) != 0 or "Failed shutting down hardware" in (
                folder / "manager.log"
            ).read_text(errors="replace"):
                raise RuntimeError("Inspect the controller shutdown and actual robot state")
        finally:
            if robot is not None:
                robot.close()


class Recorder:
    """Dedicated 30004 reader. Only the ROS application may request motion."""

    def __init__(self, host, stroke, leg):
        self.host = host
        self.stroke = stroke
        self.leg = leg
        self.frames = []
        self.done = threading.Event()
        self.failure = None

    def _read(self):
        try:
            with (
                socket.create_connection((self.host, 30004), timeout=0.4) as sock,
                closing(Receiver(sock.fileno())) as receiver,
            ):
                while not self.done.is_set():
                    s, arrival, clock, advanced = receiver.next()
                    s["monotonic_s"] = arrival
                    self.frames.append(s)
                    if clock.stats["freeze_faults"]:
                        raise RuntimeError("Raw feedback frozen over 500 ms")
                    if not advanced:
                        continue
                    self.stroke.check(s, self.leg)
                    if (
                        s["robot_type"] != 4
                        or not s["enabled"]
                        or s["robot_mode"] not in (5, 7)
                        or s["errors"]
                        or s["drag"]
                        or s["jog"]
                        or s["paused"]
                    ):
                        raise RuntimeError("Unexpected firmware mode or coordinate frame")
                    if len(self.frames) > 1:
                        last = self.frames[-2]
                        if s["monotonic_s"] - last["monotonic_s"] > 0.06:
                            raise RuntimeError("Raw feedback lost")
        except Exception as exc:
            self.failure = exc

    def recent(self):
        if self.failure:
            raise RuntimeError(str(self.failure)) from self.failure
        if not self.frames or time.monotonic() - self.frames[-1]["monotonic_s"] > 0.06:
            raise RuntimeError("No recent independent samples")
        return self.frames[-1]

    def __enter__(self):
        self.worker = threading.Thread(target=self._read, daemon=True)
        self.worker.start()
        return self

    def __exit__(self, *args):
        self.done.set()
        self.worker.join(1.0)


def _segment(robot, host, stroke, index, folder):
    goal = list(stroke.origin) if index else stroke.top
    start = stroke.top if index else stroke.origin
    name = "return" if index else "rise"
    s = robot.query_state()
    _checked(s, stroke)
    speed, acc = stroke.endpoint(s["positions"], goal, index)
    if not s["command_ready"]:
        raise RuntimeError("Application command gate is closed")
    with Recorder(host, stroke, index) as recorder:
        try:
            time.sleep(0.28)
            sample = recorder.recent()
            if (
                len(recorder.frames) < 20
                or not idle(sample)
                or not m.near(start, sample["positions"], FIXED)
            ):
                raise RuntimeError("Independent observation of start failed")
            task = robot.movej(goal)
            deadline = time.monotonic() + 7.0
            while time.monotonic() < deadline:
                recorder.recent()
                task = robot.motion(task["id"])
                if task["status"] != "running":
                    break
                time.sleep(0.015)
            if task["status"] != "succeeded":
                raise RuntimeError("Motion did not succeed: " + str(task))
            time.sleep(0.2)
            if not idle(recorder.recent()):
                raise RuntimeError("No confirmed idle endpoint")
        except BaseException:
            # Issue a hold before any joins or artifact I/O. Never repeat an
            # unconfirmed stop or reissue a move with unknown outcome.
            try:
                current = robot.query_state()
                if (current["motion"] or current["command_ready"]) and not current[
                    "stop_unconfirmed"
                ]:
                    robot.stop()
            finally:
                recorder.__exit__()
                _save(folder / (name + "-incomplete.json"), recorder.frames)
            raise
    end = robot.query_state()
    _checked(end, stroke)
    if (
        not m.near(end["positions"], goal)
        or not end["command_ready"]
        or end["firmware_motion"]["status"] != "succeeded"
        or not end["firmware_motion"]["acknowledged"]
    ):
        raise RuntimeError("No measured terminal confirmation")
    metrics = analyze(recorder.frames, 3, goal, label=f"J3 · {stroke.stage} · {name}")
    metrics.update(
        run_index=2 * (stroke.stage - 1) + index + 1,
        mode="sim" if ipaddress.ip_address(host).is_loopback else "hardware",
        speed_j=speed,
        acc_j=acc,
        name=f"J3 {stroke.stage} · " + ("下降" if index else "上升"),
        report_path=f"{folder.name}/{name}/report.html",
    )
    metrics["ratio_observations"] = sorted(
        {(s["joint_speed_ratio"], s["joint_acceleration_ratio"]) for s in recorder.frames}
    )
    metrics["override_seen"] = (speed, acc) in metrics["ratio_observations"]
    write_report(folder / name, recorder.frames, metrics)
    _save(folder / (name + ".json"), metrics)
    print(
        json.dumps(
            {
                k: metrics[k]
                for k in (
                    "name",
                    "travel",
                    "duration_s",
                    "peak_velocity",
                    "robust_peak_velocity",
                    "goal_error",
                    "quality",
                )
            },
            ensure_ascii=False,
        ),
        flush=True,
    )
    if not metrics["quality"]["accepted"]:
        raise RuntimeError("Rejected measurement: inspect raw data before further testing")
    return metrics


def run(host, stroke, folder):
    with _controller(host, stroke, folder) as robot:
        try:
            on = robot.enable()
            _checked(on, stroke)
            if not on["command_ready"] or not m.near(on["positions"], stroke.origin, FIXED):
                raise RuntimeError("Start moved on enable")
            for index in (0, 1):
                _segment(robot, host, stroke, index, folder)
        finally:
            # Never issue a second motion to 'recover' a failed segment.
            s = robot.query_state()
            if s["motion"] or s["command_ready"]:
                s = robot.stop()
            if (
                s["connected"]
                and s["enabled"]
                and not s["errors"]
                and not s["stop_unconfirmed"]
                and not s["recovery_required"]
                and idle(s)
                and not s["ros2_control"]["claimed"]
            ):
                s = robot.disable()
        end = robot.query_state()
        _checked(end, stroke, disabled=True)
        if end["ros2_control"]["claimed"] or end["ros2_control"]["armed"]:
            raise RuntimeError("Active controller after shutdown")
        print("Confirmed disabled and idle", m.native(end["positions"]), flush=True)
    _save(
        folder / "complete.json",
        dict(host=host, profile=stroke.snapshot(), end=end["positions"], unix=time.time()),
    )


def previous(root, host, stage, origin):
    if stage == 1:
        return
    folder = root / f"stage-{stage - 1:02}"
    record = json.loads((folder / "complete.json").read_text())
    if (
        record["host"] != host
        or record["profile"]["stage"] != stage - 1
        or not m.near(origin, record["end"], FIXED)
        or not 0 <= time.time() - record["unix"] < 1800
    ):
        raise RuntimeError("Previous stage or pose not current")
    for name in ("rise", "return"):
        if not json.loads((folder / (name + ".json")).read_text())["quality"]["accepted"]:
            raise RuntimeError("Previous measurement failed")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="192.168.1.6")
    parser.add_argument("--stage", type=int, choices=range(1, len(STAGES) + 1), default=1)
    parser.add_argument(
        "--expected-joints", type=float, nargs=4, metavar=("J1_DEG", "J2_DEG", "J3_MM", "J4_DEG")
    )
    parser.add_argument("--directory", type=Path, required=True)
    parser.add_argument("--execute", action="store_true")
    parser.add_argument("--summary", action="store_true")
    args = parser.parse_args()
    if args.summary:
        if args.execute:
            parser.error("Summary is read-only")
        rows = [
            json.loads(p.read_text())
            for p in args.directory.glob("stage-*/*.json")
            if p.name in ("rise.json", "return.json")
        ]
        print(write_summary(args.directory, sorted(rows, key=lambda r: r["run_index"])))
        return
    stroke, report = preflight(args.host, args.stage, args.expected_joints)
    print(
        "J3 plan (mm, SpeedJ, AccJ, return SpeedJ)",
        stroke.spec,
        "start",
        m.native(stroke.origin),
        "top",
        m.native(stroke.top),
        flush=True,
    )
    if not args.execute:
        return
    if args.expected_joints is None:
        parser.error("Review the current pose and provide --expected-joints before executing")
    previous(args.directory, args.host, stroke.stage, stroke.origin)
    folder = args.directory / f"stage-{stroke.stage:02}"
    folder.mkdir(parents=True, exist_ok=False)
    _save(folder / "preflight.json", report)
    run(args.host, stroke, folder)


if __name__ == "__main__":
    main()
