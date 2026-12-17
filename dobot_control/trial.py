"""Explicit ROS commissioning: a 1 mm J3 rise and return, never an absolute example pose."""

import argparse
import json

from . import model, wide


class TrialBlocked(RuntimeError):
    """No command was requested."""

    def __init__(self, blockers):
        self.blockers = blockers
        super().__init__(", ".join(blockers))


def _check_start(info, state):
    if (
        not info.get("instance_id")
        or state.get("instance_id") != info["instance_id"]
        or state.get("backend") != info["backend"]
    ):
        raise TrialBlocked(["instance_changed"])
    age = state.get("feedback_age")
    if state.get("connected") is not True or type(age) not in (int, float) or not 0 <= age < 0.1:
        raise TrialBlocked(["feedback_unavailable"])
    blockers = []
    powered = (
        state.get("enabled") is True
        and state.get("mode") == "idle"
        and state.get("command_ready") is True
        and "shared_commands" in info.get("capabilities", [])
    )
    if not powered and (state.get("enabled") is not False or state.get("mode") != "disabled"):
        blockers.append("not_ready" if state.get("enabled") else "not_disabled")
    if state.get("errors") != [] or state.get("stop_unconfirmed") or state.get("recovery_required"):
        blockers.append("fault_or_recovery_pending")
    graph = state.get("ros2_control", {})
    if (
        state.get("motion")
        or state.get("streaming")
        or graph.get("stopping")
        or (not powered and (graph.get("armed") or graph.get("claimed")))
    ):
        blockers.append("controller_busy")
    outside = state.get("outside_workcell")
    anchor = state.get("wide_anchor")
    # Older commissioning servers expose only the original relative envelope.
    # Never infer limits for a surveyed installation from an anchor alone.
    if outside is None and state.get("wide_motion") and anchor:
        if (state.get("wide_joint") or {}).get("workspace_revision"):
            blockers.append("workcell_status_unknown")
        else:
            q = wide.held_position(state["positions"], state.get("fine_anchor"))
            outside = not wide.inside(anchor, q, wide.ROUNDING)
    if outside:
        blockers.append("outside_workcell")
    if state.get("rearm_outside_anchor"):
        blockers.append("stop_review_required")
    if blockers:
        raise TrialBlocked(blockers)


def trial(robot, backend, execute):
    info = robot.info()
    if info.get("backend") != backend or info.get("model") != "Dobot M1 Pro":
        raise RuntimeError("wrong model or backend")
    initial = robot.query_state()
    _check_start(info, initial)
    start = model.checked(initial["positions"])
    target = start.copy()
    target[2] += 0.001
    model.checked(target)
    powered = initial["enabled"]
    report = dict(
        backend=backend, execute=execute, start=start, target=target, already_enabled=powered
    )
    if not execute:
        return report
    if "movej" not in info["capabilities"]:
        raise RuntimeError("no movej; server is read-only")
    current = robot.query_state()
    _check_start(info, current)
    if current["enabled"] != powered or not model.near(start, current["positions"]):
        raise RuntimeError("power or start changed before trial")
    try:
        if not powered:
            robot.enable()
        if not model.near(robot.query_state()["positions"], start):
            raise RuntimeError("start changed during enable")
        report["measured"] = []
        for goal in (target, start):
            motion = robot.movej(goal)
            robot.wait(motion, timeout=7.0)
            s = robot.query_state()
            if not s["command_ready"] or not model.near(s["positions"], goal):
                raise RuntimeError("terminal feedback mismatch")
            report["measured"].append(s["positions"])
        report["return_error_si"] = [v - u for u, v in zip(start, report["measured"][-1])]
        if powered:
            return report
        stopped = robot.stop()
        if stopped.get("stop_unconfirmed") or stopped["motion"] or stopped["errors"]:
            raise RuntimeError("stop not confirmed")
        disabled = robot.disable()
        if not disabled["connected"] or disabled["enabled"] or disabled["mode"] != "disabled":
            raise RuntimeError("disable not confirmed")
        report["after_disable"] = disabled["positions"]
        report["disable_shift_si"] = [
            v - u for u, v in zip(stopped["positions"], disabled["positions"])
        ]
    except BaseException:
        # Never replay a move or a failed stop.
        state = robot.query_state()
        if state["motion"] or state["command_ready"]:
            robot.stop()
        raise
    return report


def main():
    from robot_application_toolkit.ros_state import RosRobotClient

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--namespace", default="/dobot")
    parser.add_argument("--backend", choices=("sim", "hardware"), default="sim")
    parser.add_argument("--execute", action="store_true")
    args = parser.parse_args()
    with RosRobotClient(args.namespace, timeout=4.0) as robot:
        try:
            report = trial(robot, args.backend, args.execute)
        except TrialBlocked as exc:
            print(json.dumps(dict(backend=args.backend, execute=False, blockers=exc.blockers)))
            raise SystemExit(2) from None
        print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
