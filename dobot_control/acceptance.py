"""Offline evidence accounting for one M1 Pro deployment. No ROS or device I/O."""

import argparse
from collections import Counter
import json
from pathlib import Path
import re

from . import model, wide
from .performance_metrics import analyze


CHANNELS = ("dashboard", "ros2")
PROFILES = {"+": wide.POSITIVE, "-": wide.NEGATIVE}


def _batch(run, deployment):
    if run.get("deployment_sha256") != deployment or run.get("source") != "physical":
        raise ValueError("unverified deployment or non-physical source")
    if run["channel"] not in CHANNELS or run.get("failure"):
        raise ValueError("unknown channel or failed batch")
    before, stopped, after = run["before"], run["stopped"], run["after"]
    instance = before["instance_id"]
    if not isinstance(instance, str) or not instance.strip():
        raise ValueError("missing instance")
    for state in (before, stopped, after):
        graph = state["ros2_control"]
        if (
            state["backend"] != "hardware"
            or state["control_framework"] != "ros2_control"
            or state["instance_id"] != instance
            or state["robot_type"] != 4
            or state["feedback_generation"] != before["feedback_generation"]
            or state["connected"] is not True
            or state["errors"] != []
            or state["stop_unconfirmed"] is not False
            or state["recovery_required"] is not False
            or state["motion"] is not None
            or any(graph[k] is not False for k in ("armed", "claimed", "stopping"))
            or type(state["timestamp_ms"]) is not int
        ):
            raise ValueError("unconfirmed controller identity or stop")
    for state in (before, after):
        if (
            state["mode"] != "disabled"
            or state["enabled"] is not False
            or ("control_lease" in state and state["control_lease"]["active"] is not False)
        ):
            raise ValueError("disable or release not confirmed")
    if not before["timestamp_ms"] < stopped["timestamp_ms"] < after["timestamp_ms"]:
        raise ValueError("invalid batch chronology")
    return instance


def _segment(run, action):
    task = action["task"]
    axis, speed = task["axis"], task["speed_j"]
    if (
        task["kind"] != "wide_joint"
        or task["controller"] not in ("joint_trajectory_controller", "forward_position_controller")
        or task["status"] != "succeeded"
        or task["firmware_status"] != "succeeded"
        or type(axis) is not int
        or not 1 <= axis <= 4
        or type(speed) is not int
    ):
        raise ValueError("invalid command or unsuccessful terminal result")
    start, goal, end = map(model.checked, (action["start"], task["positions"], action["q"]))
    i = axis - 1
    direction = "+" if goal[i] > start[i] else "-"
    cap, acc = PROFILES[direction][i]
    held = start.copy()
    held[i] = goal[i]
    if not (model.near(held, goal) and model.near(goal, end)) or model.near(start, held):
        raise ValueError("axis or endpoint mismatch")
    observed = task["measured_speeds"]
    if (
        not 1 <= speed <= cap
        or task["acc_j"] != acc
        or observed["source"] != "30004"
        or type(observed["samples"]) is not int
        or observed["samples"] <= 0
        or observed["speed_j"] != speed
        or observed["acc_j"] != acc
        or observed["override_seen"] is not True
    ):
        raise ValueError("missing or inconsistent measured override")

    frames = action["frames"]
    if (
        not isinstance(frames, list)
        or not frames
        or any(
            not isinstance(f, dict) or f.get("robot_type") != 4 or f.get("enabled") is not True
            for f in frames
        )
    ):
        raise ValueError("missing M1 Pro feedback")
    metrics = analyze(frames, axis, goal)
    if not metrics["quality"]["accepted"]:
        raise ValueError("raw quality: " + ", ".join(metrics["quality"]["flags"]))
    first, last = frames[0]["timestamp_ms"], frames[-1]["timestamp_ms"]
    if (
        type(action["source_ms"]) is not int
        or not run["before"]["timestamp_ms"] < first <= action["source_ms"] <= last
        or last > run["stopped"]["timestamp_ms"]
        or not model.near(metrics["si"]["start"], start)
        or not model.near(metrics["si"]["end"], end)
        or metrics["travel"] * (goal[i] - start[i]) <= 0
    ):
        raise ValueError("capture does not match action")
    slot = (run["channel"], axis, direction, speed)
    return slot, dict(
        start=metrics["start"],
        end=metrics["end"],
        unit=metrics["position_unit"],
        robust_peak_velocity=metrics["robust_peak_velocity"],
        velocity_unit=metrics["velocity_unit"],
    )


def _matrix(verified):
    matrix = []
    for channel in CHANNELS:
        for sign, profile in PROFILES.items():
            for axis, (cap, _) in enumerate(profile, 1):
                slots = set(range(1, cap + 1))
                passed = {v for v in slots if (channel, axis, sign, v) in verified}
                matrix.append(
                    dict(
                        channel=channel,
                        axis=axis,
                        direction=sign,
                        verified=sorted(passed),
                        missing=sorted(slots - passed),
                    )
                )
    return matrix


def _sample_cell(workspace, run, action):
    for key in ("before", "stopped", "after"):
        if run[key]["wide_joint"]["workspace_revision"] != workspace.revision:
            raise ValueError("workspace revision changed")
    index = action["cell"]
    if type(index) is not int or not 0 <= index < len(workspace.cells):
        raise ValueError("invalid cell index")
    cell = workspace.cells[index]
    points = [action["start"], action["task"]["positions"], action["q"]]
    points.extend(frame["positions"] for frame in action["frames"])
    if any(cell not in workspace.containing(q) for q in points):
        raise ValueError("samples do not stay in the declared cell")
    return index


def coverage(runs, deployment, *, installation=None):
    if not re.fullmatch("[0-9a-f]{64}", deployment):
        raise ValueError("expected deployment SHA-256")
    workspace = None
    if installation is not None:
        for key in ("device_id", "firmware", "host"):
            if not isinstance(installation.get(key), str) or not installation[key].strip():
                raise ValueError(f"missing installation {key}")
        workspace = wide.Workspace.parse(installation["workspace"], installation["host"])
        if workspace is None:
            raise ValueError("missing surveyed workspace")
    candidates, rejected = [], []
    for index, run in enumerate(runs):
        try:
            instance = _batch(run, deployment)
            if workspace and any(
                run.get(k) != installation[k] for k in ("device_id", "firmware", "host")
            ):
                raise ValueError("device or firmware mismatch")
            actions = run["actions"]
            if not isinstance(actions, list) or not actions:
                raise ValueError("no recorded actions")
        except (KeyError, TypeError, ValueError, AttributeError) as exc:
            rejected.append(dict(batch=index, reason=str(exc)))
            continue
        for number, action in enumerate(actions):
            reference = dict(batch=index, action=number, instance_id=instance)
            try:
                ident = action["task"]["id"]
                if not isinstance(ident, str) or not ident.strip():
                    raise ValueError("missing motion id")
                reference["id"] = ident
                slot, metrics = _segment(run, action)
                if workspace:
                    reference["cell"] = _sample_cell(workspace, run, action)
                reference.update(channel=slot[0], axis=slot[1], direction=slot[2], speed_j=slot[3])
                reference["source_ms"] = action["source_ms"]
                reference["capture_start_ms"] = action["frames"][0]["timestamp_ms"]
                candidates.append((reference, slot, metrics))
            except (KeyError, TypeError, ValueError, IndexError, OverflowError) as exc:
                rejected.append(dict(**reference, reason=str(exc)))

    # Do not let input order decide which channel gets a disputed motion.
    ids = Counter((r["instance_id"], r["id"]) for r, *_ in candidates)
    stamps = Counter(r["source_ms"] for r, *_ in candidates)
    starts = Counter(r["capture_start_ms"] for r, *_ in candidates)
    verified, evidence = set(), []
    sampled = [set() for _ in workspace.cells] if workspace else []
    for ref, slot, metrics in candidates:
        if (
            ids[ref["instance_id"], ref["id"]] != 1
            or stamps[ref["source_ms"]] != 1
            or starts[ref["capture_start_ms"]] != 1
        ):
            rejected.append(dict(**ref, reason="duplicate motion or capture"))
            continue
        verified.add(slot)
        if workspace:
            sampled[ref["cell"]].add(slot)
        evidence.append(dict(**ref, **metrics))

    matrix = _matrix(verified)
    return dict(
        deployment_sha256=deployment,
        scope="sampled commissioning slots only; not continuous workspace or rated speed",
        model_reference=[
            dict(axis=i, bounds=[lo, hi], unit="mm" if i == 3 else "deg", rated_per_s=rate)
            for i, (lo, hi, rate) in enumerate(model.LIMITS, 1)
        ],
        workspace_status="survey_supplied" if workspace else "unverified",
        firmware=installation["firmware"] if workspace else None,
        device_id=installation["device_id"] if workspace else None,
        workspace_revision=workspace.revision if workspace else None,
        cells=[
            dict(index=i, bounds_si=workspace.cells[i], sampled=len(slots), matrix=_matrix(slots))
            for i, slots in enumerate(sampled)
        ],
        verified=len(verified),
        possible=sum(len(row["verified"]) + len(row["missing"]) for row in matrix),
        by_channel={c: sum(s[0] == c for s in verified) for c in CHANNELS},
        matrix=matrix,
        evidence=evidence,
        rejected=rejected,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--deployment-sha256", required=True)
    parser.add_argument("--installation", type=Path)
    parser.add_argument("runs", type=Path, nargs="*")
    args = parser.parse_args()
    result = coverage(
        (json.loads(p.read_text()) for p in args.runs),
        args.deployment_sha256,
        installation=json.loads(args.installation.read_text()) if args.installation else None,
    )
    print(json.dumps(result, indent=2, allow_nan=False, ensure_ascii=False))
    if (
        result["rejected"]
        or result["verified"] != result["possible"]
        or any(cell["sampled"] != result["possible"] for cell in result["cells"])
    ):
        raise SystemExit(2)


if __name__ == "__main__":
    main()
