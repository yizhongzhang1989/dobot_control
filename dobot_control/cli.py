"""Read-only M1 Pro commissioning check. No toolkit or ROS needed."""

import argparse
import ipaddress
import json
import socket
import time

from . import model, protocol
from .protocol import compatible, idle


def diagnose(host, count):
    host = str(ipaddress.IPv4Address(host))
    if not 2 <= count <= 5000:
        raise ValueError("frames must be in 2..5000")
    stamps = []
    previous = None
    last_new = last_packet = None
    consistent = True
    started = time.monotonic()
    with socket.create_connection((host, 30004), 1.0) as sock:
        for _ in range(count):
            packet = protocol.read_frame(sock)
            now = time.monotonic()
            sample = protocol.decode(packet)
            stamp = sample["timestamp_ms"]
            if stamps:
                delta = stamp - stamps[-1]
                if now - last_packet >= 0.12 or delta < 0:
                    raise ValueError("invalid feedback time sequence")
                if not delta and previous != packet:
                    raise ValueError("feedback changed without advancing source time")
                if not delta or last_packet != last_new:
                    if now - last_new > 0.5:
                        raise ValueError("source_timestamp_frozen over 500 ms")
                    if delta and abs(now - last_new - delta / 1000) >= 0.04:
                        raise ValueError("invalid feedback time sequence")
                elif delta > 120:
                    raise ValueError("invalid feedback time sequence")
            if not stamps or stamp != stamps[-1]:
                last_new = now
            last_packet, previous = now, packet
            if not stamps:
                first = sample
            elif sample["robot_type"] != first["robot_type"]:
                raise ValueError("robot type changed during observation")
            consistent = consistent and (
                idle(sample)
                and compatible(sample)
                and sample["robot_mode"] == first["robot_mode"]
                and model.near(first["positions"], sample["positions"])
            )
            stamps.append(stamp)
    result = dict(
        scope="read_only",
        host=host,
        feedback=sample,
        frames=count,
        elapsed_s=round(time.monotonic() - started, 3),
        period_ms=(stamps[-1] - stamps[0]) / (count - 1),
        max_gap_ms=max(b - a for a, b in zip(stamps, stamps[1:])),
        native_joints=model.native(sample["positions"]),
        blockers=[],
    )
    if not consistent:
        result["blockers"].append(
            "not stationary and idle with valid frames throughout observation"
        )
    if not compatible(sample):
        result["blockers"].append("unexpected TCP or coordinate frames")
    reference = model.feedback_reference(model.start_positions(sample))
    result["reference_joints"] = model.native(reference)
    for name, value, (lo, hi, _) in zip(model.NAMES, reference, model.BOUNDS):
        if not lo <= value <= hi:
            result["blockers"].append(f"{name} outside command envelope [{lo:.5g}, {hi:.5g}] SI")
    dashboard, failures = protocol.read_dashboard(host)
    result.update(dashboard=dashboard, dashboard_errors=failures)
    if "RobotMode" in dashboard:
        result["dashboard_mode"] = dashboard["RobotMode"]
    result["blockers"].extend(protocol.dashboard_issues(sample, dashboard, failures))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="192.168.1.6")
    parser.add_argument("--frames", type=int, default=125)
    args = parser.parse_args()
    try:
        report = diagnose(args.host, args.frames)
    except (ValueError, OSError) as exc:
        report = dict(scope="read_only", blockers=[str(exc)])
    print(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False))
    return 2 if report["blockers"] else 0


if __name__ == "__main__":
    raise SystemExit(main())
