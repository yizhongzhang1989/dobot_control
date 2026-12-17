"""Synthetic M1 Pro observations; no ROS, socket, driver, or physical motion."""

import csv
import json
from pathlib import Path

import pytest

from dobot_control import model
from dobot_control.acceptance import coverage
from dobot_control.performance_metrics import analyze, write_report


def stroke(axis=3, displacement=12.0, duration=1.0):
    q0 = [-30.0, 70.0, 100.0, 170.0]
    goal = q0.copy()
    goal[axis - 1] += displacement
    records = []
    # Device timestamps intentionally alternate between 8 ms and 9 ms.
    for i in range(180):
        ms = 8 * i + i // 2
        t = ms / 1000
        progress = max(0.0, min((t - 0.2) / duration, 1.0))
        q = q0.copy()
        q[axis - 1] += progress * displacement
        mode = 7 if 0 < progress < 1 else 5
        velocity = [0.0] * 4
        if mode == 7:
            velocity[axis - 1] = displacement / duration
        pos = model.si(q)
        x, y, z, r = model.xyzr(model.fk(pos))
        records.append(
            dict(
                timestamp_ms=1797000000000 + ms,
                monotonic_s=5000 + t + (i % 3) * 0.0001,
                robot_mode=mode,
                positions=pos,
                velocities=model.si(velocity),
                target_positions=model.si(q),
                native_xyzr=[x * 1000, y * 1000, z * 1000, r / model.SCALE[0]],
            )
        )
    return records, model.si(goal)


def evidence_batch():
    frames, goal = stroke()
    for frame in frames:
        frame.update(robot_type=4, enabled=True)
    start, end = frames[0]["timestamp_ms"], frames[-1]["timestamp_ms"]
    state = dict(
        instance_id="fixture",
        backend="hardware",
        robot_type=4,
        control_framework="ros2_control",
        connected=True,
        feedback_generation=1,
        enabled=False,
        mode="disabled",
        errors=[],
        motion=None,
        stop_unconfirmed=False,
        recovery_required=False,
        command_generation=1,
        ros2_control=dict(armed=False, claimed=False, stopping=False),
    )
    task = dict(
        id="one",
        axis=3,
        speed_j=8,
        acc_j=5,
        positions=goal,
        kind="wide_joint",
        controller="forward_position_controller",
        status="succeeded",
        firmware_status="succeeded",
        measured_speeds=dict(source="30004", samples=150, speed_j=8, acc_j=5, override_seen=True),
    )
    action = dict(
        task=task, start=frames[0]["positions"], q=goal, frames=frames, source_ms=end - 160
    )
    return dict(
        deployment_sha256="a" * 64,
        source="physical",
        channel="dashboard",
        actions=[action],
        before=dict(state, timestamp_ms=start - 10),
        stopped=dict(state, timestamp_ms=end + 10),
        after=dict(state, timestamp_ms=end + 20),
    )


def test_deployment_matrix_separates_channels_and_rejects_disputed_ids():
    run = evidence_batch()
    revision = run["deployment_sha256"]
    empty = coverage([], revision)
    assert empty["verified"] == 0 and empty["possible"] == 146
    result = coverage([run], revision)
    assert result["by_channel"] == {"dashboard": 1, "ros2": 0}
    assert result["evidence"][0]["robust_peak_velocity"] == pytest.approx(12)
    assert result["evidence"][0]["velocity_unit"] == "mm/s"
    duplicate = coverage([run, dict(run, channel="ros2")], revision)
    assert duplicate["verified"] == 0 and len(duplicate["rejected"]) == 2
    reused = evidence_batch()
    reused["channel"] = "ros2"
    reused["actions"][0]["task"]["id"] = "other"
    reused["actions"][0]["source_ms"] += 10
    assert coverage([run, reused], revision)["verified"] == 0
    old = coverage([run], "b" * 64)
    assert old["verified"] == 0 and old["rejected"]


def test_surveyed_slots_are_not_shared_between_cells_or_installations():
    run = evidence_batch()
    installation = dict(device_id="fixture", firmware="test", host="127.0.0.1")
    run.update(installation)
    installation["workspace"] = dict(
        model="M1 Pro",
        host=run["host"],
        tool="flange",
        revision="A",
        cells_si=[
            dict(lower=model.si([-34, 60, 90, 160]), upper=model.si([-25, 75, z, 180]))
            for z in (120, 105)
        ],
    )
    for key in ("before", "stopped", "after"):
        run[key]["wide_joint"] = {"workspace_revision": "A"}
    run["actions"][0]["cell"] = 0

    def audit():
        return coverage([run], run["deployment_sha256"], installation=installation)

    report = audit()
    assert [cell["sampled"] for cell in report["cells"]] == [1, 0]
    assert report["evidence"][0]["cell"] == 0
    run["actions"][0]["cell"] = 1
    assert "declared cell" in audit()["rejected"][0]["reason"]
    run["actions"][0]["cell"] = 0
    run["after"]["wide_joint"]["workspace_revision"] = "B"
    assert "revision changed" in audit()["rejected"][0]["reason"]
    run["firmware"] = "unknown"
    assert "firmware mismatch" in audit()["rejected"][0]["reason"]


def test_unverified_batches_and_unmatched_captures_never_count():
    runs = [evidence_batch() for _ in range(8)]
    runs[0]["source"] = "loopback"
    runs[1]["after"]["control_lease"] = {"active": True}
    runs[2]["stopped"]["stop_unconfirmed"] = True
    runs[3]["actions"][0]["task"]["status"] = "aborted"
    runs[4]["actions"][0]["task"]["measured_speeds"]["override_seen"] = False
    runs[5]["actions"][0]["source_ms"] = 1
    runs[6]["actions"][0]["frames"] = []
    runs[7]["after"]["instance_id"] = "restarted"
    for run in runs:
        report = coverage([run], run["deployment_sha256"])
        assert report["verified"] == 0 and len(report["rejected"]) == 1


@pytest.mark.parametrize("axis,delta", [(3, 12.0), (3, -12.0), (1, -15.0), (2, 8.0), (4, 30.0)])
def test_device_time_units_and_actual_endpoints(axis, delta):
    frames, goal = stroke(axis, delta)
    report = analyze(frames, axis, goal)
    assert report["quality"]["accepted"]
    assert report["quality"]["max_gap_ms"] == 9
    assert report["travel"] == pytest.approx(delta)
    assert report["distance"] == pytest.approx(abs(delta))
    assert report["goal_error"] == pytest.approx(0.0)
    assert report["duration_s"] == pytest.approx(1.0, abs=0.018)
    assert report["peak_velocity"] == pytest.approx(abs(delta))
    assert report["robust_peak_velocity"] == pytest.approx(abs(delta))
    assert report["si"]["robust_peak_velocity"][axis - 1] == pytest.approx(
        abs(delta) * model.SCALE[axis - 1]
    )
    assert report["position_unit"] == ("mm" if axis == 3 else "deg")
    if axis == 3:
        assert report["tcp_robust_peak_mm_s"] == pytest.approx(abs(delta))
    if axis == 4:
        # Rotating a zero-offset flange cannot create TCP translation.
        assert report["tcp_peak_mm_s"] == pytest.approx(0.0)
    json.dumps(report, allow_nan=False)


@pytest.mark.parametrize("axis,delta", [(1, -15.0), (2, 14.0), (3, 20.0), (4, -27.0)])
def test_ticket_speed_matches_raw_report_and_never_counts_repeated_frames(axis, delta):
    from dobot_control._native import SpeedWindow

    frames, goal = stroke(axis, delta)
    window = SpeedWindow(frames[0]["timestamp_ms"], frames[0]["positions"], 10, 4)
    for i, frame in enumerate(frames[1:]):
        ratios = (10, 4) if i == 40 else (50, 50)
        sample = (frame["timestamp_ms"], frame["positions"], frame["velocities"], *ratios)
        assert window.observe(*sample)
        if i == 42:
            assert not window.observe(*sample)
    result = window.snapshot(1)
    metrics = analyze(frames, axis, goal)
    assert result["samples"] == len(frames) - 1 and result["repeated"] == 1
    assert result["override_seen"] and result["max_gap_ms"] == 9
    for key in ("peak", "robust_peak"):
        assert result[key + "_si"] == pytest.approx(metrics["si"][key + "_velocity"])


def test_outliers_not_counted_as_sustained_performance():
    frames, goal = stroke()
    frames[60]["velocities"][2] = 0.99
    frames[90]["positions"][2] += 0.002
    report = analyze(frames, 3, goal[2])
    assert report["peak_velocity"] == pytest.approx(990.0)
    assert report["robust_peak_velocity"] < 16.0
    assert report["qd_median_peak_velocity"] == pytest.approx(12.0)
    assert not report["quality"]["accepted"]
    assert set(report["quality"]["flags"]) >= {"raw_velocity_spike", "position_discontinuity"}


def test_target_does_not_masquerade_as_feedback():
    frames, goal = stroke()
    for f in frames:
        f["positions"][2] = 0.100
        f["velocities"][2] = 0.0
        f["native_xyzr"][2] = 100.0
    report = analyze(frames, 3, goal)
    assert report["travel"] == 0
    assert report["duration_s"] is None
    assert report["goal_error"] == pytest.approx(-12.0)
    assert "goal_not_reached" in report["quality"]["flags"]
    assert "no_resolved_motion" in report["quality"]["flags"]


@pytest.mark.parametrize(
    "key,value",
    [
        ("timestamps", -1),
        ("timestamp_ms", 1797000000001),
        ("timestamp_ms", 1797000900999),
        ("robot_mode", 9),
        ("jog", True),
        ("takeover_generation", 1),
        ("errors", ["fault"]),
        ("connected", False),
        ("monotonic_s", 5001.9),
        ("monotonic_s", 5000.0),
        ("positions", [0.0, 0.0, float("nan"), 1.0]),
    ],
)
def test_timestamp_alarm_or_identity_violation_fails_closed(key, value):
    frames, goal = stroke()
    if key == "timestamps":
        del frames[60]["timestamp_ms"]
    else:
        frames[60][key] = value
    with pytest.raises(ValueError):
        analyze(frames, 3, goal)


def test_repeat_frame_cannot_boost_rate_and_raw_csv_preserves_it(tmp_path):
    frames, goal = stroke()
    frames.insert(32, dict(frames[31], monotonic_s=frames[31]["monotonic_s"] + 0.001))
    result = analyze(frames, 3, goal[2], label="test / <script>alert(1)</script>")
    assert result["quality"]["duplicates"] == 1 and result["sample_count"] == 180
    assert not result["quality"]["accepted"]
    paths = write_report(tmp_path, frames, result)
    html = Path(paths["html"]).read_text()
    assert html.count("<svg") == 3 and "<script>" not in html
    with open(paths["csv"]) as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == len(frames)
    assert float(rows[-1]["j3_m"]) == pytest.approx(0.112)
    assert float(rows[50]["j3_m_s"]) == pytest.approx(0.012)
    with pytest.raises(FileExistsError):
        write_report(tmp_path, frames, result)


def test_duration_requires_baselines_and_well_sampled_motion():
    frames, goal = stroke(duration=0.018)
    assert "motion_too_short_for_speed_estimate" in analyze(frames, 3, goal)["quality"]["flags"]
    frames, goal = stroke()
    assert "missing_idle_window" in analyze(frames[35:], 3, goal)["quality"]["flags"]


def test_wrong_report_or_multiple_segments_rejected(tmp_path):
    frames, goal = stroke()
    report = analyze(frames, 3, goal)
    frames[80]["robot_mode"] = 5
    assert "multiple_motion_windows" in analyze(frames, 3, goal)["quality"]["flags"]
    with pytest.raises(ValueError, match="do not match"):
        write_report(tmp_path, frames, report)


def test_opposite_velocity_direction_is_not_a_valid_peak_comparison():
    frames, goal = stroke()
    for f in frames:
        f["velocities"][2] *= -1
    report = analyze(frames, 3, goal)
    assert report["qd_integrated_travel"] < 0 < report["travel"]
    assert "integrated_velocity_disagrees" in report["quality"]["flags"]


def test_tcp_spike_is_not_promoted_to_a_record():
    frames, goal = stroke()
    frames[36]["native_xyzr"][1] += 15.0
    report = analyze(frames, 3, goal)
    assert report["tcp_peak_mm_s"] > 1000
    assert report["tcp_robust_peak_mm_s"] == pytest.approx(12.0)
    assert "tcp_joint_mismatch" in report["quality"]["flags"]


def test_late_duplicate_cannot_hide_an_outage():
    frames, goal = stroke()
    frames.append(dict(frames[-1], monotonic_s=frames[-1]["monotonic_s"] + 0.2))
    with pytest.raises(ValueError, match="feedback gap"):
        analyze(frames, 3, goal)


def test_summary_ranks_only_valid_strokes_by_mode_and_axis(tmp_path):
    from dobot_control.performance_metrics import write_summary

    reports = []
    for index, (mode, axis, delta) in enumerate(
        [
            ("hardware", 3, 8.0),
            ("hardware", 3, -20.0),
            ("hardware", 3, 110.0),
            ("sim", 3, 88.0),
            ("hardware", 2, 16.0),
            ("sim", 4, 55.0),
        ]
    ):
        frames, goal = stroke(axis, delta)
        if index in (2, 5):
            frames[78]["velocities"][axis - 1] = 450.0
        m = analyze(frames, axis, goal)
        m.update(
            speed_j=20.0,
            acc_j=10,
            name=f"<series {index}>",
            run_index=index,
            report_path=f"run {index}/report.html",
            mode=mode,
        )
        write_report(tmp_path / f"run {index}", frames, m)
        reports.append(m)
    output = write_summary(tmp_path, reports)
    summary = json.loads(Path(output["json"]).read_text())
    assert summary["segments"] == reports
    axes = {(r["mode"], r["axis"]): r for r in summary["axes"]}
    assert axes["hardware", 3]["accepted"] == 2
    assert axes["hardware", 3]["segments"] == 3
    assert axes["hardware", 3]["max_travel"] == pytest.approx(20)
    assert axes["hardware", 3]["robust_pct"] == pytest.approx(2.0)
    assert axes["sim", 3]["robust_pct"] == pytest.approx(8.8)
    assert axes["sim", 4]["robust_pct"] is None
    assert axes["hardware", 2]["velocity_unit"] == "deg/s"
    page = Path(output["html"]).read_text()
    assert "&lt;series 0&gt;" in page and 'href="run%200/report.html"' in page
    with open(output["csv"]) as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == 6 and rows[2]["accepted"] == "False"
    assert float(rows[1]["travel"]) == pytest.approx(-20)
    with pytest.raises(FileExistsError):
        write_summary(tmp_path, reports)


@pytest.mark.parametrize(
    "bad", ["../outside/summary.html", "/etc/file", "https://example.invalid/other"]
)
def test_summary_refuses_external_paths(bad, tmp_path):
    from dobot_control.performance_metrics import write_summary

    frames, goal = stroke()
    r = analyze(frames, 3, goal)
    r.update(speed_j=1, acc_j=1, mode="sim", name="test", run_index=4, report_path=bad)
    with pytest.raises(ValueError, match="within"):
        write_summary(tmp_path, [r])
