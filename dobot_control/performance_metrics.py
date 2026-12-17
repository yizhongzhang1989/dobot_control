"""Offline analysis of one M1 Pro joint move; no ROS or robot connection."""

import csv
import html
import json
import math
from urllib.parse import quote
from pathlib import Path

import numpy as np

from . import model


def _records(frames):
    if not isinstance(frames, (list, tuple)) or len(frames) < 12:
        raise ValueError("Need one motion with stationary feedback before and after it")
    rows, duplicates = [], 0
    for index, frame in enumerate(frames):
        try:
            stamp, host = frame["timestamp_ms"], frame["monotonic_s"]
            mode = frame["robot_mode"]
            if type(stamp) is not int or not 0 < stamp < 2**53:
                raise ValueError("invalid device timestamp")
            if type(host) not in (int, float) or not math.isfinite(host) or host < 0:
                raise ValueError("invalid host timestamp")
            if (
                type(mode) is not int
                or mode not in (5, 7)
                or frame.get("errors")
                or frame.get("connected", True) is not True
                or frame.get("enabled", True) is not True
                or frame.get("robot_type", 4) not in (2, 4)
                or any(frame.get(key) for key in ("paused", "jog", "drag", "user", "tool"))
            ):
                raise ValueError("alarm, unexpected controller mode, robot or coordinate frame")
            for key in ("robot_type", "feedback_generation", "takeover_generation"):
                if frame.get(key) != frames[0].get(key):
                    raise ValueError("robot, connection or ownership changed")
            row = (
                stamp,
                host,
                mode,
                model.vector(frame["positions"]),
                model.vector(frame["velocities"]),
                model.vector(frame["target_positions"]),
                model.vector(frame["native_xyzr"]),
            )
            if index and host <= frames[index - 1]["monotonic_s"]:
                raise ValueError("host monotonic time did not advance")
            if rows:
                dt = stamp - rows[-1][0]
                if dt < 0 or host - frames[index - 1]["monotonic_s"] > 0.12:
                    raise ValueError("timestamp rollback or feedback gap over 120 ms")
                repeated = dt == 0 or (
                    index >= 2
                    and frames[index - 1]["timestamp_ms"] == frames[index - 2]["timestamp_ms"]
                )
                if repeated and host - rows[-1][1] > 0.5:
                    raise ValueError("feedback frozen over 500 ms")
                if dt > 120 and (not repeated or abs(host - rows[-1][1] - dt / 1000) >= 0.04):
                    raise ValueError("device time jump without matching repeated frames")
                if dt == 0:
                    if row[2:] != rows[-1][2:]:
                        raise ValueError("different observations share a device timestamp")
                    duplicates += 1
                    continue
            rows.append(row)
        except (KeyError, TypeError, ValueError, OverflowError) as exc:
            raise ValueError(f"Invalid feedback frame {index}: {exc}") from exc
    if len(rows) < 12:
        raise ValueError("Too few distinct feedback samples")
    return rows, duplicates


def _median3(data):
    """Median filter on the time dimension. A single impulse cannot define the peak."""
    return np.median(np.stack((data[:-2], data[1:-1], data[2:])), axis=0)


def _speeds(t, q, tcp):
    # The ~8 ms frame interval is quantized. Take actual time differences,
    # not a nominal frequency. Four intervals ≈ 32 ms on the 30004 stream.
    def secant(values, n):
        return (values[n:] - values[:-n]) / (t[n:] - t[:-n])[:, None]

    filtered_q = _median3(q)
    filtered_xyz = _median3(tcp[:, :3])
    span = (t[5:-1] - t[1:-5])[:, None]
    return (
        secant(q, 1),
        (filtered_q[4:] - filtered_q[:-4]) / span,
        np.linalg.norm(secant(tcp[:, :3], 1), axis=1),
        np.linalg.norm((filtered_xyz[4:] - filtered_xyz[:-4]) / span, axis=1),
    )


def analyze(frames, axis, target, *, label=""):
    """Measure a single stroke. axis=1..4, target in SI (one value or four joints)."""
    if type(axis) is not int or not 1 <= axis <= 4 or not isinstance(label, str):
        raise ValueError("axis must be a J1..J4 integer and label must be a string")
    i = axis - 1
    if type(target) in (int, float):
        target = model.vector([target], 1)[0]
        if not model.BOUNDS[i][0] <= target <= model.BOUNDS[i][1]:
            raise ValueError("target outside M1 Pro bounds")
        requested = None
    else:
        requested = model.checked(target)
        target = requested[i]
    rows, duplicates = _records(frames)
    stamps, host, modes, q, qd, wanted, tcp = (
        np.asarray(column, dtype=float) for column in zip(*rows)
    )
    t = (stamps - stamps[0]) * 0.001
    dt = np.diff(stamps)
    lag = (host - host[0]) - t
    flags = []
    if np.max(np.abs(lag)) >= 0.12:
        raise ValueError("arrival and device time differ by at least 120 ms")
    if not 6 <= np.median(dt) <= 11 or np.max(dt) > 20:
        flags.append("irregular_device_sampling")
    if np.max(np.diff(host)) > 0.04 or np.ptp(lag) > 0.04:
        flags.append("arrival_jitter")
    if duplicates:
        flags.append("duplicate_samples")
    # Do not take the target as a substitute for either endpoint.
    first = t <= 0.100
    last = t >= t[-1] - 0.100
    if np.any(first & last) or any(
        np.sum(mask) < 8 or np.any(modes[mask] != 5) for mask in (first, last)
    ):
        flags.append("missing_idle_window")
    tolerance = np.asarray(model.TOL)
    start = np.median(q[first], axis=0)
    end = np.median(q[last], axis=0)
    if any(np.any(np.ptp(q[mask], axis=0) > tolerance) for mask in (first, last)):
        flags.append("unsettled_endpoint")
    goal = start.copy() if requested is None else np.asarray(requested)
    goal[i] = target
    if np.any(np.abs(end - goal) > tolerance):
        flags.append("goal_not_reached")
    if np.any(np.abs(np.median(wanted[last], axis=0) - goal) > tolerance):
        flags.append("firmware_target_mismatch")
    if np.any(q < np.array(model.BOUNDS)[:, 0]) or np.any(q > np.array(model.BOUNDS)[:, 1]):
        flags.append("outside_command_bounds")
    k = model.SCALE[i]
    position = q[:, i] / k
    speed = qd[:, i] / k
    start_abs, finish = float(start[i] / k), float(end[i] / k)
    travel = finish - start_abs
    sign = 1 if target >= start[i] else -1
    noise = max(float(np.ptp(position[first])), float(np.ptp(position[last])))
    eps = max(noise * 2, model.TOL[i] / k * 0.02)
    # Count only reversals larger than the noise band in the integrated distance.
    denoised = _median3(position)
    points = [start_abs]
    for v in denoised:
        if abs(v - points[-1]) > eps:
            points.append(float(v))
    distance = sum(abs(b - a) for a, b in zip(points, points[1:])) + abs(points[-1] - finish)
    if distance - abs(travel) > max(0.03 * abs(travel), 2 * model.TOL[i] / k):
        flags.append("reversal_or_overshoot")
    active = np.flatnonzero(modes == 7)
    if active.size == 0:
        flags.append("no_running_feedback")
    elif np.any(modes[active[0] : active[-1] + 1] != 7):
        flags.append("multiple_motion_windows")
    crosses = np.flatnonzero(sign * (denoised - start_abs) > eps)
    remaining = np.flatnonzero(sign * (finish - denoised) > eps)
    duration = None
    if travel * sign <= max(2 * eps, model.TOL[i] / k) or not len(crosses) or not len(remaining):
        flags.append("no_resolved_motion")
    else:
        # Bracket the first and last displacement with one sample on each side.
        a = int(crosses[0])
        b = int(remaining[-1]) + 2
        if b - a < 5:
            flags.append("motion_too_short_for_speed_estimate")
        if b > a:
            duration = float(t[b] - t[a])
    raw_q, smoothed_q, raw_tcp, smoothed_tcp = _speeds(t, q, tcp)
    peak = float(np.max(np.abs(speed)))
    robust = float(np.max(np.abs(smoothed_q[:, i])) / k)
    qd_median_peak = float(np.max(np.abs(_median3(speed))))
    speed_noise = float(np.max(np.abs(speed[first | last])))
    qd_travel = float(np.sum(0.5 * (speed[:-1] + speed[1:]) * np.diff(t)))
    if abs(qd_travel - travel) > max(
        0.2 * abs(travel), 0.002 * float(np.max(dt)) * peak, 2 * model.TOL[i] / k
    ):
        flags.append("integrated_velocity_disagrees")
    # A TCP spike alone can produce a false record regardless of QDActual.
    # The firmware is configured for the nominal flange (User 0, Tool 0).
    a, b = q[:, 0], q[:, 0] + q[:, 1]
    expected = np.column_stack(
        (200 * (np.cos(a) + np.cos(b)), 200 * (np.sin(a) + np.sin(b)), 1000 * q[:, 2])
    )
    yaw_error = np.radians(tcp[:, 3]) - b - q[:, 3]
    if (
        np.any(np.abs(tcp[:, :3] - expected) > [2.0, 2.0, 1.0])
        or np.max(np.abs(np.arctan2(np.sin(yaw_error), np.cos(yaw_error)))) > 0.01
    ):
        flags.append("tcp_joint_mismatch")
    # A speed spike cannot pass as a validated sustained velocity.
    if abs(qd_median_peak - robust) > max(0.30 * robust, 2 * speed_noise, 0.01):
        flags.append("velocity_sources_disagree")
    if peak > max(robust * 1.5, robust + 2 * speed_noise, 0.02):
        flags.append("raw_velocity_spike")
    if np.max(np.abs(raw_q[:, i])) / k > max(robust * 1.9, robust + 4 * speed_noise, 0.02):
        flags.append("position_discontinuity")
    if peak > model.LIMITS[i][2] * 1.1 or robust > model.LIMITS[i][2] * 1.1:
        flags.append("speed_exceeds_reference_spec")
    return dict(
        label=label,
        axis=axis,
        position_unit="mm" if axis == 3 else "deg",
        velocity_unit="mm/s" if axis == 3 else "deg/s",
        start=start_abs,
        end=finish,
        target=float(target / k),
        travel=travel,
        distance=distance,
        goal_error=float((end[i] - target) / k),
        peak_velocity=peak,
        robust_peak_velocity=robust,
        qd_median_peak_velocity=qd_median_peak,
        qd_idle_noise_peak=speed_noise,
        qd_integrated_travel=qd_travel,
        position_peak_velocity=float(np.max(np.abs(raw_q[:, i])) / k),
        tcp_peak_mm_s=float(np.max(raw_tcp)),
        tcp_robust_peak_mm_s=float(np.max(smoothed_tcp)),
        duration_s=duration,
        mean_velocity=abs(travel) / duration if duration else None,
        running_duration_s=float(t[min(active[-1] + 1, len(t) - 1)] - t[active[0]])
        if active.size
        else None,
        capture_duration_s=float(t[-1]),
        sample_count=len(t),
        si=dict(
            start=start.tolist(),
            end=end.tolist(),
            target=goal.tolist(),
            travel=(end - start).tolist(),
            goal_error=(end - goal).tolist(),
            peak_velocity=np.max(np.abs(qd), axis=0).tolist(),
            robust_peak_velocity=np.max(np.abs(smoothed_q), axis=0).tolist(),
        ),
        quality=dict(
            accepted=not flags,
            flags=flags,
            duplicates=duplicates,
            period_ms=float(np.median(dt)),
            max_gap_ms=float(np.max(dt)),
            sample_rate_hz=float((len(t) - 1) / t[-1]),
            max_receive_gap_ms=float(np.max(np.diff(host)) * 1000),
            arrival_spread_ms=float(np.ptp(lag) * 1000),
        ),
    )


def _chart(traces, title):
    values = np.concatenate([y for _, y, _, _ in traces])
    low, high = float(np.min(values)), float(np.max(values))
    margin = max((high - low) * 0.08, 1e-6)
    low -= margin
    high += margin
    end = max(float(t[-1]) for t, _, _, _ in traces)
    parts = [f'<h2>{title}</h2><svg viewBox="0 0 900 250" role="img" aria-label="{title}">']
    for i in range(5):
        y = 20 + 45 * i
        parts.append(
            f'<path stroke="#dce7ed" d="M92 {y}H868"/><text x="84" y="{y + 4}" text-anchor="end">{high - (high - low) * i / 4:.4g}</text>'
        )
        x = 92 + 194 * i
        parts.append(f'<text x="{x}" y="220" text-anchor="middle">{end * i / 4:.3f}</text>')
    for t, y, color, _ in traces:
        coords = " ".join(
            f"{92 + 776 * float(a) / end:.2f},{20 + 180 * (high - float(b)) / (high - low):.2f}"
            for a, b in zip(t, y)
        )
        parts.append(
            f'<polyline fill="none" stroke="{color}" stroke-width="1.8" points="{coords}"/>'
        )
    parts.append('<text x="480" y="245" text-anchor="middle">设备相对时间 / s</text></svg>')
    parts.extend(f'<span style="color:{color}">● {name}　</span>' for _, _, color, name in traces)
    return "".join(parts)


def _html(rows, metrics):
    stamps, _, _, q, qd, wanted, tcp = (np.asarray(column, dtype=float) for column in zip(*rows))
    t = (stamps - stamps[0]) * 0.001
    i = metrics["axis"] - 1
    scale = model.SCALE[i]
    unit = metrics["position_unit"]
    vel = metrics["velocity_unit"]
    _, smooth, linear, lin_smooth = _speeds(t, q, tcp)
    quality = metrics["quality"]
    status = "采样检查通过" if quality["accepted"] else "需复核：" + ", ".join(quality["flags"])
    a, b = "#087761", "#bb4b19"
    cards = [
        ("净行程", metrics["travel"], unit),
        ("终点偏差", metrics["goal_error"], unit),
        ("运动时长", metrics["duration_s"], "s"),
        ("位置稳健峰速", metrics["robust_peak_velocity"], vel),
        ("QDActual 原始峰速", metrics["peak_velocity"], vel),
        ("TCP 稳健峰速", metrics["tcp_robust_peak_mm_s"], "mm/s"),
    ]
    body = "".join(
        f"<article>{label}<strong>{'—' if value is None else format(value, '.5g')} {suffix}</strong></article>"
        for label, value, suffix in cards
    )
    plots = [
        _chart(
            [(t, wanted[:, i] / scale, b, "固件参考"), (t, q[:, i] / scale, a, "实际反馈")],
            f"J{i + 1} 位置 / {unit}",
        ),
        _chart(
            [
                (t, qd[:, i] / scale, b, "QDActual"),
                (t[3:-3], smooth[:, i] / scale, a, "位置差分 · 四个采样间隔"),
            ],
            f"J{i + 1} 速度 / {vel}",
        ),
        _chart(
            [(t[1:], linear, b, "单间隔差分"), (t[3:-3], lin_smooth, a, "稳健差分")],
            "TCP 平移速度 / mm/s",
        ),
    ]
    report = html.escape(json.dumps(metrics, indent=2, ensure_ascii=False, allow_nan=False))
    return f"""<!doctype html><html lang="zh-CN"><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>M1 Pro · J{i + 1} 单段性能</title>
<style>body{{max-width:960px;margin:3vw auto;padding:0 3%;color:#17344d;font:16px system-ui}}
h2{{font-size:19px;margin:30px 0 0}}section{{display:flex;flex-wrap:wrap;gap:8px}}
article{{flex:1 0 240px;padding:14px;background:#eff5fa}}strong{{display:block;font-size:22px}}
svg{{display:block;width:100%;font-size:13px;fill:#41586e}}pre{{overflow:auto}}aside{{overflow-wrap:anywhere;color:{a if quality["accepted"] else b}}}
details{{margin-top:24px}}</style>
<h1>M1 Pro · J{i + 1} 单段性能</h1><p>{html.escape(metrics["label"])}</p>
<aside>{html.escape(status)}</aside>
<p>设备采样 {metrics["sample_count"]} 帧 · {quality["sample_rate_hz"]:.1f} Hz · 最大设备间隔 {quality["max_gap_ms"]:.1f} ms</p>
<section>{body}</section>{"".join(plots)}
<details><summary>完整指标和质量检查</summary><pre>{report}</pre></details>
<p>基于控制器反馈；单段峰速不等于额定极限，终点偏差不是外部计量的绝对精度。稳健峰速会平滑短促变化。</p></html>"""


def write_report(directory, frames, metrics):
    """Write a self-contained HTML chart and the original, unfiltered SI samples."""
    rows, _ = _records(frames)
    calculated = analyze(frames, metrics["axis"], metrics["si"]["target"], label=metrics["label"])
    if any(metrics.get(key) != value for key, value in calculated.items()):
        raise ValueError("Metrics and samples do not match")
    page = _html(rows, metrics)
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    paths = {"csv": directory / "feedback.csv", "html": directory / "report.html"}
    if any(p.exists() for p in paths.values()):
        raise FileExistsError("Choose a new capture directory")
    with paths["csv"].open("x", encoding="utf-8", newline="") as dest:
        writer = csv.writer(dest)
        writer.writerow(
            [
                "timestamp_ms",
                "monotonic_s",
                "robot_mode",
                *(f"j{n}_{unit}" for n, unit in enumerate(("rad", "rad", "m", "rad"), 1)),
                *(f"j{n}_{unit}_s" for n, unit in enumerate(("rad", "rad", "m", "rad"), 1)),
                *(f"target_j{n}_{unit}" for n, unit in enumerate(("rad", "rad", "m", "rad"), 1)),
                "tcp_x_mm",
                "tcp_y_mm",
                "tcp_z_mm",
                "tcp_r_deg",
            ]
        )
        for f in frames:
            writer.writerow(
                [
                    f["timestamp_ms"],
                    f["monotonic_s"],
                    f["robot_mode"],
                    *f["positions"],
                    *f["velocities"],
                    *f["target_positions"],
                    *f["native_xyzr"],
                ]
            )
    with paths["html"].open("x", encoding="utf-8") as dest:
        dest.write(page)
    return {k: str(v) for k, v in paths.items()}


def _detail_path(directory, path):
    if not isinstance(path, (str, Path)) or not str(path).strip():
        raise ValueError("Expected a relative report path")
    path = Path(path)
    if (
        path.is_absolute()
        or ".." in path.parts
        or ":" in str(path)
        or "\\" in str(path)
        or not (directory / path).resolve().is_relative_to(directory.resolve())
    ):
        raise ValueError("Details must stay within the report directory")
    if path.suffix.lower() != ".html":
        path = path / "report.html"
    return path.as_posix()


def _summary_row(directory, report):
    axis = report["axis"]
    n = report["run_index"]
    mode = report["mode"]
    quality = report["quality"]
    if (
        type(axis) is not int
        or not 1 <= axis <= 4
        or type(n) is not int
        or n < 0
        or mode not in ("hardware", "sim")
        or not isinstance(report["name"], str)
        or not isinstance(quality, dict)
        or type(quality.get("accepted")) is not bool
        or not isinstance(quality.get("flags"), list)
        or quality["accepted"] == bool(quality["flags"])
    ):
        raise ValueError("Invalid run identity or inconsistent quality verdict")
    for key in ("speed_j", "acc_j"):
        if type(report[key]) not in (int, float) or not 0 < report[key] <= 100:
            raise ValueError("Expected a command percentage in (0,100]")
    if report["velocity_unit"] != ("mm/s" if axis == 3 else "deg/s"):
        raise ValueError("Joint velocity unit mismatch")
    reference = model.LIMITS[axis - 1][2]
    keys = (
        "run_index",
        "mode",
        "axis",
        "name",
        "speed_j",
        "acc_j",
        "start",
        "end",
        "travel",
        "position_unit",
        "goal_error",
        "duration_s",
        "peak_velocity",
        "robust_peak_velocity",
        "velocity_unit",
        "tcp_robust_peak_mm_s",
        "sample_count",
    )
    return dict(
        {key: report[key] for key in keys},
        reference_velocity=reference,
        raw_pct=100 * report["peak_velocity"] / reference,
        robust_pct=100 * report["robust_peak_velocity"] / reference,
        accepted=quality["accepted"],
        override_seen=report.get("override_seen"),
        flags="/".join(quality["flags"]),
        report_path=_detail_path(directory, report["report_path"]),
    )


def _comparison(rows):
    axes = []
    for mode in ("hardware", "sim"):
        for axis in range(1, 5):
            items = [s for s in rows if s["axis"] == axis and s["mode"] == mode]
            if not items:
                continue
            valid = [s for s in items if s["accepted"]]
            first = items[0]
            axes.append(
                dict(
                    mode=mode,
                    axis=axis,
                    segments=len(items),
                    accepted=len(valid),
                    velocity_unit=first["velocity_unit"],
                    position_unit=first["position_unit"],
                    reference_velocity=first["reference_velocity"],
                    max_travel=max((abs(s["travel"]) for s in valid), default=None),
                    peak_velocity=max((s["peak_velocity"] for s in valid), default=None),
                    robust_peak_velocity=max(
                        (s["robust_peak_velocity"] for s in valid), default=None
                    ),
                    robust_pct=max((s["robust_pct"] for s in valid), default=None),
                )
            )
    return axes


def _summary_html(rows, axes):
    modes = {"hardware": "真机", "sim": "仿真"}

    def fmt(value, suffix=""):
        return "—" if value is None else format(value, ".5g") + suffix

    def bar(value):
        return (
            f'<meter min="0" max="100" value="{min(100, value)}"></meter>'
            if value is not None
            else ""
        )

    cards = []
    for a in axes:
        vel = a["velocity_unit"]
        cards.append(f"""<article><h3>{modes[a["mode"]]} · J{a["axis"]}</h3>
        <strong>{fmt(a["robust_peak_velocity"], " " + vel)}</strong> 稳健峰值<br>
        {bar(a["robust_pct"])} {fmt(a["robust_pct"], "%")} / 参考 {a["reference_velocity"]} {vel}
        <p>QDActual 原始峰值 {fmt(a["peak_velocity"], " " + vel)}<br>
        最大单段行程 {fmt(a["max_travel"], " " + a["position_unit"])} · 通过 {a["accepted"]}/{a["segments"]} 段</p></article>""")
    detail = []
    for s in rows:
        link = html.escape(quote(s["report_path"], safe="/"))
        status = "通过" if s["accepted"] else "待复核 · " + html.escape(s["flags"])
        override = {True: "捕获", False: "未捕获", None: "未记录"}[s["override_seen"]]
        v = s["velocity_unit"]
        detail.append(f"""<tr data-axis="{s["axis"]}" data-mode="{s["mode"]}" data-ok="{int(s["accepted"])}">
        <td>{s["run_index"]}</td><td>{modes[s["mode"]]} · J{s["axis"]}</td>
        <td><a href="{link}">{html.escape(s["name"]) or "明细"} ↗</a></td>
        <td>{s["speed_j"]}% / {s["acc_j"]}%<br>倍率回读：{override}</td><td>{fmt(s["travel"], " " + s["position_unit"])}</td>
        <td>{fmt(s["duration_s"], " s")}</td>
        <td>{fmt(s["peak_velocity"], " " + v)}<br>{fmt(s["raw_pct"], "%")}</td>
        <td><b>{fmt(s["robust_peak_velocity"], " " + v)}</b><br>{fmt(s["robust_pct"], "%")}</td>
        <td>{fmt(s["tcp_robust_peak_mm_s"], " mm/s")}</td>
        <td>{fmt(s["goal_error"], " " + s["position_unit"])}</td><td class="verdict">{status}</td></tr>""")
    return (
        """<!doctype html><html lang="zh-CN"><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1"><title>M1 Pro 单段性能对比</title>
<style>body{font:15px system-ui;margin:2.5vw;color:#152f47;background:#f3f6f9}
h3{margin:0 0 .7em}h2{font-size:20px;margin-top:28px}a{color:#195bc0}
section{display:grid;grid-template-columns:repeat(auto-fit,minmax(245px,1fr));gap:12px}
article{padding:20px;background:white;border-radius:10px}strong{font-size:22px;color:#006654}
meter{width:42%;height:20px;vertical-align:middle}table{border-collapse:collapse;background:white;width:100%}
td,th{text-align:left;padding:12px 9px;border-bottom:1px solid #dce7ed;white-space:nowrap}
th{background:#173a54;color:white}td.verdict{overflow-wrap:anywhere;white-space:normal;min-width:110px}
tr[data-ok="0"]{background:#fff5df;color:#92440e}select{margin:0 14px 12px 4px;padding:5px}
div{overflow-x:auto}small{color:#455870}</style>
<h1>M1 Pro · 运动性能对比</h1>
<p>总览只计入采样检查通过的单段数据，各列独立取最大值。实机与仿真分开统计。</p>
<section>"""
        + "".join(cards)
        + """</section>
<h2>单段明细</h2>
<label>模式<select id="mode"><option value="">全部</option><option value="hardware">真机</option><option value="sim">仿真</option></select></label>
<label>轴<select id="axis"><option value="">全部</option><option value="1">J1</option><option value="2">J2</option><option value="3">J3</option><option value="4">J4</option></select></label>
<label>采样检查<select id="ok"><option value="">全部</option><option value="1">通过</option><option value="0">待复核</option></select></label>
<a href="summary.csv">CSV</a> · <a href="summary.json">JSON</a>
<div><table><thead><tr><th>序号</th><th>设备</th><th>报告</th><th>SpeedJ / AccJ</th>
<th>净行程</th><th>运动时长</th><th>原始峰值 / 占比</th><th>稳健峰值 / 占比</th>
<th>TCP 稳健峰值</th><th>终点偏差</th><th>采样检查</th></tr></thead><tbody>"""
        + "".join(detail)
        + """</tbody></table></div>
<p>速度占比 = 该轴测得的速度 / 产品规格参考上限。SpeedJ 与 AccJ 是命令比例，不等于上述占比。
QDActual 原始峰速保留噪声，稳健峰速取实际位置经三点中值滤波后的四间隔差分峰值，可能低估短峰。</p>
<small>仅表示所测路径和负载下的反馈，不能认定机械极限、停止裕量或绝对精度。参考上限取自项目 model.LIMITS，来源见资料记录。</small>
<script>const pickers=[...document.querySelectorAll('select')];
for(const field of pickers)field.onchange=()=>{for(const row of document.querySelectorAll('tbody tr'))
row.hidden=pickers.some(p=>p.value&&row.dataset[p.id]!==p.value);};</script></html>"""
    )


def write_summary(directory, reports):
    """Group stroke metrics by real/sim and joint; never rank suspect segments."""
    directory = Path(directory)
    if not isinstance(reports, (tuple, list)) or not reports:
        raise ValueError("No strokes to compare")
    rows = [_summary_row(directory, r) for r in reports]
    axes = _comparison(rows)
    raw = json.dumps(
        dict(axes=axes, segments=reports), ensure_ascii=False, indent=2, allow_nan=False
    )
    page = _summary_html(rows, axes)
    paths = {kind: directory / ("summary." + kind) for kind in ("html", "csv", "json")}
    directory.mkdir(parents=True, exist_ok=True)
    if any(p.exists() for p in paths.values()):
        raise FileExistsError("Choose a new summary directory")
    with paths["csv"].open("x", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        for row in rows:
            name = row["name"]
            if name.lstrip().startswith(("=", "+", "-", "@")):
                row["name"] = "'" + name
            writer.writerow(row)
    for key, body in (("html", page), ("json", raw)):
        with paths[key].open("x", encoding="utf-8") as stream:
            stream.write(body + "\n")
    return {key: str(path) for key, path in paths.items()}
