"""Stationary SCARA calibration: fit and check independent measured poses, never move.

All geometry is in metres, radians and base-frame xyzw quaternions. Session methods
are called under the controller's transaction lock, after the controller availability checks.
"""

from collections import deque
import copy
import csv
import json
import math
import os
from pathlib import Path
import tempfile
import time
import uuid

import numpy as np
from robot_application_toolkit.motion_planning import matrix_pose
from robot_application_toolkit.tcp_calibration import flange_from_state
from robot_application_toolkit.tcp_configuration import IDENTITY, TcpConfiguration, model_binding

from . import model as arm


def _number(value, limit, field):
    if type(value) not in (float, int) or not math.isfinite(value) or abs(value) > limit:
        raise ValueError(f"{field} must be finite and within ±{limit} m")
    return float(value)


def _metrics(residual):
    errors = np.linalg.norm(residual, axis=1)
    return dict(
        count=len(errors),
        residual_vectors_m=residual.tolist(),
        errors_m=errors.tolist(),
        rms_m=float(np.sqrt(np.mean(errors**2))) if len(errors) else None,
        max_m=float(np.max(errors)) if len(errors) else None,
    )


def _fit_roles(samples):
    if not isinstance(samples, list) or not all(
        isinstance(s, dict) and s.get("role") in ("fit", "validation") for s in samples
    ):
        raise ValueError("Choose fit or validation for each sample")
    fit = np.array([s["role"] == "fit" for s in samples], dtype=bool)
    if fit.sum() < 3:
        raise ValueError("至少需要三个独立的拟合样本，验证点不参与拟合")
    return fit


def _evaluate(residuals, fit, tolerance_m, reason="", **details):
    training = _metrics(residuals[fit])
    validation = _metrics(residuals[~fit])
    if not reason:
        if not validation["count"]:
            reason = "需要至少一个未参与拟合的独立验证点"
        elif training["max_m"] > tolerance_m:
            reason = "拟合最大残差超过容差"
        elif validation["max_m"] > tolerance_m:
            reason = "独立验证最大残差超过容差"
    return dict(
        fit=training,
        validation=validation,
        applicable=not reason,
        reason=reason,
        tolerance_m=tolerance_m,
        physical_accuracy_verified=False,
        **details,
    )


def _tolerance(value):
    value = _number(value, 0.005, "tolerance_m")
    if value <= 0:
        raise ValueError("tolerance_m must be positive")
    return value


def _height(reference_z_m, height_source):
    if reference_z_m is None:
        if height_source is not None:
            raise ValueError("height_source requires reference_z_m")
        return None, None
    if not isinstance(height_source, str) or not height_source.strip() or len(height_source) > 256:
        raise ValueError("基准高度必须附实测来源，不能通过单轴旋转猜测 Z")
    return _number(reference_z_m, 2.0, "reference_z_m"), height_source.strip()


def fit_tcp(samples, *, reference_z_m=None, height_source=None, tolerance_m=0.0005):
    """Solve R_i p + t_i = c in XY after eliminating the unknown fixed point c."""
    tolerance_m = _tolerance(tolerance_m)
    reference_z_m, height_source = _height(reference_z_m, height_source)
    fit = _fit_roles(samples)
    coordinates = np.asarray([arm.xyzr(s["flange_pose"]) for s in samples])
    yaw = coordinates[:, 3]
    xy = coordinates[:, :2]
    for i, angle in enumerate(yaw):
        if any(abs(arm.wrap(angle - previous)) < math.radians(2) for previous in yaw[:i]):
            raise ValueError("拟合与验证均需独立腕角；重复采样请先移除原样本")
    c, s = np.cos(yaw), np.sin(yaw)
    rotations = np.stack((c, -s, s, c), axis=-1).reshape(-1, 2, 2)
    design = (rotations[fit] - rotations[fit].mean(axis=0)).reshape(-1, 2)
    target = -(xy[fit] - xy[fit].mean(axis=0)).reshape(-1)
    point, _, rank, singular = np.linalg.lstsq(design, target, rcond=None)
    excitation = float(singular[-1] / np.sqrt(fit.sum()))
    if rank != 2 or excitation < 0.1:
        raise ValueError("拟合腕角分布过窄，增加绕 Z 轴转角跨度")
    predicted = rotations @ point + xy
    center = predicted[fit].mean(axis=0)
    residuals = predicted - center
    dz, candidate = None, None
    if reference_z_m is not None:
        dz = float(reference_z_m - coordinates[fit, 2].mean())
        residuals = np.column_stack((residuals, coordinates[:, 2] + dz - reference_z_m))
        candidate = arm.pose(*point.tolist(), dz, 0.0)
        TcpConfiguration("flange", {"definitions": {"candidate": candidate}})
    return _evaluate(
        residuals,
        fit,
        tolerance_m,
        reason="未提供基座下的实测针尖高度，仅能求解 XY" if dz is None else "",
        method="scara_fixed_point_xy",
        pose=candidate,
        position_m=[*point.tolist(), dz],
        reference_base_m=[*center.tolist(), reference_z_m],
        height_source=height_source,
        z_from_external_reference=dz is not None,
        orientation_calibrated=False,
        rank=int(rank),
        excitation=excitation,
    )


def fit_reference(samples, *, tolerance_m=0.0005):
    """Rigid yaw and XYZ translation from known fixture points into measured base TCPs."""
    tolerance_m = _tolerance(tolerance_m)
    fit = _fit_roles(samples)
    source = np.asarray([arm.vector(s["point_m"], 3) for s in samples], dtype=float)
    measured = np.asarray([arm.xyzr(s["tcp_pose"])[:3] for s in samples])
    if np.any(np.abs(source) > 2.0):
        raise ValueError("Reference input must be in metres, within ±2 m")
    for points in (source, measured):
        for i, point in enumerate(points):
            if any(np.linalg.norm(point[:2] - p[:2]) < 0.0005 for p in points[:i]):
                raise ValueError("参考点或实测位置重复，请使用独立点")
    origin, center = source[fit].mean(axis=0), measured[fit].mean(axis=0)
    src = (source - origin)[:, :2]
    dst = (measured - center)[:, :2]
    for points in (src[fit], dst[fit]):
        singular = np.linalg.svd(points, compute_uv=False)
        if singular[-1] / np.sqrt(len(points)) < 0.001 or singular[-1] < singular[0] * 0.01:
            raise ValueError("参考点过近或近共线，请在平面上选取分散的拟合点")
    dot = np.sum(src[fit] * dst[fit])
    cross = np.sum(src[fit, 0] * dst[fit, 1] - src[fit, 1] * dst[fit, 0])
    if math.hypot(dot, cross) < 1e-12:
        raise ValueError("参考坐标旋转不可观，请检查配对顺序")
    yaw = math.atan2(cross, dot)
    c, s = math.cos(yaw), math.sin(yaw)
    rotation = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    translation = center - rotation @ origin
    # A mirror cannot be represented by a yaw rotation, even under a loose tolerance.
    if np.linalg.det(src[fit].T @ dst[fit]) <= 0:
        raise ValueError("点序镜像或坐标配对退化，不能用翻转代替刚体旋转")
    residuals = source @ rotation.T + translation - measured
    return _evaluate(
        residuals,
        fit,
        tolerance_m,
        method="scara_reference_xyz_yaw",
        pose=arm.pose(*translation.tolist(), yaw),
        yaw_rad=yaw,
        orientation_calibrated="yaw_only",
    )


def _stationary_feedback(state):
    age = state.get("feedback_age")
    if (
        state.get("connected") is not True
        or state.get("errors") != []
        or type(age) not in (float, int)
        or not 0 <= age < 0.12
        or state.get("mode") not in ("idle", "disabled")
        or state.get("device_mode", "idle") not in ("idle", "disabled")
        or state.get("motion")
        or state.get("streaming")
        or state.get("recovery_required")
        or any(state.get(k) for k in ("paused", "running", "drag", "jog"))
        or any(
            (state.get(k) or {}).get("active")
            for k in ("operation", "action", "freedrive", "physical_teach")
        )
        or any((state.get("ros2_control") or {}).get(k) for k in ("claimed", "armed", "stopping"))
    ):
        raise RuntimeError("仅可采集已停稳、无故障且反馈新鲜的机器人")
    speed_limits = (
        (0.04, 0.04, 0.005, 0.2) if state.get("backend") == "hardware" else (1e-4, 1e-4, 1e-5, 1e-4)
    )
    if not arm.near(arm.vector(state.get("velocities")), [0.0] * 4, speed_limits):
        raise RuntimeError("关节速度未稳定，无法采集标定点")
    return arm.vector(state.get("positions"))


def _sample(state, frames, kind, role, point_m):
    if state.get("frames", frames) != frames:
        raise RuntimeError("反馈与当前工具坐标版本不一致")
    if role not in ("fit", "validation"):
        raise ValueError("Choose fit or validation")
    if kind == "reference":
        point_m = arm.vector(point_m, 3)
        if any(abs(v) > 2 for v in point_m):
            raise ValueError("Reference input must be in metres, within ±2 m")
    elif point_m is not None:
        raise ValueError("TCP 对针采样不接受外部坐标")
    arm.xyzr(state.get("tcp_pose"))
    flange = matrix_pose(flange_from_state(dict(state, frames=frames)))
    arm.xyzr(flange)
    return dict(
        role=role,
        position_source="measured_feedback",
        captured_unix=time.time(),
        timestamp_ms=state.get("timestamp_ms"),
        feedback_age=state["feedback_age"],
        positions=arm.vector(state["positions"]),
        flange_pose=flange,
        tcp_pose=copy.deepcopy(state["tcp_pose"]),
        point_m=point_m,
    )


class CalibrationSession:
    """One frozen controller-local acquisition. The controller authorizes all changes."""

    def __init__(self, root=None):
        self.root = (
            Path(root)
            if root is not None
            else Path(os.environ.get("XDG_STATE_HOME", Path.home() / ".local/state"))
            / "dobot_control"
            / "calibration"
        )
        self.job = None
        self._window = deque(maxlen=64)

    def observe(self, state):
        """Collect independent samples, not repeated ROS reads of a cached hardware frame."""
        if state.get("backend") != "hardware":
            self._window.clear()
            return
        stamp = state.get("timestamp_ms")
        if type(stamp) is not int or stamp <= 0:
            self._window.clear()
            return
        try:
            q = _stationary_feedback(state)
        except (ValueError, RuntimeError, TypeError):
            self._window.clear()
            return
        key = (
            state.get("instance_id"),
            state.get("enabled"),
            (state.get("frames") or {}).get("revision"),
        )
        now = time.monotonic()
        if self._window:
            last, previous, old_key, _ = self._window[-1]
            if (
                key != old_key
                or now - last >= 0.12
                or not 0 <= stamp - previous <= 120
                or not arm.near(q, self._window[0][3], (0.0003, 0.0003, 0.00005, 0.0005))
            ):
                self._window.clear()
            elif stamp == previous:
                return
        self._window.append((now, stamp, key, q))
        while self._window and now - self._window[0][0] > 0.3:
            self._window.popleft()

    def require_stationary(self, state):
        if state.get("backend") == "hardware":
            self.observe(state)
        _stationary_feedback(state)
        if state.get("backend") == "hardware":
            if (
                len(self._window) < 3
                or self._window[-1][1] - self._window[0][1] < 120
                or (self._window[-1][0] - self._window[0][0] < 0.12)
            ):
                raise RuntimeError("需要至少 120 ms 的连续实测停稳反馈，请稍后再试")

    def snapshot(self):
        return copy.deepcopy(self.job)

    def _current(self, job_id):
        if not self.job or self.job["id"] != job_id:
            raise ValueError("标定任务已切换或不存在")
        return self.job

    @staticmethod
    def _identity(info):
        return {
            "model": model_binding(info),
            "backend": info["backend"],
            "instance_id": info["instance_id"],
            "namespace": info.get("namespace"),
        }

    def _check(self, job_id, frames, info):
        job = self._current(job_id)
        if job["frames"] != frames or self._identity(info) != job["identity"]:
            raise RuntimeError("标定期间实例、模型或坐标版本已改变；请重新采集")
        return job

    def _begin(
        self,
        frames,
        info,
        *,
        kind,
        name=None,
        reference_z_m=None,
        height_source=None,
        tolerance_m=0.0005,
    ):
        if (
            self.job
            and self.job["status"] not in ("cancelled", "applied")
            and not self.job["saved"]
        ):
            raise RuntimeError("请先保存或取消当前标定")
        if kind not in ("tcp", "reference"):
            raise ValueError("Calibration kind must be tcp or reference")
        if kind == "tcp":
            registry = TcpConfiguration("flange", frames["tcp"])
            if not isinstance(name, str) or name in registry.definitions:
                raise ValueError("请指定新的 TCP 名称，不能覆盖已有定义")
            registry.changed(tcp={"definitions": {**registry.definitions, name: IDENTITY}})
            reference_z_m, height_source = _height(reference_z_m, height_source)
        elif name is not None or reference_z_m is not None or height_source is not None:
            raise ValueError("参考系标定不接受 TCP 名称或针尖高度")
        self.job = dict(
            id=uuid.uuid4().hex,
            kind=kind,
            name=name,
            created_unix=time.time(),
            identity=self._identity(info),
            frames=copy.deepcopy(frames),
            tolerance_m=_tolerance(tolerance_m),
            reference_z_m=reference_z_m,
            height_source=height_source,
            status="collecting",
            samples=[],
            result=None,
            saved=False,
            applied_revision=None,
        )

    def _capture(self, job, state, *, role, point_m=None):
        if len(job["samples"]) >= 128:
            raise ValueError("最多记录 128 个标定点")
        if (
            state.get("instance_id") != job["identity"]["instance_id"]
            or state.get("backend") != job["identity"]["backend"]
        ):
            raise RuntimeError("反馈来自其他控制器实例")
        self.require_stationary(state)
        sample = _sample(state, job["frames"], job["kind"], role, point_m)
        if sample["timestamp_ms"] is not None and any(
            s["timestamp_ms"] == sample["timestamp_ms"] for s in job["samples"]
        ):
            raise ValueError("不能重复使用同一帧反馈")
        job["samples"].append(sample)

    @staticmethod
    def _solve(job):
        if job["kind"] == "tcp":
            result = fit_tcp(
                job["samples"],
                reference_z_m=job["reference_z_m"],
                height_source=job["height_source"],
                tolerance_m=job["tolerance_m"],
            )
            if result["pose"] is not None:
                # A fixed-point measurement identifies a point, not its local axes.
                result["pose"]["orientation"] = job["frames"]["tool"]["orientation"].copy()
        else:
            result = fit_reference(job["samples"], tolerance_m=job["tolerance_m"])
        job.update(result=result, status="solved")

    def start(self, state, frames, info, *, action, job_id=None, **fields):
        if action == "begin":
            if job_id is not None:
                raise ValueError("begin creates a new job ID")
            self._begin(frames, info, **fields)
            return self.snapshot()
        job = self._current(job_id)
        if action not in ("capture", "remove", "solve", "save", "cancel"):
            raise ValueError("Unknown calibration action")
        if action not in ("capture", "remove") and fields:
            raise ValueError("Unexpected calibration options")
        if action == "save":
            self._save(job)
        elif job["status"] in ("applied", "cancelled"):
            raise RuntimeError("此标定已结束")
        elif action == "cancel":
            job["status"] = "cancelled"
        else:
            self._check(job_id, frames, info)
            if job["saved"]:
                raise RuntimeError("已保存报告不可更改；请开始新的标定")
            if action == "solve":
                self._solve(job)
            else:
                if action == "remove":
                    index = fields.get("index")
                    if (
                        set(fields) != {"index"}
                        or type(index) is not int
                        or not 0 <= index < len(job["samples"])
                    ):
                        raise ValueError("Invalid sample index")
                    job["samples"].pop(index)
                else:
                    self._capture(job, state, **fields)
                job.update(result=None, status="collecting")
        return self.snapshot()

    def changes(self, job_id, frames, info):
        """Return the atomic frame change; this is not an application or an implicit write."""
        job = self._check(job_id, frames, info)
        if job["status"] != "solved" or not job["result"]["applicable"]:
            raise RuntimeError("仅可应用已完成独立验证的标定结果")
        pose = copy.deepcopy(job["result"]["pose"])
        changes = {"revision": frames["revision"]}
        if job["kind"] == "tcp":
            tcp = copy.deepcopy(frames["tcp"])
            tcp["definitions"][job["name"]] = dict(pose, source="scara_calibration:" + job["id"])
            tcp["active"] = job["name"]
            changes["tcp"] = tcp
        else:
            changes["reference"] = pose
        return changes

    def mark_applied(self, job_id, new_frames):
        job = self._current(job_id)
        if (
            job["status"] != "solved"
            or not job["result"]["applicable"]
            or new_frames["revision"] != job["frames"]["revision"] + 1
        ):
            raise RuntimeError("Calibration has not been committed at the expected revision")
        key = "tool" if job["kind"] == "tcp" else "reference"
        if (
            new_frames["model_sha256"] != job["frames"]["model_sha256"]
            or (key == "tool" and new_frames["tcp"]["active"] != job["name"])
            or not arm.near(
                new_frames[key]["position"], job["result"]["pose"]["position"], [1e-10] * 3
            )
            or abs(arm.wrap(arm.xyzr(new_frames[key])[3] - arm.xyzr(job["result"]["pose"])[3]))
            > 1e-9
        ):
            raise RuntimeError("Calibration readback differs from the validated result")
        job.update(status="applied", applied_revision=new_frames["revision"])
        return self.snapshot()

    def _save(self, job):
        if job["status"] not in ("solved", "applied"):
            raise RuntimeError("请先完成求解再保存")
        if job["saved"]:
            return
        self.root.mkdir(mode=0o700, parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=self.root) as staging:
            folder = Path(staging)
            report = dict(job, saved=True, saved_unix=time.time())
            (folder / "report.json").write_text(
                json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False) + "\n",
                encoding="utf-8",
            )
            with (folder / "samples.csv").open("w", encoding="utf-8", newline="") as stream:
                writer = csv.writer(stream)
                writer.writerow(
                    [
                        "role",
                        "captured_unix",
                        "j1_rad",
                        "j2_rad",
                        "j3_m",
                        "j4_rad",
                        "flange_x_m",
                        "flange_y_m",
                        "flange_z_m",
                        "flange_yaw_rad",
                        "tcp_x_m",
                        "tcp_y_m",
                        "tcp_z_m",
                        "tcp_yaw_rad",
                        "reference_x_m",
                        "reference_y_m",
                        "reference_z_m",
                    ]
                )
                for sample in job["samples"]:
                    writer.writerow(
                        [
                            sample["role"],
                            sample["captured_unix"],
                            *sample["positions"],
                            *arm.xyzr(sample["flange_pose"]),
                            *arm.xyzr(sample["tcp_pose"]),
                            *(sample["point_m"] or ["", "", ""]),
                        ]
                    )
            folder.rename(self.root / job["id"])
        job.update(saved=True, saved_unix=report["saved_unix"])

    def file(self, job_id, name):
        job = self._current(job_id)
        if not job["saved"] or name not in ("report.json", "samples.csv"):
            raise ValueError("Unknown or unsaved calibration file")
        folder = self.root / job["id"]
        path = folder / name
        if folder.is_symlink() or path.is_symlink() or not path.is_file():
            raise ValueError("Unknown calibration file")
        return path
