"""Typed application parameters and explicit, geometry-bound local profiles."""

from __future__ import annotations

import copy
import hashlib
import json
import math
import os
from pathlib import Path
import re
import tempfile

from robot_application_toolkit.motion_planning import Planner
from robot_application_toolkit.tcp_configuration import model_binding

from . import model as m

PROFILE = re.compile(r"[a-zA-Z0-9][a-zA-Z0-9_-]{0,63}\Z")


def _field(label, unit, default, low, high, step, description):
    result = dict(
        label=label,
        unit=unit,
        default=default,
        minimum=low,
        maximum=high,
        step=step,
        type="number",
        mode="stopped",
        description=description,
    )
    if isinstance(default, list):
        result.update(size=4, type="array")
    return result


SIM_FIELDS = {
    "motion.joint_acceleration_limits": _field(
        "仿真关节加速度基准",
        "rad/s², rad/s², m/s², rad/s²",
        list(m.RATE),
        0.0001,
        10.0,
        0.001,
        "仅仿真序列规划使用；默认按一秒达到参考关节速度设置，不代表真机性能。",
    ),
    "motion.joint_velocity_limits": _field(
        "关节速度上限",
        "rad/s, rad/s, m/s, rad/s",
        list(m.RATE),
        0.0001,
        max(v for _, _, v in m.BOUNDS),
        0.001,
        "按 J1 到 J4 排列。J3 升降使用 m/s，所有值不得高于仿真驱动上限。",
    ),
    "motion.linear_speed": _field(
        "TCP 默认线速度", "m/s", 0.02, 0.001, 0.04, 0.001, "用于自动定时的笛卡尔路径。"
    ),
    "motion.angular_speed": _field(
        "TCP 默认角速度", "rad/s", 0.3, 0.01, 0.5, 0.01, "绕 Z 轴，用于自动定时的笛卡尔路径。"
    ),
    "motion.goal_timeout": _field(
        "到位等待", "s", 3.0, 0.5, 10.0, 0.1, "规划时长外等待执行结果及稳定反馈的时间。"
    ),
    "motion.goal_tolerances": _field(
        "关节到位容差",
        "rad, rad, m, rad",
        list(m.TOL),
        0.00001,
        0.01,
        0.00001,
        "按 J1 到 J4 排列；其中 J3 以米计，最大 0.001 m。",
    ),
}
HARDWARE_FIELDS = {
    "motion.step_scale": _field(
        "单步调试范围比例",
        "×",
        1.0,
        0.05,
        1.0,
        0.05,
        "只允许缩小每次移动的范围，不改变工作区或固件限位。",
    ),
}


def _json(value):
    return json.dumps(
        value, sort_keys=True, ensure_ascii=False, allow_nan=False, separators=(",", ":")
    )


class Settings:
    def __init__(self, model, backend, namespace, root=None):
        self.fields = copy.deepcopy(SIM_FIELDS if backend == "sim" else HARDWARE_FIELDS)
        self.identity = dict(
            model=model_binding(model.metadata()), backend=backend, namespace=namespace
        )
        self.values = {key: copy.deepcopy(field["default"]) for key, field in self.fields.items()}
        self.revision = 0
        self.root = (
            Path(root or os.environ.get("XDG_STATE_HOME") or Path.home() / ".local/state")
            / "dobot_control"
            / "profiles"
            / backend
            / namespace.strip("/")
        )
        self.planner = Planner(model)
        if backend == "sim":
            self.planner.velocity_limits = self.values["motion.joint_velocity_limits"]

    def snapshot(self):
        names = sorted(
            f.stem
            for f in self.root.glob("*.json")
            if PROFILE.fullmatch(f.stem) and not f.is_symlink()
        )
        return copy.deepcopy(
            dict(values=self.values, fields=self.fields, revision=self.revision, profiles=names)
        )

    def validate(self, changes, revision):
        if revision is not None and (type(revision) is not int or revision != self.revision):
            raise RuntimeError("Settings revision changed; read back current values")
        if not isinstance(changes, dict) or not changes or set(changes) - self.fields.keys():
            raise ValueError("Expected a non-empty set of declared motion parameters")
        values = copy.deepcopy(self.values)
        for key, value in changes.items():
            field = self.fields[key]
            numbers = m.vector(value) if "size" in field else [value]
            if any(
                type(v) not in (int, float)
                or not math.isfinite(v)
                or not field["minimum"] <= v <= field["maximum"]
                for v in numbers
            ):
                raise ValueError(f"{key} outside allowed range")
            if key == "motion.joint_velocity_limits" and any(
                v > bound[2] for v, bound in zip(numbers, m.BOUNDS)
            ):
                raise ValueError("Velocity above simulation actuator limit (J3 in m/s)")
            if key == "motion.goal_tolerances" and numbers[2] > 0.001:
                raise ValueError("J3 tolerance must not exceed 1 mm")
            values[key] = [float(v) for v in numbers] if "size" in field else float(value)
        return values

    def commit(self, values):
        if "motion.joint_velocity_limits" in values:
            self.planner.velocity_limits = values["motion.joint_velocity_limits"]
        self.values = values
        self.revision += 1

    def path(self, name):
        if not isinstance(name, str) or not PROFILE.fullmatch(name):
            raise ValueError("Profile name must use 1..64 letters, digits, '-' or '_'")
        path = self.root / (name + ".json")
        if path.is_symlink():
            raise ValueError("Profile symlinks are not supported")
        return path

    def save(self, name, frames):
        path = self.path(name)
        content = dict(schema_version=1, identity=self.identity, values=self.values, frames=frames)
        self.root.mkdir(parents=True, exist_ok=True, mode=0o700)
        with tempfile.NamedTemporaryFile("w", dir=self.root, delete=False, encoding="utf8") as f:
            temp = Path(f.name)
            try:
                f.write(_json(content) + "\n")
                f.flush()
                os.fsync(f.fileno())
                os.replace(temp, path)
            finally:
                temp.unlink(missing_ok=True)
        return dict(name=name, content_hash=hashlib.sha256(_json(content).encode()).hexdigest())

    def load(self, name):
        try:
            raw = json.loads(self.path(name).read_text(encoding="utf8"))
        except OSError as exc:
            raise ValueError("Profile unavailable") from exc
        # Accept saved simulation profiles from before position streaming was removed.
        if (
            self.identity["backend"] == "sim"
            and isinstance(raw, dict)
            and isinstance(raw.get("values"), dict)
        ):
            raw["values"].pop("motion.stream_timeout", None)
            raw["values"].setdefault(
                "motion.joint_acceleration_limits", self.values["motion.joint_acceleration_limits"]
            )
        if (
            not isinstance(raw, dict)
            or raw.get("schema_version") != 1
            or raw.get("identity") != self.identity
            or not isinstance(raw.get("values"), dict)
            or set(raw["values"]) != set(self.fields)
            or not isinstance(raw.get("frames"), dict)
            or raw["frames"].get("model_sha256") != self.identity["model"]["model_geometry_sha256"]
        ):
            raise ValueError("Profile does not match this model, namespace or backend")
        self.validate(raw["values"], None)
        return dict(raw, name=name, content_hash=hashlib.sha256(_json(raw).encode()).hexdigest())
