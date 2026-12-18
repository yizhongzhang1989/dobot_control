"""Workspace and firmware checks for single-axis, coordinated and linear moves."""

from dataclasses import dataclass
import math

from . import linear, model as m, protocol

R = math.radians
TRAVEL = (R(25), R(20), 0.080, R(90))
MODEL_LIMITS = tuple((lo, hi) for lo, hi, _ in m.BOUNDS)
# Remaining axes must track their held targets; motion of one axis must never
# quietly become a second command. SI, ordered J1/J2/J3/J4.
CORRIDOR = (R(0.22), R(0.22), 0.0006, R(0.4))
ROUNDING = (1e-12,) * 4
# Encoder variation seen on a stationary axis. Never add this to a command limit.
HOLD_NOISE = m.HOLD_NOISE
POSITIVE = ((10, 4), (10, 4), (12, 5), (8, 4))
NEGATIVE = (*POSITIVE[:2], (5, 3), POSITIVE[3])
MAX_ACC_J = 100


def acceleration(value, default):
    if value is None:
        return default
    if type(value) is not int or not 1 <= value <= MAX_ACC_J:
        raise ValueError(f"关节加速度应为 1–{MAX_ACC_J}% 的整数")
    return value


@dataclass(frozen=True)
class Workspace:
    """Installation-specific joint cells. A whole move must fit in one surveyed cell."""

    revision: str
    cells: tuple

    @classmethod
    def parse(cls, spec, host):
        if spec is None:
            return None
        if (
            not isinstance(spec, dict)
            or set(spec) != {"model", "host", "revision", "tool", "cells_si"}
            or spec["model"] != "M1 Pro"
            or not host
            or spec["host"] != host
            or spec["tool"] != "flange"
            or not isinstance(spec["revision"], str)
            or not spec["revision"].strip()
            or len(spec["revision"]) > 80
            or not isinstance(spec["cells_si"], list)
            or not 1 <= len(spec["cells_si"]) <= 32
        ):
            raise ValueError("Invalid M1 Pro workspace identity or cells")
        cells = []
        for cell in spec["cells_si"]:
            if not isinstance(cell, dict) or set(cell) != {"lower", "upper"}:
                raise ValueError("Expected lower and upper SI joint bounds")
            lower, upper = m.checked(cell["lower"]), m.checked(cell["upper"])
            if any(hi - lo <= 2 * tol for lo, hi, tol in zip(lower, upper, m.TOL)):
                raise ValueError("Empty or inverted M1 Pro workspace cell")
            cells.append(tuple(zip(lower, upper)))
        return cls(spec["revision"], tuple(cells))

    def containing(self, q, margin=ROUNDING):
        return [
            cell
            for cell in self.cells
            if len(q) == 4
            and all(
                lo - pad <= x <= hi + pad for (lo, hi), x, pad in zip(cell, q, margin, strict=True)
            )
        ]


def setup_issue(s, *, speed_scaling=100):
    if s.get("robot_type") != 4 or s.get("user") or s.get("tool"):
        return "仅适用于已核实的 M1 Pro，需零用户及工具坐标"
    if s.get("payload_kg") != 0 or any(s.get("payload_center_mm", ())):
        return "当前没有适用于该负载的行程配置"
    if (s.get("speed_scaling"), s.get("joint_speed_ratio"), s.get("joint_acceleration_ratio")) != (
        speed_scaling,
        50,
        50,
    ):
        return (
            f"请核对全局速度、关节速度和加速度倍率：当前 "
            f"{s.get('speed_scaling')}/{s.get('joint_speed_ratio')}/{s.get('joint_acceleration_ratio')}，"
            f"要求 {speed_scaling}/50/50"
        )
    return ""


MODEL_WORKSPACE = Workspace("M1 Pro · 关节限位", (MODEL_LIMITS,))


def inside(anchor, q, margin=CORRIDOR, workspace=None):
    # The anchor identifies the session, not a second set of physical limits.
    if workspace is None and (anchor is None or len(anchor) != 4):
        return False
    return bool((workspace or MODEL_WORKSPACE).containing(q, margin))


def held_position(measured, hold):
    """Use the last verified command only for joints still tracking that command."""
    if hold is None:
        return m.feedback_reference(measured)
    reference = [
        h if abs(x - h) <= noise else x
        for x, h, noise in zip(measured, hold, HOLD_NOISE, strict=True)
    ]
    return m.feedback_reference(reference)


def fine_step_allowed(measured, hold, goal, steps):
    # The command step is strict. Encoder jitter at an exact step endpoint
    # must not make a later preflight fail or create cumulative drift.
    limits = [v + 1e-12 for v in steps]
    return m.near(hold, goal, limits) and m.near(held_position(measured, hold), goal, limits)


def path_allowed(anchor, start, goal, hold=None, workspace=None):
    """A requested move must stay within one cell supplied by the caller."""
    if not inside(anchor, start, workspace=workspace):
        return False
    start = held_position(start, hold)
    area = workspace or MODEL_WORKSPACE
    return bool(set(area.containing(start)).intersection(area.containing(goal)))


def describe(anchor, s, scale=1.0, hold=None, workspace=None):
    q = held_position(m.start_positions(s), hold)
    if not q:
        return None
    anchor = list(anchor if anchor is not None else q)
    issue = setup_issue(s)
    outside = not inside(anchor, q, ROUNDING, workspace)
    cells = (workspace or MODEL_WORKSPACE).containing(q)
    axes = []
    for i, limit in enumerate(TRAVEL):
        reason = issue
        lower = upper = q[i]
        if cells:
            # A single-axis command is bounded relative to its current start.
            # Successive moves do not accumulate against the first enable pose.
            lower = max(min(cell[i][0] for cell in cells), q[i] - limit * scale)
            upper = min(max(cell[i][1] for cell in cells), q[i] + limit * scale)
        if outside:
            reason = "当前关节不在已核实的大行程范围内，请核对调试工作区"
        elif upper - lower <= m.TOL[i]:
            reason = "没有可用行程"
        axes.append(
            dict(
                lower=lower,
                upper=upper,
                fine_lower=lower,
                fine_upper=upper,
                available=not reason,
                reason=reason,
                max_step=limit,
                speed_j=POSITIVE[i][0],
                acc_j=POSITIVE[i][1],
                speed_j_negative=NEGATIVE[i][0],
                acc_j_negative=NEGATIVE[i][1],
            )
        )
    return dict(
        anchor=anchor,
        axes=axes,
        held=q,
        workspace_revision=(workspace or MODEL_WORKSPACE).revision,
    )


@dataclass(frozen=True)
class WideMove:
    axis: int
    start: tuple
    target: tuple
    origin: tuple
    speed: int
    acceleration: int
    workspace: Workspace | None = None
    line: linear.Line | None = None

    @classmethod
    def validate(
        cls,
        axis,
        goal,
        anchor,
        s,
        scale=1.0,
        hold=None,
        workspace=None,
        *,
        speed_j=None,
        acc_j=None,
    ):
        if type(axis) is not int or not 1 <= axis <= 4 or anchor is None:
            raise ValueError("Expected a single commissioned joint")
        q = m.measured(m.start_positions(s))
        goal = m.checked(goal)
        i = axis - 1
        rule = describe(anchor, s, scale, hold, workspace)["axes"][i]
        if not rule["available"]:
            raise ValueError(rule["reason"])
        if not rule["lower"] - ROUNDING[i] <= goal[i] <= rule["upper"] + ROUNDING[i]:
            raise ValueError("目标超出本次单轴运动范围")
        if any(abs(q[j] - goal[j]) > m.TOL[j] for j in range(4) if j != i):
            raise ValueError("大行程仅允许一轴运动，请同步当前关节")
        if not path_allowed(anchor, q, goal, hold, workspace) or abs(q[i] - goal[i]) <= m.TOL[i]:
            raise ValueError("目标在到位容差内或超出允许范围")
        limit, acc = (POSITIVE if goal[i] > q[i] else NEGATIVE)[i]
        speed = limit if speed_j is None else speed_j
        if type(speed) is not int or not 1 <= speed <= limit:
            raise ValueError(f"J{axis} 当前方向速度须为 1–{limit}% 的整数")
        # Keep the commissioned firmware deadline. A lower
        # speed must not turn a previously bounded move into a timeout.
        held = held_position(q, hold)
        if abs(goal[i] - held[i]) > TRAVEL[i] * speed / limit + ROUNDING[i]:
            raise ValueError("当前速度下单段距离过长，请缩短行程")
        return cls(
            axis, tuple(q), tuple(goal), tuple(anchor), speed, acceleration(acc_j, acc), workspace
        )

    def check(self, s, *, running=False):
        if (
            s.get("errors")
            or s["robot_mode"] not in (5, 7)
            or not s["enabled"]
            or any(s[k] for k in ("paused", "drag", "jog", "user", "tool"))
        ):
            raise RuntimeError("运行中反馈模式或坐标变化")
        if (
            s["speed_scaling"] != 100
            or s["payload_kg"]
            or any(s["payload_center_mm"])
            or (s["joint_speed_ratio"], s["joint_acceleration_ratio"])
            not in {(50, 50), (self.speed, self.acceleration)}
        ):
            raise RuntimeError("运行中负载或倍率变化")
        if self.line and (
            s.get("hand_type") != int(self.start[1] > 0)
            or (s.get("linear_speed_ratio"), s.get("linear_acceleration_ratio"))
            not in {(50, 50), (self.speed, self.acceleration)}
        ):
            raise RuntimeError("直线运动手系或倍率变化")
        for key in ("positions", "target_positions"):
            values = s[key] if running else m.measured(s[key])
            if not inside(self.origin, values, workspace=self.workspace):
                raise RuntimeError("超出运动工作范围")
            if self.line:
                self.line.check(values)
            for j, value in enumerate(values):
                low, high = (
                    (self.line.lower[j], self.line.upper[j])
                    if self.line
                    else sorted((self.start[j], self.target[j]))
                )
                if not low - CORRIDOR[j] <= value <= high + CORRIDOR[j]:
                    raise RuntimeError(f"J{j + 1} 超出运动走廊")

    def command(self):
        if self.line:
            return protocol.linear_command(self.line.end, self.speed, self.acceleration)
        return protocol.joint_command(self.target, self.speed, self.acceleration)
