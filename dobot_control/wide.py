"""Bounded, explicit single-axis Dashboard moves for a clear M1 Pro workcell.

The driver independently reconstructs the same motion from the signed axis
and endpoint. Nothing from a browser configures firmware speed or travel.
"""

from dataclasses import dataclass
import math

from . import model as m, protocol

R = math.radians
TRAVEL = (R(25), R(20), 0.080, R(90))
SAFE_LIMITS = ((-R(75), R(75)), (-R(115), R(115)), (0.075, 0.200), (-R(330), R(330)))
# Remaining axes must track their held targets; motion of one axis must never
# quietly become a second command. SI, ordered J1/J2/J3/J4.
CORRIDOR = (R(0.22), R(0.22), 0.0006, R(0.4))
HORIZONTAL_CLEARANCE = 0.135
HORIZONTAL_HOME = R(2.0)
ROUNDING = (1e-12,) * 4
# Encoder variation seen on a stationary axis. Never add this to a command limit.
HOLD_NOISE = (R(0.002), R(0.002), 0.000005, R(0.002))
POSITIVE = ((10, 4), (10, 4), (12, 5), (8, 4))
NEGATIVE = (*POSITIVE[:2], (5, 3), POSITIVE[3])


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


def setup_issue(s):
    if s.get("robot_type") != 4 or s.get("user") or s.get("tool"):
        return "仅适用于已核实的 M1 Pro，需零用户及工具坐标"
    if s.get("payload_kg") != 0 or any(s.get("payload_center_mm", ())):
        return "当前没有适用于该负载的行程配置"
    if (s.get("speed_scaling"), s.get("joint_speed_ratio"), s.get("joint_acceleration_ratio")) != (
        100,
        50,
        50,
    ):
        return "固件倍率已变化，需重新核实"
    return ""


def inside(anchor, q, margin=CORRIDOR, workspace=None):
    if workspace is not None:
        return bool(workspace.containing(q, margin))
    if anchor is None or len(q) != 4 or len(anchor) != 4:
        return False
    for i, ((lo, hi), v, a, span, pad) in enumerate(zip(SAFE_LIMITS, q, anchor, TRAVEL, margin)):
        lower = max(lo, a - (0.005 if i == 2 else span))
        if not lower - pad <= v <= min(hi, a + span) + pad:
            return False
    if abs(q[1]) < R(25) - margin[1] or q[1] * anchor[1] <= 0:
        return False
    away = [abs(q[i] - anchor[i]) > HORIZONTAL_HOME + margin[i] for i in (0, 1)]
    return not all(away) and (not any(away) or q[2] >= HORIZONTAL_CLEARANCE - margin[2])


def held_position(measured, hold):
    """Use the last verified command only for joints still tracking that command."""
    if hold is None:
        return list(measured)
    return [
        h if abs(x - h) <= noise else x
        for x, h, noise in zip(measured, hold, HOLD_NOISE, strict=True)
    ]


def fine_step_allowed(measured, hold, goal, steps):
    # The command step is strict. Encoder jitter at an exact step endpoint
    # must not make a later preflight fail or create cumulative drift.
    limits = [v + 1e-12 for v in steps]
    return m.near(hold, goal, limits) and m.near(held_position(measured, hold), goal, limits)


def path_allowed(anchor, start, goal, hold=None, workspace=None):
    """Bound every axis independently: firmware does not promise synchronized progress."""
    # Feedback tolerances must never enlarge a requested motion envelope.
    if not inside(anchor, start, workspace=workspace):
        return False
    measured_z = start[2]
    start = held_position(start, hold)
    if workspace is not None:
        # Endpoints in different cells are not proof of a safe path. Require
        # the entire independent-axis box to lie inside a single accepted cell.
        if not set(workspace.containing(start)).intersection(workspace.containing(goal)):
            return False
        horizontal = any(abs(start[i] - goal[i]) > ROUNDING[i] for i in (0, 1))
        return not horizontal or min(measured_z, start[2], goal[2]) >= HORIZONTAL_CLEARANCE
    if not all(inside(anchor, q, ROUNDING) for q in (start, goal)):
        return False
    away = [
        any(abs(q[i] - anchor[i]) > HORIZONTAL_HOME + ROUNDING[i] for q in (start, goal))
        for i in (0, 1)
    ]
    return not all(away) and (
        not any(away) or min(measured_z, start[2], goal[2]) >= HORIZONTAL_CLEARANCE
    )


def describe(anchor, s, scale=1.0, hold=None, workspace=None):
    q = held_position(s["positions"], hold)
    if not q:
        return None
    anchor = list(anchor if anchor is not None else q)
    issue = setup_issue(s)
    outside = not inside(anchor, q, ROUNDING, workspace)
    cells = workspace.containing(q) if workspace else []
    axes = []
    for i, ((lo, hi), limit) in enumerate(zip(SAFE_LIMITS, TRAVEL)):
        reason = issue
        lower = max(lo, anchor[i] - (0.005 if i == 2 else limit), q[i] - limit * scale)
        upper = min(hi, anchor[i] + limit, q[i] + limit * scale)
        if cells:
            # All intervals include this pose, so their one-axis union is connected.
            lower = max(min(cell[i][0] for cell in cells), q[i] - limit * scale)
            upper = min(max(cell[i][1] for cell in cells), q[i] + limit * scale)
        if not workspace and i == 1:
            if anchor[1] > 0:
                lower = max(lower, R(25))
            else:
                upper = min(upper, -R(25))
        if i < 2:
            if min(q[2], s["positions"][2]) < HORIZONTAL_CLEARANCE:
                reason = "水平转动前先将 J3 升至 135 mm 以上"
            elif (
                not workspace and abs(q[1 - i] - anchor[1 - i]) > HORIZONTAL_HOME + ROUNDING[1 - i]
            ):
                reason = f"请先将 J{2 - i} 返回起点附近"
        if (
            not workspace
            and i == 2
            and any(abs(q[j] - anchor[j]) > HORIZONTAL_HOME + ROUNDING[j] for j in (0, 1))
        ):
            lower = max(lower, HORIZONTAL_CLEARANCE)
        fine_lower, fine_upper = lower, upper
        if workspace and i < 2 and min(q[2], s["positions"][2]) < HORIZONTAL_CLEARANCE:
            fine_lower = fine_upper = q[i]
        elif (
            not workspace
            and i < 2
            and (
                min(q[2], s["positions"][2]) < HORIZONTAL_CLEARANCE
                or abs(q[1 - i] - anchor[1 - i]) > HORIZONTAL_HOME + ROUNDING[1 - i]
            )
        ):
            fine_lower = max(lower, anchor[i] - HORIZONTAL_HOME)
            fine_upper = min(upper, anchor[i] + HORIZONTAL_HOME)
        if outside:
            # After an external jog the step and deployment intervals may be
            # disjoint. A reversed range or a suggested lift is not a valid
            # recovery path. Retain the old anchor and disable all drafts.
            lower = upper = fine_lower = fine_upper = q[i]
            reason = "当前关节不在已核实的大行程范围内，请核对调试工作区"
        elif upper - lower <= m.TOL[i]:
            reason = "没有可用行程"
        axes.append(
            dict(
                lower=lower,
                upper=upper,
                fine_lower=fine_lower,
                fine_upper=fine_upper,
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
        workspace_revision=workspace.revision if workspace else None,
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

    @classmethod
    def validate(cls, axis, goal, anchor, s, scale=1.0, hold=None, workspace=None, *, speed_j=None):
        if type(axis) is not int or not 1 <= axis <= 4 or anchor is None:
            raise ValueError("Expected a single commissioned joint")
        q = m.checked(s["positions"])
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
        # Keep the commissioned firmware deadline and acceleration. A lower
        # speed must not turn a previously bounded move into a timeout.
        held = held_position(q, hold)
        if abs(goal[i] - held[i]) > TRAVEL[i] * speed / limit + ROUNDING[i]:
            raise ValueError("当前速度下单段距离过长，请缩短行程")
        return cls(axis, tuple(q), tuple(goal), tuple(anchor), speed, acc, workspace)

    def check(self, s):
        i = self.axis - 1
        if (
            s.get("errors")
            or s["robot_mode"] not in (5, 7)
            or not s["enabled"]
            or any(s[k] for k in ("paused", "drag", "jog", "user", "tool"))
        ):
            raise RuntimeError("单轴运行中反馈模式或坐标变化")
        if (
            s["speed_scaling"] != 100
            or s["payload_kg"]
            or any(s["payload_center_mm"])
            or (s["joint_speed_ratio"], s["joint_acceleration_ratio"])
            not in {(50, 50), (self.speed, self.acceleration)}
        ):
            raise RuntimeError("单轴运行中负载或倍率变化")
        for key in ("positions", "target_positions"):
            values = m.checked(s[key])
            if not inside(self.origin, values, workspace=self.workspace):
                raise RuntimeError("超出单轴工作范围")
            for j, value in enumerate(values):
                low, high = sorted((self.start[j], self.target[j]))
                if not low - CORRIDOR[j] <= value <= high + CORRIDOR[j]:
                    raise RuntimeError(f"J{j + 1} 超出单轴运动走廊")
        for j, speed in enumerate(s["velocities"]):
            margin = (0.06, 0.06, 0.009, 0.24)[j]
            cap = margin + (m.BOUNDS[j][2] * self.speed * 0.01 if j == i else 0.0)
            if abs(speed) > cap:
                raise RuntimeError(f"J{j + 1} 实测速度超出调试范围")

    def command(self):
        return protocol.joint_command(self.target, self.speed, self.acceleration)
