"""Read-only review and independent validation of a single firmware endpoint."""

from dataclasses import dataclass
import math

from . import linear, model as m, wide

MAX_SPEED = 100
MAX_LINEAR_SPEED = 20
HORIZONTAL_ACC_L = 5
MAX_ACC_L = max(HORIZONTAL_ACC_L, wide.POSITIVE[2][1], wide.NEGATIVE[2][1])


def workspace_for(spec, host, enabled):
    area = wide.Workspace.parse(spec, host)
    if enabled and area is None:
        # No installation policy: use the same model limits as the ROS joints.
        return wide.MODEL_WORKSPACE
    return area


def limits(area, *, linear_acceleration=False):
    return dict(
        lower=[min(cell[j][0] for cell in area.cells) for j in range(4)],
        upper=[max(cell[j][1] for cell in area.cells) for j in range(4)],
        max_speed=MAX_SPEED,
        max_linear_speed=MAX_LINEAR_SPEED,
        max_linear_acceleration=MAX_ACC_L if linear_acceleration else None,
        linear_directions={
            key: dict(
                max_speed_l=speed, default_acc_l=acc, max_acc_l=acc if linear_acceleration else None
            )
            for key, (speed, acc) in linear_directions().items()
        },
        revision=area.revision,
    )


def identity(s):
    return (
        s["instance_id"],
        s["command_generation"],
        s.get("feedback_generation"),
        s.get("takeover_generation"),
        s["frames"]["revision"],
        s["settings_revision"],
    )


def review_issue(s, freeze_limit):
    """Prefer the originating firmware fault over a secondary ROS timeout."""
    alarm = s.get("controller_alarm") or {}
    if alarm or s.get("robot_mode") == 9:
        return alarm.get("message") or "控制器报警，请核对报警码"
    if s["stop_unconfirmed"] or s["recovery_required"]:
        fault = s.get("last_fault") or {}
        driver = fault.get("driver_failure") or {}
        if not driver and fault.get("firmware_id"):
            task = s.get("firmware_motion") or {}
            if task.get("id") == fault["firmware_id"] and task.get("status") == "aborted":
                driver = task
        detail = driver.get("error") or fault.get("reason") or next(iter(s["errors"]), "停止未确认")
        connection = "" if s["connected"] else "反馈中断，请先检查连接。"
        return f"{detail}。{connection}请现场确认静止并排除故障，再点「停止」恢复"
    if not s["connected"]:
        return "机器人反馈已断开，请检查连接"
    if s["errors"]:
        return s["errors"][0]
    if s["motion"] or s["streaming"] or s.get("running") or s.get("jog"):
        return "当前运动尚未结束，请在停稳后核对目标"
    if s["mode"] not in ("disabled", "idle") or s.get("drag") or s.get("paused"):
        return "当前不是空闲状态，请先退出拖动或暂停模式"
    # Review is read-only. Execution checks the measured start again and
    # still requires a fresh, advancing frame before sending the endpoint.
    if s["feedback_age"] > freeze_limit:
        return "尚未收到新的起点读数，请稍后核对目标"
    return ""


def target_for(model, start, *, positions=None, pose=None, frame="base"):
    if (positions is None) == (pose is None):
        raise ValueError("请指定一个关节目标或 TCP 目标")
    if positions is not None:
        if frame != "base":
            raise ValueError("关节目标不能指定参考坐标系")
        target = m.checked(positions)
    else:
        try:
            target = model.ik(pose, start, frame)
        except ValueError as exc:
            raise ValueError("TCP 超出当前肘位或关节范围，请调整位置与角度") from exc
        x, y, z, r = m.xyzr(model.base_pose(pose, frame))
        fk = m.xyzr(model.fk(target))
        if not m.near([x, y, z], fk[:3], [1e-7] * 3) or abs(m.wrap(fk[3] - r)) > 1e-7:
            raise ValueError("TCP 正逆解不一致")
    # Editing a rounded display coordinate must not move a stationary axis.
    return [a if abs(b - a) <= eps else b for a, b, eps in zip(start, target, wide.HOLD_NOISE)]


def linear_directions():
    return {
        "horizontal": (MAX_LINEAR_SPEED, HORIZONTAL_ACC_L),
        "up": (min(MAX_LINEAR_SPEED, wide.POSITIVE[2][0]), wide.POSITIVE[2][1]),
        "down": (min(MAX_LINEAR_SPEED, wide.NEGATIVE[2][0]), wide.NEGATIVE[2][1]),
    }


def _limits(a, b, speed, scale, *, straight, acc_j, acc_l=None):
    dz = b[2] - a[2]
    direction = "horizontal" if abs(dz) <= wide.HOLD_NOISE[2] else ("up" if dz > 0 else "down")
    linear_speed, default_acc = linear_directions()[direction]
    cap = linear_speed if straight else MAX_SPEED
    if type(speed) is not int or not 1 <= speed <= cap:
        kind = (
            {"horizontal": "水平直线", "down": "下降直线", "up": "上升直线"}[direction]
            if straight
            else "关节"
        )
        raise ValueError(f"{kind}速度应为 1–{cap}% 的整数，未自动降速")
    if straight:
        if acc_j is not None:
            raise ValueError("AccJ 仅适用于关节运动")
        if acc_l is not None and (type(acc_l) is not int or not 1 <= acc_l <= default_acc):
            raise ValueError(f"该方向的直线加速度 AccL 应为 1–{default_acc}% 的整数")
        acc = default_acc if acc_l is None else acc_l
    else:
        if acc_l is not None:
            raise ValueError("AccL 仅适用于 TCP 直线运动")
        acc = wide.acceleration(acc_j, default_acc)
    # Only a deliberately reduced commissioning scale limits the distance.
    if scale < 1 and any(
        abs(x - y) > distance * scale + 1e-12 for x, y, distance in zip(a, b, wide.TRAVEL)
    ):
        raise ValueError("超出当前单步调试范围，请缩短行程")
    return speed, acc


def validate_move(
    goal, anchor, state, hold, area, speed, scale=1.0, *, straight=False, acc_j=None, acc_l=None
):
    """Reconstruct an authorized move from local feedback, never a browser path."""
    if not area or anchor is None or hold is None:
        raise ValueError("需要已核实的点到点运动范围和起点")
    if problem := wide.setup_issue(state):
        raise ValueError(problem)
    measured = m.measured(m.start_positions(state))
    a = wide.held_position(measured, hold)
    b = m.checked(goal)
    ratio, acc = _limits(a, b, speed, scale, straight=straight, acc_j=acc_j, acc_l=acc_l)
    if ratio != speed or m.near(measured, b):
        raise ValueError("目标行程或速度不符合当前限制")
    if not wide.path_allowed(anchor, measured, b, hold, area):
        raise ValueError("目标不在上层指定的同一工作区内")
    line = linear.plan(measured, b, area) if straight else None
    # Axis zero denotes a coordinated command, not a numbered joint.
    return wide.WideMove(0, tuple(measured), tuple(b), tuple(anchor), ratio, acc, area, line)


@dataclass(frozen=True)
class Target:
    goal: tuple
    speed: int
    acceleration: int
    line: linear.Line | None = None

    @property
    def acc_j(self):
        return None if self.line else self.acceleration


def timeout(a, b, speed, straight=False):
    # One bounded firmware command; the ACK and feedback deadlines are independent.
    seconds = max(abs(x - y) / limit[2] for x, y, limit in zip(a, b, m.BOUNDS))
    if straight:
        seconds = max(
            seconds,
            math.dist(linear.flange(a)[:3], linear.flange(b)[:3]) / 0.4,
            abs(linear.flange(a)[3] - linear.flange(b)[3]) / math.pi,
        )
    return min(180.0, max(5.0, 2.5 + seconds * 160 / speed))


def plan(start, target, area, speed, scale=1.0, *, straight=False, acc_j=None, acc_l=None):
    a, b = m.checked(start), m.checked(target)
    if not area:
        raise ValueError("未启用点位控制")
    if m.near(a, b):
        raise ValueError("目标已在当前到位容差内")
    ratio, acc = _limits(a, b, speed, scale, straight=straight, acc_j=acc_j, acc_l=acc_l)
    if not wide.path_allowed(a, a, b, a, area):
        raise ValueError("目标不在上层指定的同一工作区内")
    return Target(tuple(b), ratio, acc, linear.plan(a, b, area) if straight else None)
