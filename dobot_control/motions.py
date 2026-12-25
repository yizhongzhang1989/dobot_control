"""SI trajectory planning, exclusive ROS controller selection and measured results."""

import copy
import threading
import math
import time
import uuid

import numpy as np

from . import admission, curve_admission, model as m, point
from .curve_path import CurvePath
from .jog_control import JogControl
from .hardware import FREEZE_LIMIT
from .jtc import JointEndpoint
from .line_path import LinePath, PULSE_TIMEOUT
from .wide import WideMove, acceleration, fine_step_allowed, path_allowed, setup_issue


def duration_s(value):
    if value is not None and (
        type(value) not in (float, int) or not math.isfinite(value) or not 0 <= value <= 120
    ):
        raise ValueError("Expected a finite duration of at most 120 seconds")
    return value


def motion_summary(task, *, completed_count=None):
    """Bound live state; complete path evidence belongs to motion()/cursor reads."""
    if task is None or task.get("kind") not in ("line_path", "curve_path"):
        return copy.deepcopy(task)
    return dict(
        copy.deepcopy({k: v for k, v in task.items() if k != "completed"}),
        completed_count=len(task.get("completed", []))
        if completed_count is None
        else completed_count,
    )


class Motions(JogControl, LinePath, CurvePath):
    def _finish(self, status, error=""):
        if self.active:
            if status == "succeeded":
                self.active["progress"] = 1.0
            self.active.update(status=status, error=error, elapsed=time.monotonic() - self._started)
            self._event(
                self.active["kind"] + " · " + status, "error" if status == "aborted" else "info"
            )
            self.active = None
            self._action = None
            self._generation += 1

    def motion(self, motion_id, *, cursor=None):
        provider = getattr(self, "sequence_provider", None)
        if (
            provider is not None
            and (evidence := provider.evidence.get(motion_id, cursor=cursor)) is not None
        ):
            return evidence
        if cursor is not None:
            raise ValueError("No sequence evidence for this UUID")
        with self._lock:
            if motion_id not in self.history:
                raise ValueError("Unknown motion")
            return copy.deepcopy(self.history[motion_id])

    def _snapshot(self, *, sim=False):
        with self._lock:
            if sim and self.hardware:
                raise RuntimeError("This motion is unavailable on the four-axis queue firmware")
            start = m.start_positions(self._ready())
            if self.jog_session:
                raise RuntimeError("End jogging before submitting a plan")
            # Only the simulation planner needs an ndarray. Keep measured
            # hardware positions in the same SI list format as ROS commands.
            return (m.vector(start) if self.hardware else np.asarray(start)), self._generation

    def _wide_joint(
        self,
        *,
        axis,
        position,
        anchor,
        start,
        frames_revision,
        feedback_generation,
        speed_j=None,
        acc_j=None,
    ):
        with self._lock:
            if not self.wide_allowed:
                raise RuntimeError("Large travel not authorized for this manager")
            state = self._ready()
            # Before the first accepted command the UI previews from the
            # live pose. Never let a client choose the session origin.
            origin = state["wide_anchor"]
            if origin is None and state.get("attach_pending"):
                origin = state["positions"]
                if not m.near(m.vector(anchor), origin):
                    raise RuntimeError("起点已变化，请同步实测位置")
                anchor = origin
            if (
                type(axis) is not int
                or not 1 <= axis <= 4
                or type(frames_revision) is not int
                or frames_revision != self.model.revision
                or type(feedback_generation) is not int
                or feedback_generation != state["feedback_generation"]
                or m.vector(anchor) != origin
                or not m.near(m.vector(start), state["positions"])
                or state["frames"]["tcp"]["active"] != "flange"
                or not state["feedback_clock"]["device_delta_ms"]
                or state["feedback_age"] >= 0.12
            ):
                raise RuntimeError("请核对法兰配置、当前姿态和反馈，再同步起点")
            q = state["wide_joint"]["held"].copy()
            q[axis - 1] = position
            move = WideMove.validate(
                axis,
                q,
                anchor,
                state,
                self.parameters.values["motion.step_scale"],
                state["hardware_anchor"],
                self.workspace,
                speed_j=speed_j,
                acc_j=acc_j,
            )
            return self._submit(
                "wide_joint", m.start_positions(state), q, self._generation, wide=move
            )

    def _preview_point(
        self, *, speed_j, positions=None, pose=None, frame="base", acc_j=None, acc_l=None
    ):
        with self._lock:
            if not self.point_allowed:
                raise RuntimeError("此控制器未开放点到点运动")
            s = self.state()
            if issue := point.review_issue(s, FREEZE_LIMIT):
                raise RuntimeError(issue)
            if self.surveyed and s["frames"]["tcp"]["active"] != "flange":
                raise ValueError("现场工作区只适用于法兰配置")
            if issue := setup_issue(s):
                raise ValueError(issue)
            start = s["wide_joint"]["held"]
            goal = point.target_for(self.model, start, positions=positions, pose=pose, frame=frame)
            if pose is not None:
                tool = s["frames"]["tool"]["position"]
                if (
                    math.hypot(*tool[:2]) > 1e-8
                    and abs(sum(goal[i] - start[i] for i in (0, 1, 3))) > 1e-7
                ):
                    raise ValueError("偏心 TCP 旋转时不能保证直线，请保持 R 不变或切换法兰")
            if acc_l is not None and not self.linear_acceleration:
                raise ValueError("当前驱动未声明直线加速度能力")
            target = point.plan(
                start,
                goal,
                self.workspace,
                speed_j,
                self.parameters.values["motion.step_scale"],
                straight=pose is not None,
                acc_j=acc_j,
                acc_l=acc_l,
            )
            valid_s = 30
            token = uuid.uuid4().hex
            identity = point.identity(s)
            while len(self._point_plans) >= 16:
                self._point_plans.pop(next(iter(self._point_plans)))
            self._point_plans[token] = (
                time.monotonic() + valid_s,
                identity,
                tuple(start),
                target,
            )
            endpoint = dict(positions=target.goal, speed_j=target.speed, acc_j=target.acc_j)
            if target.line:
                endpoint.update(speed_l=target.speed, acc_l=target.acceleration)
            return dict(
                plan_id=token,
                instance_id=self.instance,
                identity=identity,
                start=start,
                tcp_pose=self.model.fk(target.goal),
                interpolation="MovL" if target.line else "JointMovJ",
                path=target.line.samples if target.line else None,
                valid_s=valid_s,
                **endpoint,
                # Existing clients may inspect the single endpoint as a list.
                segments=[dict(endpoint, label="TCP 直线" if target.line else "直达")],
                collision_checked=False,
                motion_authorized=False,
            )

    def _execute_point(self, plan_id, *, linear):
        with self._lock:
            if not self.point_allowed or not isinstance(plan_id, str):
                raise ValueError("需要点到点运动预检")
            plan = self._point_plans.pop(plan_id, None)
            if plan is None:
                raise ValueError("预检不存在或已用过，请重新检查")
            expires, identity, start, target = plan
            s = self._ready()
            if (
                time.monotonic() >= expires
                or identity != point.identity(s)
                or not m.near(start, m.start_positions(s))
                or s["feedback_age"] >= 0.12
                or s.get("feedback_frozen")
            ):
                raise ValueError("起点、设置或状态已变化，请重新检查")
            if (target.line is not None) != linear:
                raise ValueError("预检类型与执行请求不一致")
            move = point.validate_move(
                target.goal,
                s.get("wide_anchor") or start,
                s,
                s.get("hardware_anchor") or start,
                self.workspace,
                target.speed,
                self.parameters.values["motion.step_scale"],
                straight=linear,
                acc_j=target.acc_j,
                acc_l=target.acceleration if linear and self.linear_acceleration else None,
            )
            return self._submit(
                "point", m.start_positions(s), list(target.goal), self._generation, wide=move
            )

    def movej(
        self,
        positions=None,
        duration=None,
        *,
        joint_goal_tolerances=None,
        wide=None,
        point_id=None,
        jog=None,
        acc_j=None,
    ):
        if acc_j is not None and (
            not self.hardware or self.stroke or any(v is not None for v in (wide, point_id, jog))
        ):
            raise ValueError("此请求不接受额外的关节加速度")
        if jog is not None:
            if any(
                v is not None for v in (positions, duration, joint_goal_tolerances, wide, point_id)
            ):
                raise ValueError("点动与定位不能混用")
            with self._lock:
                return self._jog(jog)
        if point_id is not None:
            if any(v is not None for v in (positions, duration, joint_goal_tolerances, wide)):
                raise ValueError("点到点执行只接受已预检的编号")
            return self._execute_point(point_id, linear=False)
        if wide is not None:
            if not isinstance(wide, dict) or any(
                v is not None for v in (positions, duration, joint_goal_tolerances)
            ):
                raise ValueError("A wide target must be a single dedicated request")
            if "speed_j" in wide and type(wide["speed_j"]) is not int:
                raise ValueError("速度比例必须是整数")
            return self._wide_joint(**wide)
        goal = m.checked(positions)
        duration_s(duration)
        start, generation = self._snapshot()
        if self.hardware:
            if duration is not None or joint_goal_tolerances is not None:
                raise ValueError("Hardware uses firmware timing and fixed measured tolerances")
            steps = self._steps()
            if m.near(start, goal):
                raise ValueError("Choose a target outside the current arrival tolerance")
            hold = self.state()["hardware_anchor"]
            if hold is None or not fine_step_allowed(start, hold, goal, steps):
                raise ValueError("Outside the single-step or initial commissioning envelope")
            return self._submit(
                "movej",
                start,
                goal,
                generation,
                acc_j=acceleration(acc_j, 1) if not self.stroke else None,
            )
        tolerances = self.parameters.values["motion.goal_tolerances"]
        if joint_goal_tolerances is not None:
            tolerances = m.vector(joint_goal_tolerances)
            if any(not 0 < v <= limit for v, limit in zip(tolerances, [0.01, 0.01, 0.001, 0.01])):
                raise ValueError("Invalid per-axis goal tolerance")
        plan = self.planner.movej(start, goal, duration)
        return self._submit("movej", start, goal, generation, plan, tolerances)

    def trajectory(self, points, joint_names=None):
        start, generation = self._snapshot(sim=True)
        if not isinstance(points, list) or not 1 <= len(points) <= 1000:
            raise ValueError("Expected 1..1000 timed waypoints")
        if joint_names is not None and (
            not isinstance(joint_names, list) or sorted(joint_names) != m.NAMES
        ):
            raise ValueError("Provide the four M1 Pro joints exactly once")
        for p in points:
            if not isinstance(p, dict) or set(p) - {"positions", "time_from_start", "velocities"}:
                raise ValueError("Invalid waypoint fields")
            m.vector(p.get("positions"))
            if "velocities" in p:
                m.vector(p["velocities"])
            if duration_s(p.get("time_from_start")) is None:
                raise ValueError("Expected a waypoint time")
        if points[0]["time_from_start"] == 0:
            order = joint_names or m.NAMES
            if not m.near(start, [points[0]["positions"][order.index(name)] for name in m.NAMES]):
                raise ValueError("Time-zero waypoint differs from the measured start")
        plan = self.planner.trajectory(start, points, joint_names)
        return self._submit("trajectory", start, plan.positions[-1].tolist(), generation, plan)

    def movel(
        self,
        pose=None,
        *,
        point_id=None,
        path_id=None,
        path_pulse=None,
        curve_id=None,
        curve_pulse=None,
        **options,
    ):
        if curve_id is not None or curve_pulse is not None:
            if (
                pose is not None
                or point_id is not None
                or path_id is not None
                or path_pulse is not None
                or options
                or (curve_id is not None and curve_pulse is not None)
            ):
                raise ValueError("Expected only one native curve operation")
            return (
                self._start_curves(curve_id)
                if curve_id is not None
                else self._pulse_lines(curve_pulse)
            )
        if path_id is not None or path_pulse is not None:
            if (
                pose is not None
                or point_id is not None
                or options
                or (path_id is not None and path_pulse is not None)
            ):
                raise ValueError("Expected only one path operation")
            return (
                self._start_lines(path_id) if path_id is not None else self._pulse_lines(path_pulse)
            )
        if point_id is not None:
            if pose is not None or options:
                raise ValueError("直线执行只接受已预检的编号")
            return self._execute_point(point_id, linear=True)
        if pose is None:
            raise ValueError("需要 TCP 目标")
        return self._cartesian(pose, None, **options)

    def movec(self, via, pose, **options):
        if via is None:
            raise ValueError("A circular motion requires a via point")
        return self._cartesian(pose, via, **options)

    def _cartesian(
        self,
        pose,
        via,
        *,
        frame="base",
        speed=None,
        angular_speed=None,
        duration=None,
        time_profile="quintic",
    ):
        start, generation = self._snapshot(sim=True)
        values = self.parameters.values
        speed = values["motion.linear_speed"] if speed is None else speed
        angular_speed = values["motion.angular_speed"] if angular_speed is None else angular_speed
        if any(
            type(v) not in (int, float) or not 0 < v <= limit
            for v, limit in ((speed, 0.04), (angular_speed, 0.5))
        ):
            raise ValueError("Expected a positive SCARA speed within 0.04 m/s and 0.5 rad/s")
        planner = copy.copy(self.planner)
        planner.model = copy.copy(self.model)
        end = planner.model.base_pose(pose, frame)
        through = planner.model.base_pose(via, frame) if via is not None else None
        plan = planner.cartesian(
            start,
            end,
            through,
            duration_s(duration),
            speed,
            angular_speed,
            time_profile=time_profile,
        )
        return self._submit(
            "movel" if via is None else "movec",
            start,
            plan.positions[-1].tolist(),
            generation,
            plan,
        )

    def _handoff(self, task, generation, axis, cancel_epoch):
        """Fence every handoff step. There is one reserved task and no next-goal queue."""

        goal = list(self._goal)

        def current():
            if self.active is not task or self._generation != generation:
                raise RuntimeError("Submission cancelled")
            self._require()
            if time.monotonic() - self._started > 1.2:
                raise RuntimeError("Hardware handoff timed out before dispatch")

        try:
            # The manager rejects claims while disarmed. Never block stop
            # or publication behind a ROS service response.
            jtc = task["controller"] == self.transport.trajectory_controller
            for controller in (None, task["controller"]):
                with self._lock:
                    current()
                self.transport.select(controller)
            while True:
                with self._lock:
                    current()
                    data = self.transport.read()
                    if (
                        data["ros2_control"].get("claimed")
                        and (
                            self.transport.action.server_is_ready()
                            if jtc
                            else self.transport.publisher.get_subscription_count()
                        )
                        and data.get("firmware_input") == "idle"
                    ):
                        break
                time.sleep(0.006)
            with self._lock:
                current()
                if not m.near(self._origin, m.start_positions(data)):
                    raise RuntimeError("Start changed before hardware authorization")
                deadline = self._started + 1.2
            ticket = (
                curve_admission.authorize(
                    self.transport,
                    self._origin,
                    self._curve_segments,
                    valid_until=deadline,
                    cancel_epoch=cancel_epoch,
                )
                if task["kind"] == "curve_path"
                else admission.authorize_target(
                    self.transport,
                    goal,
                    valid_until=deadline,
                    wide_axis=axis,
                    straight=task.get("interpolation") == "MovL",
                    start_path=task["kind"] == "line_path",
                    speed_j=task.get("speed_j"),
                    acc_j=task.get("acc_j") if jtc else None,
                    acc_l=task.get("acc_j")
                    if (
                        (self.linear_acceleration and task["kind"] == "point")
                        or (self._line_acceleration and task["kind"] == "line_path")
                    )
                    and task.get("interpolation") == "MovL"
                    else None,
                    cancel_epoch=cancel_epoch,
                )
            )
            with self._lock:
                current()
                self._ticket = ticket
                if jtc:
                    # JTC sees the actual encoder value, including any small
                    # brake release offset outside the nominal model limits.
                    self._action = JointEndpoint(
                        self.transport, data["positions"], goal, self._hardware_timeout
                    )
                    task["jtc_status"] = "submitted"
                else:
                    self.transport.position(goal)
                self._dispatched = time.monotonic()
                task["handoff_s"] = self._dispatched - self._started
                task["firmware_status"] = "prepared"
        except Exception as exc:
            with self._lock:
                if (
                    self.active is task
                    and self._generation == generation
                    and not self.stopping.is_set()
                ):
                    self._abort(f"Submission failed: {exc}")

    def _submit(
        self, kind, start, goal, generation, plan=None, tolerances=None, *, wide=None, acc_j=None
    ):
        with self._lock:
            if self.hardware:
                cancel_epoch = admission.cancel_generation()
            current = self._ready()
            if (
                generation != self._generation
                or self.jog_session
                or not m.near(start, m.start_positions(current))
            ):
                raise RuntimeError("Control state or pose changed while planning")
            if self.workspace and (problem := setup_issue(current)):
                raise ValueError(problem)
            if self.hardware:
                m.measured(m.start_positions(current))

            def check_path(s):
                if self.wide_allowed and not path_allowed(
                    s["wide_anchor"] or s["positions"],
                    m.start_positions(s),
                    goal,
                    s["hardware_anchor"],
                    self.workspace,
                ):
                    raise ValueError("目标不在当前允许的运动范围内")

            check_path(current)
            if current.get("attach_pending"):
                # No startup or read-side arming. Only an already validated
                # command may bind the powered drive, under the submission lock.
                attached = self._arm(current)
                if (
                    not self.armed
                    or not attached["command_ready"]
                    or not m.near(start, m.start_positions(attached))
                ):
                    raise RuntimeError("接入期间位置变化，未发送目标")
                check_path(attached)
                if kind in ("point", "curve_path"):
                    point.validate_move(
                        goal,
                        attached["wide_anchor"],
                        attached,
                        attached["hardware_anchor"],
                        self.workspace,
                        wide.speed,
                        self.parameters.values["motion.step_scale"],
                        straight=wide.line is not None,
                        acc_j=wide.acceleration if not wide.line else None,
                        acc_l=wide.acceleration if wide.line and self.linear_acceleration else None,
                    )
                elif wide:
                    WideMove.validate(
                        wide.axis,
                        goal,
                        attached["wide_anchor"],
                        attached,
                        self.parameters.values["motion.step_scale"],
                        attached["hardware_anchor"],
                        self.workspace,
                        speed_j=wide.speed,
                        acc_j=wide.acceleration,
                    )
                elif not fine_step_allowed(
                    attached["positions"], attached["hardware_anchor"], goal, self._steps()
                ):
                    raise ValueError("接入后目标超出单步范围")
            self._goal = goal
            self._origin = list(start)
            self._action = None
            self._ticket = None
            self._settled = None
            self._tolerances = tolerances or self.parameters.values.get(
                "motion.goal_tolerances", m.TOL
            )
            direct = bool(wide and wide.line) if self.hardware else plan.duration == 0
            if plan is not None and plan.duration > 120:
                raise ValueError("Plan exceeds 120 s; split into shorter paths")
            name = (
                self.transport.position_controller
                if direct
                else self.transport.trajectory_controller
            )
            if not self.hardware:
                try:
                    self.transport.select(name)
                    self._require()
                    if direct:
                        self.transport.position(goal)
                    else:
                        _, self._action = self.transport.trajectory(
                            plan,
                            self._tolerances,
                            0.01,
                            self.parameters.values["motion.goal_timeout"],
                        )
                except Exception as exc:
                    self._abort(f"Submission failed: {exc}")
                    raise
            self._generation += 1
            self._started = time.monotonic()
            self.active = dict(
                id=uuid.uuid4().hex,
                kind=kind,
                status="running",
                duration=5.0 if self.hardware else float(plan.duration),
                progress=0.0,
                controller=name,
                positions=goal,
                error="",
            )
            self.history[self.active["id"]] = self.active
            if len(self.history) > 128:
                self.history.pop(next(iter(self.history)))
            self._event(kind + " · " + name)
            if self.hardware:
                if acc_j is not None:
                    self.active["acc_j"] = acc_j
                self._dispatch_target(wide, cancel_epoch)
            return copy.deepcopy(self.active)

    def _dispatch_target(self, move, cancel_epoch):
        self._require()
        self._hardware_timeout = 7
        self.active["firmware_status"] = "admitting"
        if move:
            self.active.update(axis=move.axis, speed_j=move.speed, acc_j=move.acceleration)
            if move.axis == 0:
                self._hardware_timeout = 2 + point.timeout(
                    move.start, move.target, move.speed, move.line is not None
                )
                self.active.update(
                    interpolation="MovL" if move.line else "JointMovJ",
                    duration=self._hardware_timeout,
                    segment=1,
                    segments=1,
                    segment_positions=list(self._goal),
                    completed=[],
                )
        if self.active["kind"] in ("line_path", "curve_path"):
            self._line_id = self.active["id"]
            self._hardware_timeout = 2 + sum(
                point.timeout(x.start, x.target, x.speed, True) for x in self._lines
            )
            self.active.update(
                segments=len(self._lines),
                positions=list(self._lines[-1].target),
                duration=self._hardware_timeout,
            )
            if self.active["kind"] == "curve_path":
                self.active["interpolation"] = "native_curve_v1"
        self._dispatch_thread = threading.Thread(
            target=self._handoff,
            args=(self.active, self._generation, move.axis if move else None, cancel_epoch),
            name="m1-single-target",
            daemon=True,
        )
        self._dispatch_thread.start()

    def _advance(self, data, now, dt):
        if self.jog_session:
            self._advance_jog(now, data)
        if not self.active:
            return
        elapsed = now - self._started
        if self.hardware:
            task = data.get("firmware_motion", {})
            if (
                self.active["kind"] in ("line_path", "curve_path")
                and now - self._line_pulse >= PULSE_TIMEOUT
            ):
                raise RuntimeError("Linear path client heartbeat expired")
            if elapsed > self._hardware_timeout:
                raise RuntimeError("Firmware result timeout; verify stop")
            if self._ticket is None:
                if elapsed > 1.2 and not self.stopping.is_set():
                    raise RuntimeError("Hardware handoff timed out before dispatch")
                return
            if self._action is not None and self._action.poll(self.active, elapsed):
                self._action = None
            if task.get("id") != self._ticket:
                if now - self._dispatched > 0.5:
                    raise RuntimeError("Firmware motion identity mismatch")
                return
            if self.active["kind"] == "curve_path":
                self._advance_curves(data, now, task)
                return
            if self.active["kind"] == "line_path":
                self._advance_lines(data, now, task)
                return
            if "start_observed" in task:
                self.active.update(
                    start_observed=task["start_observed"],
                    post_drag_reset=task.get("post_drag_reset", False),
                    queue_running_at_send=task["queue_running_at_send"],
                )
            if task.get("no_start"):
                # ACK is not execution. Stop and verify a cleared queue; never
                # repeat the goal or reuse the old controller reference.
                self.active.update(firmware_status="aborted", no_start=True)
                self._hold(task["error"], failed=True)
                if not self.stopping.is_set():
                    self._stop_latched = False
                return
            # Never infer physical progress from the firmware deadline. Use
            # the most significant axis in units of its arrival tolerance.
            axis = max(range(4), key=lambda i: abs(self._goal[i] - self._origin[i]) / m.TOL[i])
            advance = (data["positions"][axis] - self._origin[axis]) / (
                self._goal[axis] - self._origin[axis]
            )
            self.active["progress"] = float(max(0.0, min(0.99, advance)))
            self.active["firmware_status"] = task["status"]
            if task["status"] == "succeeded":
                if self._action is not None:
                    return
                if self.active["kind"] == "point" and (
                    data.get("feedback_frozen") or data["feedback_age"] >= 0.12
                ):
                    return
                if not m.near(data["positions"], self._goal):
                    raise RuntimeError("Firmware settled away from the authorized target")
                if self.active["kind"] == "point":
                    self.active["completed"] = [
                        dict(
                            positions=list(data["positions"]),
                            timestamp_ms=data["timestamp_ms"],
                            joint_velocities=list(data["velocities"]),
                            speed_j=self.active["speed_j"],
                            acc_j=self.active["acc_j"],
                        )
                    ]
                self.active["measured_speeds"] = copy.deepcopy(task.get("measured_speeds"))
                self._finish("succeeded")
            elif task["status"] in ("aborted", "cancelled"):
                raise RuntimeError(task.get("error") or "Firmware motion interrupted")
            return
        duration = self.active["duration"]
        self.active["progress"] = min(1.0, elapsed / duration) if duration else 1.0
        if elapsed > duration + self.parameters.values["motion.goal_timeout"] + 0.15:
            raise RuntimeError("Motion did not reach a confirmed stable endpoint")
        if self._action is not None:
            if not self._action.done():
                return
            result = self._action.result()
            self._action = None
            if result.status != 4 or result.result.error_code != 0:
                raise RuntimeError(
                    result.result.error_string or f"Trajectory action status {result.status}"
                )
        if (
            m.near(data["positions"], self._goal, self._tolerances)
            and max(map(abs, data["velocities"])) <= 0.01
        ):
            if self._settled is None:
                self._settled = now
            if now - self._settled >= 0.06:
                self._finish("succeeded")
        else:
            self._settled = None
