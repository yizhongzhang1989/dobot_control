"""SI trajectory planning, exclusive ROS controller selection and measured results."""

import copy
import threading
import math
import time
import uuid

import numpy as np

from . import admission, model as m
from .clearance import require_clear
from .wide import WideMove, fine_step_allowed, path_allowed, setup_issue


def duration_s(value):
    if value is not None and (
        type(value) not in (float, int) or not math.isfinite(value) or not 0 <= value <= 120
    ):
        raise ValueError("Expected a finite duration of at most 120 seconds")
    return value


class Motions:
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

    def motion(self, motion_id):
        with self._lock:
            if motion_id not in self.history:
                raise ValueError("Unknown motion")
            return copy.deepcopy(self.history[motion_id])

    def _snapshot(self, *, sim=False):
        with self._lock:
            if sim and self.hardware:
                raise RuntimeError("This motion is unavailable on the four-axis queue firmware")
            start = self._ready()["positions"]
            if self.stream:
                raise RuntimeError("Stop streaming before submitting a plan")
            return np.asarray(start), self._generation

    def _wide_joint(
        self, *, axis, position, anchor, start, frames_revision, feedback_generation, speed_j=None
    ):
        with self._lock:
            if not self.wide_allowed:
                raise RuntimeError("Large travel not authorized for this manager")
            state = self._ready()
            # Before the first accepted command the UI previews from the
            # live pose. Never let a client choose the cumulative origin.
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
            )
            return self._submit("wide_joint", state["positions"], q, self._generation, wide=move)

    def movej(self, positions=None, duration=None, *, joint_goal_tolerances=None, wide=None):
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
            return self._submit("movej", start, goal, generation)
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

    def movel(self, pose, **options):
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

        def current():
            if self.active is not task or self._generation != generation:
                raise RuntimeError("Submission cancelled")
            self._require()
            if time.monotonic() - self._started > 1.2:
                raise RuntimeError("Hardware handoff timed out before dispatch")

        try:
            # The manager rejects claims while disarmed. Never block stop
            # or publication behind a ROS service response.
            for controller in (None, self.transport.position_controller):
                with self._lock:
                    current()
                self.transport.select(controller)
            while True:
                with self._lock:
                    current()
                    data = self.transport.read()
                    if (
                        data["ros2_control"].get("claimed")
                        and self.transport.publisher.get_subscription_count()
                        and data.get("firmware_input") == "idle"
                    ):
                        break
                time.sleep(0.006)
            with self._lock:
                current()
                if not m.near(self._origin, data["positions"]):
                    raise RuntimeError("Start changed before hardware authorization")
                deadline = self._started + 1.2
            ticket = admission.authorize_target(
                self.transport,
                task["positions"],
                valid_until=deadline,
                wide_axis=axis,
                speed_j=task.get("speed_j"),
                cancel_epoch=cancel_epoch,
            )
            with self._lock:
                current()
                self._ticket = ticket
                self.transport.position(task["positions"])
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

    def _submit(self, kind, start, goal, generation, plan=None, tolerances=None, *, wide=None):
        with self._lock:
            if self.hardware:
                cancel_epoch = admission.cancel_generation()
            current = self._ready()
            if (
                generation != self._generation
                or self.stream
                or not m.near(start, current["positions"])
            ):
                raise RuntimeError("Control state or pose changed while planning")
            if self.workspace and (problem := setup_issue(current)):
                raise ValueError(problem)
            if self.hardware:
                require_clear(current["positions"], goal)

            def check_path(s):
                if self.wide_allowed and not path_allowed(
                    s["wide_anchor"] or s["positions"],
                    s["positions"],
                    goal,
                    s["hardware_anchor"],
                    self.workspace,
                ):
                    raise ValueError("路径超出当前工作区，请分轴移动并核对 J3 高度及区域边界")

            check_path(current)
            if current.get("attach_pending"):
                # No startup or read-side arming. Only an already validated
                # command may bind the powered drive, under the submission lock.
                attached = self._arm(current)
                if (
                    not self.armed
                    or not attached["command_ready"]
                    or not m.near(start, attached["positions"])
                ):
                    raise RuntimeError("接入期间位置变化，未发送目标")
                check_path(attached)
                if wide:
                    WideMove.validate(
                        wide.axis,
                        goal,
                        attached["wide_anchor"],
                        attached,
                        self.parameters.values["motion.step_scale"],
                        attached["hardware_anchor"],
                        self.workspace,
                        speed_j=wide.speed,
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
            direct = self.hardware or plan.duration == 0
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
                self.active["firmware_status"] = "admitting"
                if wide:
                    self.active.update(axis=wide.axis, speed_j=wide.speed, acc_j=wide.acceleration)
                self._dispatch_thread = threading.Thread(
                    target=self._handoff,
                    args=(
                        self.active,
                        self._generation,
                        wide.axis if wide else None,
                        cancel_epoch,
                    ),
                    name="m1-single-target",
                    daemon=True,
                )
                self._dispatch_thread.start()
            return copy.deepcopy(self.active)

    def _stream(self, kind, values, frame=None):
        if self.hardware:
            raise RuntimeError("Firmware queue does not support periodic position commands")
        with self._lock:
            state = self._ready()
            if self.stream is None:
                self.transport.select(self.transport.position_controller)
                self._require()
                self._command = state["positions"].copy()
                self._generation += 1
            self.stream = dict(kind=kind, values=values, frame=frame, time=time.monotonic())
            return dict(accepted=True, streaming=True)

    def servo_joints(self, positions):
        return self._stream("servo_joints", m.checked(positions))

    def servo_pose(self, pose):
        with self._lock:
            seed = self._ready()["positions"]
            return self._stream("servo_pose", self.model.ik(pose, seed))

    def servo_twist(self, linear, angular, frame="base"):
        x, y, z = m.vector(linear, 3)
        a, b, r = m.vector(angular, 3)
        if (
            frame not in ("base", "base_link", "tool", "tcp", "reference")
            or a
            or b
            or self.hardware
            or math.hypot(x, y, z) > self.parameters.values["motion.linear_speed"] + 1e-9
            or abs(r) > self.parameters.values["motion.angular_speed"] + 1e-9
        ):
            raise ValueError("Expected an allowed, bounded SCARA twist (XYZ and yaw)")
        return self._stream("servo_twist", [x, y, z, r], frame)

    def _advance_stream(self, now, dt, data):
        if now - self.stream["time"] >= self.parameters.values["motion.stream_timeout"]:
            self.stream = None
            self._generation += 1
            self.transport.select(None)
            self._event("实时流已超时，停止推进目标")
            return
        goal = self.stream["values"]
        q = self._command
        if self.stream["kind"] == "servo_twist":
            x, y, z, r = m.xyzr(self.model.fk(q))
            dx, dy, dz, dr = goal
            frame = self.stream["frame"]
            angle = (
                r
                if frame in ("tcp", "tool")
                else m.xyzr(self.model.reference)[3]
                if frame == "reference"
                else 0.0
            )
            c, s = math.cos(angle), math.sin(angle)
            goal = self.model.ik(
                m.pose(
                    x + (c * dx - s * dy) * dt, y + (s * dx + c * dy) * dt, z + dz * dt, r + dr * dt
                ),
                q,
            )
        delta = np.subtract(goal, q)
        scale = max(1.0, float(np.max(np.abs(delta) / (self.planner.velocity * dt))))
        self._command = m.checked((np.asarray(q) + delta / scale).tolist())
        self.transport.position(self._command)

    def _advance(self, data, now, dt):
        if self.stream:
            self._advance_stream(now, dt, data)
        if not self.active:
            return
        elapsed = now - self._started
        if self.hardware:
            task = data.get("firmware_motion", {})
            if elapsed > 7:
                raise RuntimeError("Firmware result timeout; verify stop")
            if self._ticket is None:
                if elapsed > 1.2 and not self.stopping.is_set():
                    raise RuntimeError("Hardware handoff timed out before dispatch")
                return
            if task.get("id") != self._ticket:
                if now - self._dispatched > 0.5:
                    raise RuntimeError("Firmware motion identity mismatch")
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
                if not m.near(data["positions"], self._goal):
                    raise RuntimeError("Firmware settled away from the authorized target")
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
