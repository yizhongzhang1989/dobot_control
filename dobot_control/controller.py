"""M1 Pro application lifecycle over the standard ROS 2 controllers.

The only path to actuator references is the controller_manager transport.
Hardware joint targets use zero-time JTC actions. Linear moves and native
jogs use the forward controller. Firmware completion is checked independently.
"""

from __future__ import annotations

from collections import deque
import copy
import threading
import time
import uuid

from robot_application_toolkit.control_lease import ControlLease

from . import admission, model as m, wide, point, line_path, curve_path
from .configuration import Configuration
from .hardware import STEP, FREEZE_LIMIT
from .motions import Motions, motion_summary
from .vertical import VerticalStroke


class Controller(Motions, Configuration):
    shared_commands = True

    def __init__(
        self,
        transport,
        model,
        *,
        backend="sim",
        allow_motion=False,
        root=None,
        settings_file=None,
        host=None,
    ):
        if backend not in ("sim", "hardware") or type(allow_motion) is not bool:
            raise ValueError("Invalid deployment")
        self.transport = transport
        self.backend = backend
        self.hardware = backend == "hardware"
        self.writable = not self.hardware or allow_motion
        self.model = model
        self.instance = uuid.uuid4().hex
        self._lock = threading.RLock()
        # Standard sequence actions reserve the command source through hold.
        # Without an active sequence, ordinary ROS commands remain shared.
        self.sequence_lease = ControlLease(lock=self._lock)
        self.closed = threading.Event()
        self.stopping = threading.Event()
        self._stop_signal_lock = threading.RLock()
        self._stop_callers = 0
        self.armed = False
        self._arming_thread = None
        self._stop_latched = False
        self.anchor = None
        self.fault = ""
        self.stop_unconfirmed = False
        self.last_fault = None
        self.active = None
        self.history = {}
        self.jog_session = None
        self._generation = 0
        self._events = deque(maxlen=50)
        self._controllers = {}
        self._heartbeat_deadline = 0.0
        self._heartbeat_enabled = False
        self._threads = []
        self._dispatch_thread = None
        sample = transport.read()
        self.point_allowed = bool(
            self.hardware
            and self.writable
            and sample.get("point_motion")
            and sample.get("wide_motion")
        )
        self.linear_acceleration = self.point_allowed and sample.get("linear_acceleration") is True
        self.surveyed = sample.get("workspace_spec") is not None
        self.jog_allowed = self.point_allowed and sample.get("native_jog") is True
        self.workspace = point.workspace_for(sample.get("workspace_spec"), host, self.point_allowed)
        self._point_plans = {}
        self._line_review = self._line_id = None
        self._line_records = []
        self._curve_review = None
        self._curves_supported = self.point_allowed and sample.get("native_curve_path") is True
        self._curve_max_segments = (
            curve_path.loaded_capacity(sample) if self._curves_supported else 0
        )
        self._lines_supported = bool(self.point_allowed and sample.get("linear_path"))
        self._line_max_speed = 100 if sample.get("linear_path_full_speed") is True else 5
        self._line_acceleration = sample.get("linear_path_acceleration") is True
        self.stroke = VerticalStroke.parse(sample.get("vertical_stroke"))
        self.wide_allowed = bool(
            self.hardware and self.writable and sample.get("wide_motion") and not self.stroke
        )
        if (
            self.hardware
            and self.writable
            and not sample.get("ros2_control", {}).get("verified_stop_recovery")
        ):
            raise RuntimeError(
                "Rebuild robot_python_hardware with verified stop recovery before commissioning"
            )
        if (
            sample.get("backend") != backend
            or sample.get("joint_names") != m.NAMES
            or sample.get("read_only") is not (not self.writable)
        ):
            raise RuntimeError("Controller manager backend, permission or joint identity mismatch")
        self._init_configuration(root, settings_file)
        self._event("ros2_control 已连接 · " + ("真机" if self.hardware else "仿真"))

    def _event(self, message, level="info"):
        self._events.append(dict(time=time.time(), level=level, message=str(message)[:360]))

    def _steps(self):
        scale = self.parameters.values.get("motion.step_scale", 1.0)
        return [v * scale for v in (self.stroke.steps if self.stroke else STEP)]

    def info(self):
        with self._lock:
            ns = self.transport.namespace
            capabilities = [
                "state",
                "frames",
                "ros2_control",
                "settings",
                "diagnostics",
                "commanded_tcp_state",
            ]
            if self.writable:
                capabilities += [
                    "shared_commands",
                    "enable",
                    "disable",
                    "stop",
                    "movej",
                    "tool_configuration",
                    "reference_frame",
                    "calibration",
                    "runtime_settings",
                    "named_tcp",
                ]
            if self.hardware and self.writable and not self.stroke:
                capabilities.append("joint_acceleration")
            if self.hardware and self.writable:
                capabilities.append("clear_fault")
            if self.wide_allowed:
                capabilities.extend(["wide_joint", "wide_joint_speed", "adopt_verified_stop"])
            if self.point_allowed:
                capabilities.extend(
                    [
                        "point_motion",
                        "joint_endpoint_action",
                        "tcp_linear",
                        "movel",
                    ]
                )
            if self.linear_acceleration:
                capabilities.append("linear_acceleration")
            if self.jog_allowed:
                capabilities.append("native_jog")
            if self._lines_supported:
                capabilities.append("linear_path")
            if self._curves_supported:
                capabilities.append("native_curve_path")
            if getattr(self, "sequence_profile", None):
                capabilities.append("moveit_sequence")
            if not self.hardware:
                capabilities += [
                    "trajectory",
                    "movel",
                    "movec",
                    "cartesian_path_preview",
                    "per_motion_joint_tolerance",
                    "optional_joint_velocity_limits",
                ]
            return dict(
                self.model.metadata(),
                api_version="1.0",
                model="Dobot M1 Pro",
                backend=self.backend,
                instance_id=self.instance,
                read_only=not self.writable,
                control_framework="ros2_control",
                moveit_sequence=self.sequence_provider.profile()
                if getattr(self, "sequence_provider", None)
                else None,
                tcp_sequence_limits=(
                    point.limits(self.workspace, linear_acceleration=self.linear_acceleration)
                    if self.hardware and self.point_allowed
                    else dict(
                        max_linear_speed=100,
                        max_linear_acceleration=100,
                        linear_directions={
                            k: dict(default_acc_l=100) for k in ("up", "down", "horizontal")
                        },
                    )
                    if not self.hardware
                    else None
                ),
                self_collision_check=False,
                control_rate_hz=125.0,
                feedback_timeout=0.2,
                feedback_freeze_limit=FREEZE_LIMIT if self.hardware else None,
                position_source="QActual" if self.hardware else "simulation",
                trajectory_timing="firmware" if self.hardware else "ros2_control",
                capabilities=capabilities,
                native_curve_limits=curve_path.limits(self._curve_max_segments)
                if self._curves_supported
                else None,
                linear_path_limits=line_path.limits(
                    self._line_max_speed, acceleration=self._line_acceleration
                )
                if self._lines_supported
                else None,
                calibration_available=self.writable,
                units=dict(
                    joints=["rad", "rad", "m", "rad"],
                    position="m",
                    orientation="xyzw",
                    efforts="MActual (vendor units)" if self.hardware else "simulated",
                ),
                hardware_step_limit=self._steps() if self.hardware else None,
                point_limits=point.limits(
                    self.workspace, linear_acceleration=self.linear_acceleration
                )
                if self.point_allowed
                else None,
                vertical_stroke=self.stroke.snapshot() if self.stroke else None,
                goal_timeout=self.parameters.values.get("motion.goal_timeout", 5.0),
                joint_goal_tolerances=self.parameters.values.get(
                    "motion.goal_tolerances", list(m.TOL)
                ),
                ros2_control=dict(
                    manager=ns + "/controller_manager",
                    trajectory=ns
                    + "/"
                    + self.transport.trajectory_controller
                    + "/follow_joint_trajectory",
                ),
                namespace=ns,
                firmware=None,
            )

    def _workspace_limits(self, state):
        """Use the same measured position for display and enable preflight."""
        q = state["positions"]
        if not self.wide_allowed or self.armed or not q:
            return False, False
        q = m.start_positions(state)
        fine = state.get("fine_anchor")
        inside = wide.inside(
            state.get("wide_anchor") or q,
            wide.held_position(q, fine),
            wide.ROUNDING,
            self.workspace,
        )
        return not inside, bool(fine and not m.near(q, fine, STEP))

    def _enable_issue(self, state, frames):
        """Report configuration mismatches before selecting a controller or arming."""
        if not self.hardware or not self.workspace or not state.get("connected"):
            return ""
        if self.surveyed and frames["tcp"]["active"] != "flange":
            return "现场工作区只适用于已核实的法兰配置"
        return wide.setup_issue(state)

    def _reviewed_stop(self, state):
        candidate = state.get("stop_candidate")
        fault = self.last_fault or {}
        action = fault.get("motion_id")
        if (
            not candidate
            or not self.wide_allowed
            or not state["positions"]
            or self.armed
            or state.get("enabled")
            or state["errors"]
            or state["stop_unconfirmed"]
            or state["recovery_required"]
            or not action
            or fault.get("firmware_id") != candidate["firmware_id"]
            or fault.get("frames_revision") != self.model.revision
            or self.history.get(action, {}).get("status") != "aborted"
            or state["frames"]["tcp"]["active"] != "flange"
        ):
            return None
        try:
            self.calibration_session.require_stationary(state)
        except (RuntimeError, ValueError, TypeError):
            return None
        return dict(
            candidate,
            motion_id=action,
            frames_revision=self.model.revision,
            instance_id=self.instance,
        )

    def state(self):
        with self._lock:
            s = self.transport.read()
            s.pop("workspace_spec", None)
            s.pop("firmware_epoch", None)
            if s.get("backend") != self.backend or s.get("joint_names") != m.NAMES:
                s.update(connected=False, command_ready=False, errors=["hardware identity changed"])
            if not s.get("connected"):
                s.update(
                    positions=[],
                    velocities=[],
                    efforts=[],
                    target_positions=[],
                    tcp_pose=None,
                    command_ready=False,
                )
            q = s["positions"]
            frames = self.frames()
            fine = s.get("fine_anchor")
            # Filter stationary encoder noise against the endpoint actually
            # dispatched for this gesture, not its original start or a newer
            # unsent request. The measured pose remains available unmodified.
            hold = fine
            task = s.get("firmware_motion") or {}
            if (
                self.jog_session
                and task.get("status") == "tracking"
                and self.jog_session.get("ticket") == task.get("id")
                and task.get("id") is not None
            ):
                hold = task["positions"]
            # In wide mode a cleared fine reference must stay retired.
            if not self.wide_allowed and not fine:
                fine = self.anchor
            outside, rearm = self._workspace_limits(s)
            reference = m.feedback_reference(m.start_positions(s)) if q else []
            limits = [
                name
                for name, v, (lo, hi, _) in zip(m.NAMES, reference, m.BOUNDS)
                if not lo <= v <= hi
            ]
            graph = s.get("ros2_control", {})
            teach = s.get("physical_teach") or {}
            guiding = teach.get("active") or teach.get("pending")
            enable_issue = "" if self.armed else self._enable_issue(s, frames)
            available = (
                self.writable
                and s.get("enabled")
                and not self.fault
                and not s["errors"]
                and not self.active
                and not self.stopping.is_set()
                and self._arming_thread is None
                and not guiding
            )
            ready = bool(available and self.armed and s.get("command_ready"))
            attach = bool(
                available
                and self.hardware
                and s.get("attachable")
                and s.get("connected")
                and not self.armed
                and not self.jog_session
                and not self.closed.is_set()
                and not self.stop_unconfirmed
                and not s.get("stop_unconfirmed")
                and not s.get("recovery_required")
                and s["feedback_age"] < 0.12
                and not any(graph.get(k) for k in ("armed", "claimed", "stopping"))
                and not outside
                and not rearm
                and not limits
                and len(q) == len(m.NAMES)
                and (fine is None or m.near(q, fine, STEP))
                and not enable_issue
            )
            if attach and fine is None:
                fine = reference
            flange = s.get("tcp_pose") if self.hardware else (m.fk(q) if q else None)
            target = s.get("native_target_positions") if self.hardware else s["target_positions"]
            target = target if s.get("connected") and target else []
            mode = s.get("device_mode", "idle" if s["enabled"] else "disabled")
            if not s["connected"]:
                mode = "offline"
            elif self.active:
                mode = "running"
            elif self.jog_session:
                mode = self.jog_session["kind"]
            elif self._arming_thread is not None:
                mode = "attaching"
            elif s["errors"] or self.fault:
                mode = "fault"
            elif teach.get("pending") or s.get("drag"):
                mode = "drag"
            errors = list(s["errors"])
            if self.fault and self.fault not in errors:
                errors.append(self.fault)
            s.update(
                backend=self.backend,
                instance_id=self.instance,
                mode=mode,
                timestamp=time.time(),
                control_framework="ros2_control",
                read_only=not self.writable,
                # Preserve the released-stop receipt. attach_pending describes
                # eligibility for a NEW command; reads never clear the latch.
                command_ready=ready or (attach and not self._stop_latched),
                attach_pending=attach,
                stop_latched=self._stop_latched,
                command_generation=self._generation,
                joint_names=list(m.NAMES),
                errors=errors,
                frames=frames,
                settings_revision=self.parameters.revision,
                hardware_anchor=fine,
                control_positions=reference,
                wide_joint=wide.describe(
                    s.get("wide_anchor"),
                    s,
                    self.parameters.values["motion.step_scale"],
                    hold,
                    self.workspace,
                )
                if self.wide_allowed and q
                else None,
                hardware_step_limit=self._steps() if self.hardware else None,
                outside_workcell=outside,
                rearm_outside_anchor=rearm,
                outside_command_limits=limits,
                enable_issue=enable_issue,
                motion=motion_summary(self.active, completed_count=len(self._line_records)),
                streaming=self.jog_session is not None,
                last_motion=motion_summary(next(reversed(self.history.values()), None)),
                stop_unconfirmed=self.stop_unconfirmed or bool(s.get("stop_unconfirmed")),
                recovery_required=bool(self.fault or s.get("recovery_required")),
                controllers=self._controllers,
                events=list(self._events)[-12:],
                last_fault=copy.deepcopy(self.last_fault),
                flange_pose=flange,
                tcp_pose=self.model.tcp_pose(flange) if flange else None,
                # Native ToolVectorActual and QActual are separate firmware
                # observations. Preserve both: Cartesian sequence geometry must
                # start at the FK of the exact joint sample in its start state.
                kinematic_tcp_pose=self.model.fk(q) if q else None,
                target_positions=target,
                target_tcp_pose=self.model.fk(target) if target else None,
            )
            if s["wide_joint"] and reference != q and not limits:
                # Never copy an out-of-range encoder count into an editable TCP goal.
                s["wide_joint"]["held_tcp_pose"] = self.model.fk(s["wide_joint"]["held"])
            if s.get("stop_candidate"):
                s["stop_candidate"] = self._reviewed_stop(s)
            if (
                self.hardware
                and self.writable
                and (
                    errors
                    or s["stop_unconfirmed"]
                    or s["recovery_required"]
                    or s.get("robot_mode") == 9
                )
            ):
                s["fault_review"] = dict(
                    admission.fault_context(s),
                    instance_id=self.instance,
                    command_generation=self._generation,
                )
            return s

    def _require(self):
        if not self.writable or self.closed.is_set() or self.stopping.is_set():
            raise RuntimeError("Read-only, closed or stopping controller")
        self._arming_guard()

    def _arming_guard(self):
        if self._arming_thread not in (None, threading.get_ident()):
            raise RuntimeError("Controller attachment is in progress")

    def _ready(self):
        self._require()
        self._sequence_guard()
        s = self.state()
        if not (s["command_ready"] or s.get("attach_pending")):
            raise RuntimeError("Motion gate closed: verify feedback, stop and enable")
        return s

    def _sequence_guard(self):
        self._arming_guard()
        if self.sequence_lease.snapshot()["active"]:
            self.sequence_lease.require()

    def hold_reference(self, *, action, candidate, confirmed):
        """Accept only the exact measured, disabled stop. Never issue a motion or power command."""
        with self._lock:
            self._require()
            if not self.wide_allowed or action != "adopt_verified_stop" or confirmed is not True:
                raise RuntimeError("Explicit confirmation of a verified stop is required")
            self._stationary()
            cancel_epoch = admission.cancel_generation()
            s = self.state()
            current = s.get("stop_candidate")
            if (
                not current
                or candidate != current
                or self.active
                or self.jog_session
                or self.armed
                or self.stopping.is_set()
                or s["feedback_age"] >= 0.12
                or not m.near(s["positions"], current["positions"])
                or any(s["ros2_control"].get(k) for k in ("armed", "claimed", "stopping"))
            ):
                raise RuntimeError("停点证据已失效，请重新核对现场和反馈")
            admission.adopt_stop(
                self.transport,
                current["positions"],
                valid_until=time.monotonic() + 1.2,
                cancel_epoch=cancel_epoch,
            )
            self._generation += 1
            self._event("已采用实测失能停点 · " + current["motion_id"])
            return dict(
                motion_id=current["motion_id"], positions=current["positions"], adopted=True
            )

    def _power(self, enabled, attach=None, cancel_epoch=None):
        self.transport.select(None)
        if self.hardware:
            if attach is not None:
                admission.authorize_attach(self.transport, attach, cancel_epoch)
            else:
                admission.authorize_enable(self.transport, enabled)
        self._require()
        self.transport.set_enabled(enabled)

    def enable(self):
        return self._arm()

    def _arm(self, attach=None):
        with self._lock:
            self._sequence_guard()
            cancel_epoch = None
            self._require()
            if self._dispatch_thread and self._dispatch_thread.is_alive():
                raise RuntimeError("Wait for the previous controller handoff to finish")
            if self.fault or self.active or self.jog_session:
                raise RuntimeError("Stop and confirm recovery before enabling")
            if self.armed:
                return self._ready()
            data = self.transport.read()
            if (
                not data["connected"]
                or data.get("stop_unconfirmed")
                or data.get("recovery_required")
            ):
                raise RuntimeError("Need fresh feedback and confirmed stop")
            if self.hardware:
                if data.get("robot_mode") == 9 or data.get("controller_alarm"):
                    raise RuntimeError(
                        (data.get("controller_alarm") or {}).get("message")
                        or "控制器报警，不能使能"
                    )
                m.measured(m.start_positions(data))
                if data.get("external_power"):
                    if not data.get("attachable"):
                        raise RuntimeError("驱动已使能，等待空闲和稳定反馈")
                    if attach is None:
                        attach = data
                if attach is not None and (
                    not data.get("attachable")
                    or not m.near(data["positions"], attach["positions"])
                    or any(
                        data[k] != attach[k] for k in ("feedback_generation", "takeover_generation")
                    )
                ):
                    raise RuntimeError("使能状态或起点已变化，请重新核对")
                cancel_epoch = admission.cancel_generation() if attach is not None else None
                outside, rearm = self._workspace_limits(data)
                if outside:
                    raise RuntimeError("当前姿态不在本站配置的调试工作区内")
                if rearm:
                    raise RuntimeError("上次控制会话未正常结束，请核对停点；这不是机器人定位误差")
                if issue := self._enable_issue(data, self.frames()):
                    raise RuntimeError(issue)
            # Keep the existing serialized power-on path. Attachment has no
            # power transition and uses a signed cancellation epoch; it can
            # wait outside the state lock while preserving exclusive admission.
            if attach is None:
                return self._finish_arm(attach, cancel_epoch, self._generation)
            self._arming_thread = threading.get_ident()
            generation = self._generation
        try:
            return self._finish_arm(attach, cancel_epoch, generation)
        finally:
            with self._lock:
                self._arming_thread = None

    def _finish_arm(self, attach, cancel_epoch, generation):
        try:
            with self._lock:
                if attach is None:
                    self.transport.select(None)
                self.transport.watchdog(True)
                # Enabling blocks this loop while the drive changes mode.
                # Thereafter only progress of the controller refreshes the
                # watchdog, independent of dashboards or incoming commands.
                self._heartbeat_deadline = time.monotonic() + 3.0
                self._heartbeat_enabled = True
            self._power(True, attach, cancel_epoch)
            with self._lock:
                self._require()
                if generation != self._generation:
                    raise RuntimeError("Controller stopped during attachment")
                data = self.transport.read()
                if not data["enabled"] or not data["command_ready"] or data["errors"]:
                    raise RuntimeError("Enable was not confirmed by the hardware")
                self.armed = True
                self._stop_latched = False
                if self.hardware and not self.wide_allowed and self.anchor is None:
                    self.anchor = m.measured(m.start_positions(data))
                self._generation += 1
                self._arming_thread = None
                self._event("已接入运行中的驱动" if attach is not None else "使能已确认")
                return self.state()
        except Exception as exc:
            with self._lock:
                self._abort("Enable failed: " + str(exc))
            raise

    def _disable_in_alarm(self, state):
        """Use a single signed power-off transaction even with a latched manager."""
        if self.active or self.jog_session or self.armed:
            raise RuntimeError("正在停止运动，请核实现场状态")
        self._stop_latched = True
        self._generation += 1
        self._heartbeat_enabled = False
        ticket = admission.authorize_alarm_disable(self.transport, state)
        error = None
        try:
            self.transport.hold()
        except (RuntimeError, OSError) as exc:
            # A persistent alarm prevents the generic manager from releasing
            # its latch. Only a matching driver receipt can confirm power-off.
            error = exc
        until = time.monotonic() + 0.6
        while True:
            current = self.transport.read()
            if (
                current.get("alarm_disable_id") == ticket
                and current.get("connected")
                and not current["enabled"]
                and not current.get("feedback_frozen")
                and current["feedback_age"] < 0.12
                and all(
                    current[k] == state[k] for k in ("feedback_generation", "takeover_generation")
                )
            ):
                self.transport.watchdog(False)
                if not error and not current["errors"] and not current.get("recovery_required"):
                    self.fault = ""
                    self.stop_unconfirmed = False
                self._event("已确认驱动失能，报警状态独立显示")
                return self.state()
            if time.monotonic() >= until:
                detail = str(error).split("\n", 1)[0] if error else "未收到失能反馈"
                self._event("报警失能未确认：" + detail, "error")
                raise RuntimeError("报警失能未确认：" + detail) from error
            time.sleep(0.02)

    def disable(self):
        with self._lock:
            self._require()
            if self.hardware:
                state = self.transport.read()
                if state.get("robot_mode") == 9:
                    if not state.get("connected") or not state.get("enabled"):
                        raise RuntimeError("请核对设备连接及实际使能状态")
                    return self._disable_in_alarm(state)
            if self.hardware and not self.armed and (self.fault or self.stop_unconfirmed):
                # An explicit disable after a driver fault must take the same
                # verified stop path as the Stop button. The plugin rejects
                # ordinary power commands while its fault latch is still set.
                s = self.transport.read()
                if (
                    not s.get("connected")
                    or s.get("robot_mode") not in (4, 5)
                    or s.get("drag")
                    or s.get("jog")
                    or s.get("running")
                    or s.get("paused")
                    or s.get("feedback_frozen")
                    or s.get("feedback_age", 1) >= 0.12
                ):
                    raise RuntimeError("失能前未确认设备静止，请核实现场并点击停止恢复")
                self._hold("disable after fault", recover=True)
                self.fault = ""
            elif self.active or self.jog_session or self.armed:
                self._hold("disable")
            try:
                self._power(False)
            except Exception as exc:
                self.stop_unconfirmed = True
                self.fault = "Disable unconfirmed: " + str(exc)
                self._event(self.fault, "error")
                raise
            self.armed = False
            self._stop_latched = False
            self._event("失能已确认")
            return self.state()

    def firmware_mode(self, *, action, confirmed, review):
        """Explicit recovery on the same pinned ROS transaction as other commands."""
        with self._lock:
            self._require()
            if not self.hardware or action != "clear_fault" or confirmed is not True:
                raise ValueError("请先确认现场已静止、故障原因已排除")
            epoch = admission.cancel_generation()
            s = self.state()
            if not review or s.get("fault_review") != review:
                raise ValueError("故障或设备状态已经变化，请重新核对")
            if (
                self.armed
                or self.active
                or self.jog_session
                or not s["connected"]
                or s["feedback_age"] >= 0.12
                or s.get("feedback_frozen")
                or s.get("robot_mode") not in (4, 5, 9)
                or any(s.get(k) for k in ("running", "jog", "drag", "paused"))
                or any(s["ros2_control"].get(k) for k in ("armed", "claimed", "stopping"))
            ):
                raise RuntimeError("请等待运动结束、控制器释放和新鲜静止反馈")
            if s["robot_mode"] == 9 and not any(review.get("groups") or []):
                raise RuntimeError("尚未获取有效报警码，请等待刷新")
            self._point_plans.clear()
            clear = (s, epoch) if s["robot_mode"] == 9 else None
            self._hold("清除故障", recover=True, clear=clear)
            self.fault = ""
            return self.state()

    def _hold(self, reason, *, failed=False, recover=False, clear=None):
        self.armed = False
        self._stop_latched = True
        self._generation += 1
        self.jog_session = None
        if self.hardware and self.active and not self.stopping.is_set():
            admission.cancel_pending()
        try:
            observed = self.transport.read()
            clear_id = None
            recovery_sent = False
            if clear is not None:
                clear_id = admission.authorize_clear_error(self.transport, *clear)
            elif (
                recover
                and self.hardware
                and not observed.get("ros2_control", {}).get("armed")
                and (
                    observed.get("stop_unconfirmed")
                    or observed.get("recovery_required")
                    or observed.get("errors")
                )
            ):
                admission.authorize_recovery(self.transport)
                recovery_sent = True
            started = time.monotonic()
            try:
                self.transport.hold()
            except RuntimeError:
                # Cancelling a native queue can latch the manager between the
                # published snapshot above and its stop callback. The first
                # stop still closes the hardware gate. Only fresh inactive
                # fault feedback permits the existing signed recovery step;
                # never replay a motion or treat a missing stop ACK as success.
                if not (recover and self.hardware and not recovery_sent and clear is None):
                    raise
                deadline = time.monotonic() + 0.6
                while True:
                    current = self.transport.read()
                    graph = current.get("ros2_control", {})
                    if (
                        current.get("connected")
                        and current.get("driver_monotonic", 0) > started
                        and not current.get("command_ready")
                        and not any(graph.get(k, True) for k in ("armed", "claimed", "stopping"))
                        and (
                            current.get("errors")
                            or current.get("recovery_required")
                            or current.get("stop_unconfirmed")
                        )
                    ):
                        break
                    if time.monotonic() >= deadline:
                        raise
                    time.sleep(0.01)
                admission.authorize_recovery(self.transport)
                self.transport.hold()
            self._heartbeat_enabled = False
            self.transport.watchdog(False)
            deadline = time.monotonic() + 1.2
            while True:
                s = self.transport.read()
                graph = s.get("ros2_control", {})
                if (
                    s["connected"]
                    and s.get("driver_monotonic", 0) > started
                    and not s.get("errors")
                    and not s.get("stop_unconfirmed")
                    and not s.get("recovery_required")
                    and not s["command_ready"]
                    and not graph.get("stopping")
                    and not graph.get("armed")
                    and not graph.get("claimed")
                    and (clear_id is None or s.get("cleared_alarm_id") == clear_id)
                ):
                    break
                if time.monotonic() >= deadline:
                    raise RuntimeError("Fresh unclaimed controller state not confirmed")
                time.sleep(0.01)
            self.stop_unconfirmed = False
        except Exception as exc:
            self._heartbeat_enabled = False
            self.stop_unconfirmed = True
            self.fault = f"{reason}; stop unconfirmed: {exc}"
            self._finish("aborted", self.fault)
            self._event(self.fault, "error")
            raise RuntimeError(self.fault) from exc
        self._finish("aborted" if failed else "cancelled", reason)
        self._event("已确认保持 · " + reason, "error" if failed else "info")

    def request_stop(self):
        with self._stop_signal_lock:
            if self.stopping.is_set():
                return
            self.stopping.set()
            self._heartbeat_enabled = False
            if self.hardware and self.writable:
                admission.cancel_pending()

    def stop(self):
        if not self.writable:
            raise RuntimeError("Read-only hardware: no stop sent")
        # Signal immediately, before waiting for the controller lock, but do
        # not invalidate another caller's in-flight signed recovery. The stop
        # gate stays closed until every overlapping caller has finished.
        with self._stop_signal_lock:
            self._stop_callers += 1
            self.request_stop()
        try:
            with self._lock:
                self._hold("explicit stop", recover=True)
                self.fault = ""
                return self.state()
        finally:
            with self._stop_signal_lock:
                self._stop_callers -= 1
                if not self._stop_callers:
                    self.stopping.clear()

    def _abort(self, reason, feedback=None):
        # A successful hold changes the firmware task and clears the command
        # gate. Preserve the triggering evidence separately from that result.
        sample = feedback or self.transport.read()
        fields = (
            "connected",
            "enabled",
            "command_ready",
            "feedback_age",
            "errors",
            "timestamp_ms",
            "robot_mode",
            "device_mode",
            "firmware_motion",
            "controller_alarm",
            "ros2_control",
            "positions",
            "target_positions",
            "native_target_positions",
            "feedback_generation",
            "takeover_generation",
            "physical_teach",
            "feedback_clock",
            "feedback_issue",
        )
        self.last_fault = dict(
            time=time.time(),
            reason=str(reason),
            motion_id=(self.active or {}).get("id"),
            firmware_id=self._ticket
            if self.hardware and self.active
            else (self.jog_session or {}).get("ticket"),
            frames_revision=self.model.revision,
            feedback=copy.deepcopy({k: sample[k] for k in fields if k in sample}),
        )
        self.fault = str(reason)
        try:
            self._hold(self.fault, failed=True)
        except RuntimeError:
            pass  # _hold retained the failure and closed the application gate.

    def _attach_driver_failure(self, sample):
        """A synchronous hold can hide the driver failure until after the ROS timeout."""
        fault = self.last_fault
        task = sample.get("firmware_motion") or {}
        if (
            not fault
            or not fault.get("firmware_id")
            or task.get("id") != fault["firmware_id"]
            or task.get("status") != "aborted"
        ):
            return
        # GetErrorID is asynchronous and may arrive after the stop transaction.
        # Correlate it with the original ticket and alarm episode only.
        alarm = sample.get("controller_alarm") or {}
        matched = (
            any(alarm.get("groups") or [])
            and alarm.get("feedback_generation") == task.get("alarm_generation")
            and alarm.get("since_ms", 0) <= task.get("alarm_sample_ms", -1)
        )
        if fault.get("driver_failure") and (not matched or fault.get("controller_alarm")):
            return
        evidence = copy.deepcopy(task)
        if matched:
            fault["controller_alarm"] = copy.deepcopy(alarm)
            evidence["error"] = alarm["message"]
        fault["driver_failure"] = evidence
        motion = self.history.get(fault["motion_id"])
        if motion and motion["status"] == "aborted":
            motion["firmware_status"] = "aborted"
            motion["driver_failure"] = evidence
            if matched:
                motion["controller_alarm"] = copy.deepcopy(alarm)
            cause = evidence.get("error")
            if cause and cause not in motion["error"]:
                motion["error"] = cause + "; " + motion["error"]
        self._event(evidence.get("error") or "驱动运动中止", "error")

    def _beat(self):
        while not self.closed.wait(0.08):
            if self._heartbeat_enabled and time.monotonic() < self._heartbeat_deadline:
                self.transport.heartbeat()

    def _tick(self, now, dt):
        with self._lock:
            if self.armed:
                try:
                    data = self.transport.read()
                    if (
                        not data.get("command_ready")
                        or not data.get("connected")
                        or data.get("errors")
                    ):
                        details = (
                            "; ".join(map(str, data.get("errors", [])))
                            or "hardware command gate closed"
                        )
                        self._abort(details, data)
                        return
                    if (data.get("physical_teach") or {}).get("pending"):
                        # Drop the old JTC/forward reference locally. A hardware
                        # stop would contend with the operator's hand guidance.
                        self._point_plans.clear()
                        if self.active and self._ticket is None:
                            admission.cancel_pending()
                            self._finish("cancelled", "已进入手动拖动，未下发的目标已取消")
                        if data["ros2_control"]["claimed"]:
                            self.transport.select(None)
                    else:
                        self._advance(data, now, dt)
                    self._heartbeat_deadline = time.monotonic() + 0.5
                except Exception as exc:
                    self._abort(str(exc))

    def _run(self):
        last = time.monotonic()
        publish = last
        # Match the 125 Hz manager without accumulating the time spent in
        # state publication and control work. Never replay missed ticks.
        period = 0.008
        deadline = last + period
        while not self.closed.wait(max(0.0, deadline - time.monotonic())):
            now = time.monotonic()
            try:
                self._tick(now, max(0.001, min(0.04, now - last)))
                if now >= publish:
                    with self._lock:
                        s = self.state()
                        if self.hardware and not self.armed:
                            self._attach_driver_failure(s)
                        self.calibration_session.observe(s)
                    self.transport.publish_state(s)
                    publish = now + 0.04
            except Exception as exc:
                with self._lock:
                    if self.closed.is_set():
                        return
                    if self.armed or self.active or self.jog_session:
                        self._abort(str(exc))
                    elif self.fault != str(exc):
                        self.fault = str(exc)
                        self._event(str(exc), "error")
            last = now
            deadline += period
            finished = time.monotonic()
            if deadline <= finished:
                deadline += (int((finished - deadline) / period) + 1) * period

    def start(self):
        for fn in (self._beat, self._run):
            worker = threading.Thread(target=fn, daemon=True, name="m1" + fn.__name__)
            self._threads.append(worker)
            worker.start()
        return self

    def close(self):
        self.request_stop()
        with self._lock:
            if self.closed.is_set():
                return
            self.closed.set()
            if self.writable and (self.armed or self.active or self.jog_session):
                self._hold("shutdown")
        for t in self._threads:
            t.join(timeout=2.0)
        if self._dispatch_thread:
            self._dispatch_thread.join(timeout=2.0)
