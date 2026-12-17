"""M1 Pro application lifecycle over the standard ROS 2 controllers.

The only path to actuator references is the controller_manager transport.
Simulation uses standard trajectory actions and forward commands. Firmware
receives one bounded endpoint via an authorized forward position command.
"""

from __future__ import annotations

from collections import deque
import copy
import threading
import time
import uuid

from . import admission, model as m, wide
from .configuration import Configuration
from .hardware import STEP, FREEZE_LIMIT
from .motions import Motions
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
        self.closed = threading.Event()
        self.stopping = threading.Event()
        self.armed = False
        self._stop_latched = False
        self.anchor = None
        self.fault = ""
        self.stop_unconfirmed = False
        self.last_fault = None
        self.active = None
        self.history = {}
        self.stream = None
        self._generation = 0
        self._events = deque(maxlen=50)
        self._controllers = {}
        self._heartbeat_deadline = 0.0
        self._heartbeat_enabled = False
        self._threads = []
        self._dispatch_thread = None
        sample = transport.read()
        self.workspace = wide.Workspace.parse(sample.get("workspace_spec"), host)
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
            if self.wide_allowed:
                capabilities.extend(["wide_joint", "wide_joint_speed", "adopt_verified_stop"])
            if not self.hardware:
                capabilities += [
                    "trajectory",
                    "movel",
                    "movec",
                    "servo_joints",
                    "servo_twist",
                    "servo_pose",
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
                control_rate_hz=125.0,
                feedback_timeout=0.2,
                feedback_freeze_limit=FREEZE_LIMIT if self.hardware else None,
                position_source="QActual" if self.hardware else "simulation",
                trajectory_timing="firmware" if self.hardware else "ros2_control",
                capabilities=capabilities,
                calibration_available=self.writable,
                units=dict(
                    joints=["rad", "rad", "m", "rad"],
                    position="m",
                    orientation="xyzw",
                    efforts="MActual (vendor units)" if self.hardware else "simulated",
                ),
                hardware_step_limit=self._steps() if self.hardware else None,
                vertical_stroke=self.stroke.snapshot() if self.stroke else None,
                stream_timeout=self.parameters.values.get("motion.stream_timeout", 0.2),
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
                    positions=ns + "/" + self.transport.position_controller + "/commands",
                ),
                namespace=ns,
                firmware=None,
            )

    def _workspace_limits(self, state):
        """Use the same measured position for display and enable preflight."""
        q = state["positions"]
        if not self.wide_allowed or self.armed or not q:
            return False, False
        fine = state.get("fine_anchor")
        inside = wide.inside(
            state.get("wide_anchor") or q,
            wide.held_position(q, fine),
            wide.ROUNDING,
            self.workspace,
        )
        return not inside, bool(fine and not m.near(q, fine, STEP))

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
            # In wide mode a cleared fine reference must stay retired.
            if not self.wide_allowed and not fine:
                fine = self.anchor
            outside, rearm = self._workspace_limits(s)
            limits = [
                name for name, v, (lo, hi, _) in zip(m.NAMES, q, m.BOUNDS) if not lo <= v <= hi
            ]
            graph = s.get("ros2_control", {})
            available = (
                self.writable
                and s.get("enabled")
                and not self.fault
                and not s["errors"]
                and not self.active
                and not self.stopping.is_set()
            )
            ready = bool(available and self.armed and s.get("command_ready"))
            attach = bool(
                available
                and self.hardware
                and s.get("attachable")
                and s.get("connected")
                and not self.armed
                and not self.stream
                and not self.closed.is_set()
                and not self._stop_latched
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
                and (
                    not self.workspace
                    or (not wide.setup_issue(s) and frames["tcp"]["active"] == "flange")
                )
            )
            if attach and fine is None:
                fine = list(q)
            flange = s.get("tcp_pose") if self.hardware else (m.fk(q) if q else None)
            target = s.get("native_target_positions") if self.hardware else s["target_positions"]
            target = target if s.get("connected") and target else []
            mode = s.get("device_mode", "idle" if s["enabled"] else "disabled")
            if not s["connected"]:
                mode = "offline"
            elif self.active:
                mode = "running"
            elif self.stream:
                mode = self.stream["kind"]
            elif s["errors"] or self.fault:
                mode = "fault"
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
                command_ready=ready or attach,
                attach_pending=attach,
                stop_latched=self._stop_latched,
                command_generation=self._generation,
                joint_names=list(m.NAMES),
                errors=errors,
                frames=frames,
                settings_revision=self.parameters.revision,
                hardware_anchor=fine,
                wide_joint=wide.describe(
                    s.get("wide_anchor"),
                    s,
                    self.parameters.values["motion.step_scale"],
                    s.get("fine_anchor"),
                    self.workspace,
                )
                if self.wide_allowed and q
                else None,
                hardware_step_limit=self._steps() if self.hardware else None,
                outside_workcell=outside,
                rearm_outside_anchor=rearm,
                outside_command_limits=limits,
                motion=copy.deepcopy(self.active),
                streaming=self.stream is not None,
                last_motion=copy.deepcopy(next(reversed(self.history.values()), None)),
                stop_unconfirmed=self.stop_unconfirmed or bool(s.get("stop_unconfirmed")),
                recovery_required=bool(self.fault or s.get("recovery_required")),
                controllers=self._controllers,
                events=list(self._events)[-12:],
                last_fault=copy.deepcopy(self.last_fault),
                flange_pose=flange,
                tcp_pose=self.model.tcp_pose(flange) if flange else None,
                target_positions=target,
                target_tcp_pose=self.model.fk(target) if target else None,
            )
            if s.get("stop_candidate"):
                s["stop_candidate"] = self._reviewed_stop(s)
            return s

    def _require(self):
        if not self.writable or self.closed.is_set() or self.stopping.is_set():
            raise RuntimeError("Read-only, closed or stopping controller")

    def _ready(self):
        self._require()
        s = self.state()
        if not s["command_ready"]:
            raise RuntimeError("Motion gate closed: verify feedback, stop and enable")
        return s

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
                or self.stream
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
            cancel_epoch = None
            self._require()
            if self._dispatch_thread and self._dispatch_thread.is_alive():
                raise RuntimeError("Wait for the previous controller handoff to finish")
            if self.fault or self.active or self.stream:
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
                m.checked(data["positions"])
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
                if self.workspace and self.frames()["tcp"]["active"] != "flange":
                    raise RuntimeError("现场工作区只适用于已核实的法兰配置")
            try:
                self.transport.select(None)
                self.transport.watchdog(True)
                # Enabling blocks this loop while the drive changes mode.
                # Thereafter only progress of the controller refreshes the
                # watchdog, independent of dashboards or incoming commands.
                self._heartbeat_deadline = time.monotonic() + 3.0
                self._heartbeat_enabled = True
                self._power(True, attach, cancel_epoch)
                self._require()
                data = self.transport.read()
                if not data["enabled"] or not data["command_ready"] or data["errors"]:
                    raise RuntimeError("Enable was not confirmed by the hardware")
                self.armed = True
                self._stop_latched = False
                if self.hardware and not self.wide_allowed and self.anchor is None:
                    self.anchor = list(data["positions"])
                self._generation += 1
                self._event("已接入运行中的驱动" if attach is not None else "使能已确认")
                return self.state()
            except Exception as exc:
                self._abort("Enable failed: " + str(exc))
                raise

    def disable(self):
        with self._lock:
            self._require()
            if self.active or self.stream or self.armed:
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

    def _hold(self, reason, *, failed=False, recover=False):
        self.armed = False
        self._stop_latched = True
        self._generation += 1
        self.stream = None
        if self.hardware and self.active and not self.stopping.is_set():
            admission.cancel_pending()
        try:
            observed = self.transport.read()
            if (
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
            started = time.monotonic()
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
        self.stopping.set()
        self._heartbeat_enabled = False
        if self.hardware and self.writable:
            admission.cancel_pending()

    def stop(self):
        if not self.writable:
            raise RuntimeError("Read-only hardware: no stop sent")
        self.request_stop()
        try:
            with self._lock:
                self._hold("explicit stop", recover=True)
                self.fault = ""
                return self.state()
        finally:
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
            "ros2_control",
            "positions",
            "target_positions",
            "native_target_positions",
            "feedback_generation",
            "feedback_clock",
            "feedback_issue",
        )
        self.last_fault = dict(
            time=time.time(),
            reason=str(reason),
            motion_id=(self.active or {}).get("id"),
            firmware_id=self._ticket if self.hardware and self.active else None,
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
            or fault.get("driver_failure")
            or task.get("id") != fault["firmware_id"]
            or task.get("status") != "aborted"
        ):
            return
        evidence = copy.deepcopy(task)
        fault["driver_failure"] = evidence
        motion = self.history.get(fault["motion_id"])
        if motion and motion["status"] == "aborted":
            motion["firmware_status"] = "aborted"
            motion["driver_failure"] = evidence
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
                    self._advance(data, now, dt)
                    self._heartbeat_deadline = time.monotonic() + 0.5
                except Exception as exc:
                    self._abort(str(exc))

    def _run(self):
        last = time.monotonic()
        publish = last
        while not self.closed.wait(0.008):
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
                    if self.armed or self.active or self.stream:
                        self._abort(str(exc))
                    elif self.fault != str(exc):
                        self.fault = str(exc)
                        self._event(str(exc), "error")
            last = now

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
            if self.writable and (self.armed or self.active or self.stream):
                self._hold("shutdown")
        for t in self._threads:
            t.join(timeout=2.0)
        if self._dispatch_thread:
            self._dispatch_thread.join(timeout=2.0)
