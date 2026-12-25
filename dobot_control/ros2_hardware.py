"""M1 Pro adapter for the toolkit robot_python_hardware/System plugin.

Only controller_manager's write callback submits firmware moves. A one-shot,
authenticated target must agree exactly with a claimed position interface.
Periodic writes and raw trajectories cannot become a backlog of JointMovJ calls.
"""

from __future__ import annotations

import secrets
import threading
import time

from . import admission, curve_admission, curved, model as m, protocol, wide, point
from .curve_backend import NativeCurveBackend

# Retain the original import path for existing ROS integrations.
from .admission import (
    CANCEL_ENV,
    KEY_ENV,
    adopt_stop,
    authorize_attach,
    authorize_enable,
    authorize_recovery,
    authorize_target,
    cancel_generation as _generation,
    cancel_pending,
)
from .jog import NativeJog
from .line_path import PreparedLine, leg
from .hardware import Hardware, MotionSpeeds, STEP, STEP_OBSERVATION, WIDE_FREEZE, compatible, idle
from .vertical import VerticalStroke

__all__ = [
    "Backend",
    "CANCEL_ENV",
    "KEY_ENV",
    "adopt_stop",
    "authorize_attach",
    "authorize_enable",
    "authorize_recovery",
    "authorize_target",
    "cancel_pending",
]

_PENDING = ("prepared", "preflight", "running", "tracking")
_REST_RANGE = m.REST_RANGE
_SETTLE_MS = 120
# A verified idle, acknowledged but unstarted endpoint can be stopped via
# the normal application stop path. Bound the handoff even if the app dies.
_IDLE_STOP_GRACE = 0.3


class _AwaitMeasurement(RuntimeError):
    """No bytes were sent; recheck the pending endpoint on the next write tick."""


class Backend(NativeCurveBackend):
    """Position SystemInterface binding. All distances, including joint3, use SI."""

    def __init__(self, config):
        if (
            not isinstance(config, dict)
            or set(config)
            - {
                "backend",
                "allow_motion",
                "host",
                "vertical",
                "wide_motion",
                "workspace",
                "point_motion",
                "native_jog",
            }
            or config.get("backend") not in ("sim", "hardware")
            or type(config.get("allow_motion", False)) is not bool
        ):
            raise ValueError("invalid M1 Pro backend configuration")
        self.sim = config["backend"] == "sim"
        self.writable = self.sim or config.get("allow_motion", False)
        self.passive_observer = not self.writable
        self.stop_recovery_supported = not self.sim and self.writable
        self.stroke = VerticalStroke.parse(config.get("vertical"))
        self.wide_allowed = config.get("wide_motion", False)
        if type(self.wide_allowed) is not bool or (
            self.wide_allowed and (not self.stop_recovery_supported or self.stroke is not None)
        ):
            raise ValueError("Invalid large-motion permission")
        self.wide_anchor = None
        self.last_disable = None
        self._released = False
        self._attach_rest = None
        self._manual = False
        self._observed_release = None
        self._reset_drag_source = None
        self.workspace_spec = config.get("workspace")
        self.point_allowed = config.get("point_motion", False)
        self.jog_allowed = config.get("native_jog", False)
        if type(self.jog_allowed) is not bool or (self.jog_allowed and not self.point_allowed):
            raise ValueError("Native jog requires explicit point motion")
        if type(self.point_allowed) is not bool or (self.point_allowed and not self.wide_allowed):
            raise ValueError("Invalid point motion configuration")
        self.workspace = point.workspace_for(
            self.workspace_spec, config.get("host"), self.point_allowed
        )
        if self.workspace and not self.wide_allowed:
            raise ValueError("A workspace requires explicit wide motion")
        if self.stroke and not self.stop_recovery_supported:
            raise ValueError("A vertical stroke requires a paired writable manager")
        self.stroke_index = 0
        self._stop_proof = None
        self._alarm_disable_id = None
        self._cleared_alarm_id = None
        self._alarm_review = None
        self._interrupted_move = None
        self._verified_hold = None
        self._stop_candidate = None
        self.last_adoption = None
        self.key = None if self.sim or not self.writable else admission.load_key()
        self._cancel_epoch = _generation() if self.key is not None else None
        self._source = None
        self._armed_freeze_faults = 0
        self.closed = False
        self.armed = self.enabled = False
        self.data = None
        self.fault = ""
        self.unconfirmed = False
        self.q = [0.0, 0.8, 0.12, 0.0]
        self.dq = [0.0] * 4
        self.reference = self.q.copy()
        # Simulation plant limits reflect the declared model; the planner
        # retains its independent, conservative default velocity profile.
        self.rate_limits = [v for _, _, v in m.BOUNDS]
        self.last = time.monotonic()
        self.anchor = None
        self._epoch = secrets.randbits(48) + 1
        self._permit = None
        self._prepared = None
        self._next_line = None
        self._curve = self._curve_queue = None
        self._exchange = None
        self._input = "waiting"
        self._activation_hold = None
        self._worker = None
        self.native_jog = None
        self._mutex = threading.Lock()
        self._task = dict(id=0, status="idle", positions=[], error="")
        self.device = None
        if not self.sim:
            self.device = Hardware(
                config.get("host", "192.168.1.6"), write=self.writable, stroke=self.stroke
            )
            # The plugin requires a complete initial snapshot. Never seed it
            # with simulator values or zeros when no device replied.
            try:
                deadline = time.monotonic() + 1.5
                while True:
                    try:
                        self.data = self.device.read()
                        break
                    except RuntimeError:
                        if time.monotonic() >= deadline:
                            raise
                        time.sleep(0.01)
                self.q = m.vector(self.data["positions"])
                self.reference = self.q.copy()
                if self.device.interrupted:
                    self.fault = "previous session interrupted; explicit stop required"
                    self.unconfirmed = True
            except BaseException:
                self.device.close()
                raise

    def parameter_schema(self):
        if self.sim:
            return {
                "simulation.velocity_limits": dict(
                    value=self.rate_limits.copy(),
                    unit="rad/s, rad/s, m/s, rad/s",
                    minimum=1.0e-6,
                    maximum=18.0,
                )
            }
        if not self.writable:
            return {}
        schema = admission.parameter_schema()
        if self.point_allowed:
            schema.update(curve_admission.parameter_schema())
        return schema

    def configure_stop_recovery(self, changes):
        """The manager may only stage a signed stop if its generic fault latch is set."""
        self._stop_proof = None
        if (
            not self.stop_recovery_supported
            or self.armed
            or not changes.get(admission.TICKET)
            or changes[admission.TICKET][0] not in admission.RECOVERY_OPS
        ):
            raise RuntimeError("Only explicit M1 Pro stop recovery is available")
        self.configure_parameters(changes)

    def consume_stop_recovery(self):
        proof, self._stop_proof = self._stop_proof, None
        if (
            proof is None
            or self.armed
            or self.unconfirmed
            or self.fault
            or self._task["status"] in _PENDING
            or self.closed
        ):
            return False
        generation, stamp, positions = proof
        s = self.device.stop_evidence(generation)
        valid = bool(
            s["timestamp_ms"] >= stamp
            and idle(s)
            and compatible(s)
            and m.near(s["positions"], positions)
            and self._cancel_epoch == _generation()
        )
        # Only the plugin's explicit, signed stop recovery reaches this point.
        # A watchdog stop, shutdown or failed stop cannot establish a reference.
        interrupted, self._interrupted_move = self._interrupted_move, None
        if (
            valid
            and self.wide_allowed
            and self.anchor is not None
            and self._task["status"] in ("idle", "succeeded")
            and self._source is not None
            and generation[0] == self._source[0]
            and generation[1] > self._source[1]
        ):
            # A fault can interrupt hand guidance before release is observed.
            # Retire only the old fine-step origin. Explicit enable verifies
            # the current pose and captures a new one; aborted moves stay fenced.
            self.anchor = None
        if (
            valid
            and interrupted
            and generation == self._source
            and self._task["status"] == "aborted"
            and self._task.get("error") == WIDE_FREEZE
            and self._task.get("acknowledged") is True
        ):
            move, ticket = interrupted
            if ticket == self._task["id"] and s["enabled"] and not wide.setup_issue(s):
                try:
                    move.check(s)
                except (ValueError, RuntimeError):
                    pass  # Confirm the stop, but do not offer an out-of-corridor pose.
                else:
                    self._verified_hold = (
                        move,
                        ticket,
                        tuple(positions),
                        stamp,
                        s["feedback_clock"]["duplicates"],
                    )
        return valid

    def _record_disabled_stop(self, before, after):
        hold, self._verified_hold = self._verified_hold, None
        if not hold:
            return
        move, ticket, positions, stamp, duplicates = hold
        q = after["positions"]
        if (
            ticket != self._task["id"]
            or self._source != self._admission_source
            or not stamp <= before["timestamp_ms"] < after["timestamp_ms"]
            or wide.setup_issue(before)
            or not m.near(positions, before["positions"])
            or not m.near(positions, q, wide.CORRIDOR)
            or not m.near(q, after["target_positions"])
            or not compatible(after)
            or after["feedback_clock"]["duplicates"] != duplicates
            or wide.setup_issue(after)
            or not wide.path_allowed(move.origin, move.start, q, self.anchor, move.workspace)
            or not all(
                min(a, b) - pad <= v <= max(a, b) + pad
                for a, b, v, pad in zip(move.start, move.target, q, wide.CORRIDOR, strict=True)
            )
        ):
            return
        self._stop_candidate = dict(
            firmware_id=ticket,
            stop_ms=stamp,
            disabled_ms=after["timestamp_ms"],
            positions=list(q),
            held_positions=list(positions),
            previous_anchor=list(self.anchor),
            feedback_generation=self._source[0],
            takeover_generation=self._source[1],
            duplicates=duplicates,
        )

    def _candidate_valid(self, s):
        c = self._stop_candidate
        return bool(
            c
            and not self.armed
            and not self.fault
            and not self.unconfirmed
            and not self.device.interrupted
            and not self._permit
            and self._task["status"] == "aborted"
            and self._task["id"] == c["firmware_id"]
            and self._cancel_epoch == _generation()
            and not s["enabled"]
            and s["robot_mode"] == 4
            and idle(s)
            and compatible(s)
            and not wide.setup_issue(s)
            and s["feedback_age"] < 0.04
            and s["feedback_clock"]["device_delta_ms"] > 0
            and s["feedback_clock"]["duplicates"] == c["duplicates"]
            and (s["feedback_generation"], s["takeover_generation"]) == self._source
            and s["timestamp_ms"] >= c["disabled_ms"]
            and m.near(s["positions"], c["positions"])
            and m.near(s["target_positions"], c["positions"])
            and self.anchor == c["previous_anchor"]
        )

    def _recovery_guard(self):
        if self._cancel_epoch != _generation():
            raise RuntimeError("Stop recovery authorization superseded")
        s = self.device.stop_evidence(self._admission_source)
        # Retrying an explicitly requested *stop* must be possible while the
        # original authorized arm is still decelerating. On a new connection
        # only independently checked idle feedback can authorize recovery.
        ongoing = (
            s["robot_mode"] == 7
            and self.unconfirmed
            and self._task["id"]
            and self._source == self._admission_source
        )
        # Mode 9 overrides normal idle/running flags. A signed stop can
        # still attempt ResetRobot; only subsequent *idle* feedback proves it.
        if not (idle(s) or ongoing or s["robot_mode"] == 9) or not compatible(s):
            raise RuntimeError("Verify motion ownership and stable M1 Pro feedback")
        return s

    def configure_parameters(self, changes):
        if self.closed or not self.writable:
            raise RuntimeError("read-only or closed")
        if self.sim:
            if set(changes) != {"simulation.velocity_limits"}:
                raise ValueError("unsupported simulator parameter")
            limits = m.vector(changes["simulation.velocity_limits"])
            if any(not 1.0e-6 <= v <= bound[2] for v, bound in zip(limits, m.BOUNDS)):
                raise ValueError("simulation speed exceeds model limits")
            if not m.near(self.q, self.reference) or any(abs(v) > 1.0e-6 for v in self.dq):
                raise RuntimeError("wait for simulated joints to settle")
            self.rate_limits = limits
            return
        if curve_admission.PAYLOAD in changes:
            self._configure_curve(changes)
            return
        key = self.key
        alarm_state = None
        if changes.get(admission.TICKET) and changes[admission.TICKET][0] == admission.CLEAR_ERROR:
            alarm_state = self.device.read()
            key = admission.alarm_key(key, admission.fault_context(alarm_state))
        op, identifier, expires, target, generation, acc_j, acc_l = admission.verify(
            changes, key, self._epoch
        )
        if op in admission.PATH_NEXT:
            self._stage_next_line(op, target, expires, generation, acc_l=acc_l)
            return
        if op in (admission.UPDATE, admission.RELEASE):
            if (
                self.native_jog is None
                or not self.armed
                or self.fault
                or generation != self._cancel_epoch
            ):
                raise RuntimeError("没有活动的点动")
            self.native_jog.update(op, target, expires)
            return
        if self._task["status"] in _PENDING:
            raise RuntimeError("single-flight hardware already busy")
        s = alarm_state if alarm_state is not None else self.device.read()
        if self._manual and op not in admission.RECOVERY_OPS:
            raise RuntimeError("手动拖动中，请松开并等待停稳")
        if (
            (op in admission.MOVES or op in admission.JOG)
            and self.armed
            and self._source != (s["feedback_generation"], s["takeover_generation"])
        ):
            raise RuntimeError("设备连接或手动操作状态已变化，请重新核对起点")
        if op in admission.RECOVERY_OPS and self.armed:
            raise RuntimeError("Use normal stop while armed")
        if op == admission.ALARM_DISABLE and (s["robot_mode"] != 9 or not s["enabled"]):
            raise RuntimeError("报警状态已变化，请核对使能状态")
        if op == admission.CLEAR_ERROR:
            context = admission.fault_context(s)
            if s["robot_mode"] != 9 or not any(context["groups"] or []):
                raise RuntimeError("未检测到可核对的控制器报警")
            self._alarm_review = context
        if op == admission.ADOPT_STOP:
            if (
                not self._candidate_valid(s)
                or target != self._stop_candidate["positions"]
                or self._cancel_epoch != _generation()
                or time.monotonic() >= expires
            ):
                raise RuntimeError("Confirmed disabled stop no longer matches")
            self.last_adoption = dict(self._stop_candidate, adopted_ms=s["timestamp_ms"])
            self.anchor = target.copy()
            self._stop_candidate = None
            self._epoch = secrets.randbits(48) + 1
            return
        if op in admission.JOG:
            if (
                not self.point_allowed
                or not self.jog_allowed
                or self._input != "idle"
                or not self.armed
                or self.fault
                or not s["enabled"]
                or not idle(s)
                or not compatible(s)
                or wide.setup_issue(s)
                or self.anchor is None
                or not m.near(target, self.anchor, wide.CORRIDOR)
                or not m.near(target, s["positions"])
                or not self.workspace.containing(target)
            ):
                raise RuntimeError("请先核实点动起点")
            self.native_jog = NativeJog(
                admission.JOG[op], target, self.device, self.workspace, generation, identifier
            )
            self._task = self.native_jog.task
            self.device.wide_fault = None
            self._input = "jogging"
            self._start_q = target.copy()
            self._permit = None
            self._interrupted_move = self._verified_hold = self._stop_candidate = None
        elif op in admission.MOVES:
            q = m.checked(target)
            move = None
            if op in admission.WIDE:
                if not self.wide_allowed:
                    raise RuntimeError("Single-axis travel was not enabled on the manager")
                axis, speed_j = admission.WIDE[op]
                if axis == 0:
                    if not self.point_allowed:
                        raise RuntimeError("Point motion is disabled")
                    move = point.validate_move(
                        q,
                        self.wide_anchor,
                        s,
                        self.anchor,
                        self.workspace,
                        speed_j,
                        straight=op in admission.LINEAR,
                        acc_j=acc_j,
                        acc_l=acc_l,
                    )
                else:
                    move = wide.WideMove.validate(
                        axis,
                        q,
                        self.wide_anchor,
                        s,
                        hold=self.anchor,
                        workspace=self.workspace,
                        speed_j=speed_j,
                        acc_j=acc_j,
                    )
            if self._input != "idle":
                raise RuntimeError("select a fresh position controller with a measured hold first")
            if m.near(q, s["positions"]) or m.near(q, self.reference):
                raise ValueError(
                    "endpoint must differ from the held position by more than settling tolerance"
                )
            if self.stroke:
                if acc_j is not None:
                    raise ValueError("Performance stroke uses its own acceleration")
                self.stroke.check(s)
                self.stroke.endpoint(s["positions"], q, self.stroke_index)
            if (
                not self.armed
                or self.fault
                or not s["enabled"]
                or not idle(s)
                or not compatible(s)
                or (
                    not move
                    and not self.stroke
                    and not wide.fine_step_allowed(s["positions"], self.anchor, q, STEP)
                )
                or (
                    self.wide_allowed
                    and not wide.path_allowed(
                        self.wide_anchor,
                        s["positions"],
                        q,
                        self.anchor,
                        self.workspace,
                    )
                )
                or (self.workspace and wide.setup_issue(s))
            ):
                raise RuntimeError("endpoint outside current M1 Pro commissioning envelope")
            start = m.measured(s["positions"])
            if op in admission.PATH_START and abs(move.line.end[3] - move.line.start[3]) > sum(
                m.HOLD_NOISE
            ):
                raise ValueError("Linear path must preserve yaw")
            self._input = "consumed"
            self._interrupted_move = self._verified_hold = self._stop_candidate = None
            self._task = dict(id=identifier, status="prepared", error="", positions=q)
            if op in admission.PATH_START:
                self._task.update(leg=0, more=True)
            if move:
                self._task.update(axis=move.axis, speed_j=move.speed, acc_j=move.acceleration)
                self.device.wide_fault = None
                self.device.wide_move = move
            elif acc_j is not None:
                self._task["acc_j"] = acc_j
            self._expires = expires
            self._start_q = start
            self._permit = None
        elif op == admission.ATTACH:
            if not self._attachable(s) or not m.near(
                m.feedback_reference(s["positions"], margin=m.POWER_SHIFT), m.checked(target)
            ):
                raise RuntimeError("Powered drive is no longer idle at the reviewed position")
            self._permit = (op, expires)
        else:
            if target != [0.0] * 4 or (op == admission.ENABLE and self.fault):
                raise RuntimeError("enable blocked; verify stop and recovery")
            self._permit = (op, expires)
        self._cancel_epoch = generation
        self._admission_op = op
        self._admission_id = identifier
        self._stop_proof = None
        self._admission_source = (s["feedback_generation"], s["takeover_generation"])
        self._admission_position = list(s["positions"])
        self._admission_enabled = s["enabled"]
        self._epoch = identifier if self.native_jog else secrets.randbits(48) + 1

    def _before_send(self):
        if self._cancel_epoch != _generation():
            raise RuntimeError("hardware admission cancelled before send")
        s = self.device.read()
        if (
            self._admission_source != (self.device.generation, self.device.takeovers)
            or s["enabled"] != self._admission_enabled
            or not m.near(s["positions"], self._admission_position)
            or self._foreign(s)
            or not idle(s)
            or not compatible(s)
        ):
            raise RuntimeError("device or physical authority changed before sending")
        if self.stroke and self._admission_op in (admission.MOVE, admission.ENABLE):
            self._stroke_guard(s)
            if self._admission_op == admission.MOVE:
                self.stroke.endpoint(s["positions"], self._task["positions"], self.stroke_index)
            elif not m.near(s["positions"], self.stroke.origin):
                raise RuntimeError("Vertical start changed before enable")
        if self._admission_op in admission.WIDE:
            self._check_wide(s)
            if not m.near(self.device.wide_move.start, s["positions"]):
                raise RuntimeError("Reviewed start changed")
        if self._admission_op in admission.MOVES:
            m.measured(s["positions"])
        if self.wide_allowed and self._admission_op in admission.MOVES:
            if self.workspace and wide.setup_issue(s):
                raise RuntimeError(wide.setup_issue(s))
            if not wide.path_allowed(
                self.wide_anchor,
                s["positions"],
                self._task["positions"],
                self.anchor,
                self.workspace,
            ):
                raise RuntimeError("Start changed outside the permitted travel path")
        if self._admission_op in admission.MOVES and s["feedback_frozen"]:
            raise _AwaitMeasurement()
        if (
            self._admission_op in admission.MOVES
            or self._admission_op in (admission.ENABLE, admission.ATTACH)
        ) and (
            s["feedback_age"] > 0.04
            or (s["feedback_clock"]["duplicates"] and s["feedback_clock"]["device_delta_ms"] <= 0)
        ):
            raise RuntimeError("No advancing source measurement at dispatch")
        return s

    def _stage_next_line(self, op, target, expires, generation, *, acc_l=None):
        task = self._task
        if (
            not self.point_allowed
            or not self.armed
            or self._manual
            or self.fault
            or self.unconfirmed
            or self._next_line is not None
            or task["status"] != "running"
            or not task.get("more")
            or not task.get("acknowledged")
            or not task.get("start_observed")
            or task["leg"] >= 511
            or generation != self._cancel_epoch
        ):
            raise RuntimeError("No active line accepts a continuation")
        s = self.device.read()
        self._check_wide(s, running=True)
        if (
            self._source != (s["feedback_generation"], s["takeover_generation"])
            or s["feedback_frozen"]
            or s["feedback_age"] >= 0.12
        ):
            raise RuntimeError("Stale or changed line source")
        speed, last = admission.PATH_NEXT[op]
        move = leg(task["positions"], target, speed, self.workspace, acc_l=acc_l)
        self._epoch = secrets.randbits(48) + 1
        self._next_line = PreparedLine(self.device.host, move, expires, last)

    def _write_continuation(self, staged):
        if staged.error or time.monotonic() >= staged.expires:
            raise RuntimeError(staged.error or "Next line expired")
        if staged.exchange is None or not staged.claimed:
            return
        task = self._task

        def guard():
            s = self.device.read()
            if (
                self._next_line is not staged
                or self.closed
                or not self.armed
                or self.fault
                or self._manual
                or self.unconfirmed
                or self._cancel_epoch != _generation()
                or self._source != (self.device.generation, self.device.takeovers)
                or self._source != (s["feedback_generation"], s["takeover_generation"])
                or s["feedback_clock"]["freeze_faults"] != self._armed_freeze_faults
                or task["status"] != "running"
                or not task.get("more")
                or not task.get("acknowledged")
            ):
                raise RuntimeError("Line continuation withdrawn")
            self._check_wide(s, running=True)
            # Exact stop at a reversal, not a timed dwell. Do not queue
            # horizontal movement while Z is still below its travel height.
            if (
                s["feedback_frozen"]
                or s["feedback_age"] >= 0.04
                or s["timestamp_ms"] <= self._after
                or not idle(s)
                or not m.near(s["positions"], task["positions"])
                or not m.near(s["target_positions"], task["positions"])
                or not m.near(s["velocities"], [0.0] * 4, m.REST_SPEED)
            ):
                raise _AwaitMeasurement()
            if not compatible(s) or wide.setup_issue(s):
                raise RuntimeError("Line handoff feedback incompatible")
            staged.move.check(s)
            return s

        try:
            s = guard()
            if not hasattr(staged, "measured_previous"):
                self._finish_meter()
                staged.measured_previous = task.get("measured_speeds")
            capture = MotionSpeeds(task["id"], s, (staged.move.speed, staged.move.acceleration))
            capture.window.linear = True
            self.device.motion_speeds = capture
            staged.exchange.send_once(send_before=staged.expires, guard=guard)
        except _AwaitMeasurement:
            if hasattr(staged, "measured_previous"):
                self.device.motion_speeds = None
            return
        except Exception:
            if hasattr(staged, "measured_previous"):
                self.device.motion_speeds = None
            raise
        previous = dict(
            positions=s["positions"],
            timestamp_ms=s["timestamp_ms"],
            measured_speeds=staged.measured_previous,
        )
        move = staged.move
        self._exchange = staged.exchange
        self._next_line = None
        self.device.wide_move = move
        self._start_q = s["positions"].copy()
        self.reference = list(move.target)
        self.anchor = task["positions"].copy()
        self._deadline = time.monotonic() + point.timeout(move.start, move.target, move.speed, True)
        self._settled = None
        task.update(
            leg=task["leg"] + 1,
            previous=previous,
            positions=self.reference.copy(),
            speed_j=move.speed,
            acc_j=move.acceleration,
            acknowledged=False,
            start_observed=False,
            more=not staged.last,
        )

    def _stroke_guard(self, s):
        self.stroke.check(s, self.device.stroke_leg)
        if self.device.stroke_fault:
            raise RuntimeError(self.device.stroke_fault)
        if s["feedback_clock"]["freeze_faults"] or s["feedback_generation"] != 1:
            raise RuntimeError("Benchmark interrupted by long freeze or reconnected feedback")

    def _check_wide(self, s, *, running=False):
        if self.device.wide_move is None or self.device.wide_fault:
            raise RuntimeError(self.device.wide_fault or "Single-axis permission withdrawn")
        self.device.wide_move.check(s, running=running)

    def _sample_sim(self):
        now = time.monotonic()
        dt = max(1e-6, min(0.04, now - self.last))
        self.last = now
        old = self.q
        self.q = [
            a + max(-rate * dt, min(rate * dt, b - a))
            for a, b, rate in zip(old, self.reference, self.rate_limits)
        ]
        self.dq = [(b - a) / dt for a, b in zip(old, self.q)]
        return dict(
            positions=self.q.copy(),
            velocities=self.dq.copy(),
            efforts=[0.0] * 4,
            enabled=self.enabled,
            command_ready=self.armed,
            connected=True,
            target_positions=self.reference.copy(),
            tcp_pose=m.fk(self.q),
            feedback_age=0.0,
            mode="idle" if self.enabled else "disabled",
            errors=[],
            simulation_velocity_limits=self.rate_limits.copy(),
        )

    @staticmethod
    def _foreign(s):
        return s["drag"] or s["jog"] or s["robot_mode"] in (6, 8, 11)

    def _finish_meter(self):
        capture = self.device.motion_speeds
        self.device.motion_speeds = None
        if capture is not None and capture.ticket == self._task["id"]:
            self._task["measured_speeds"] = capture.snapshot

    def _manual_drag(self, s):
        """Yield an idle powered session to hand guidance. Never send a hold pose."""
        if (
            self.stroke
            or self.native_jog
            or self._task["status"] in _PENDING
            or self.device.last_non_drag > self._source[1]
            or not s["enabled"]
            or s["errors"]
            or s["paused"]
            or s["jog"]
            or s["robot_mode"] not in (5, 6)
            or self.fault
            or self.unconfirmed
        ):
            raise RuntimeError("hardware connection or physical authority changed")
        if not self._manual:
            self._manual = True
            self._epoch = secrets.randbits(48) + 1
            self._permit = self._stop_candidate = self._verified_hold = None
            self._attach_rest = None
            if self._input != "waiting":
                self._input = "teaching"
        # The application releases a previously selected controller. Do not
        # accept its stale setpoint or issue a firmware command during handover.
        if self._input == "teaching" or not self._stationary_samples(s):
            return
        reference = m.measured(s["positions"])
        if self.workspace and not self.workspace.containing(reference):
            return
        self._source = (s["feedback_generation"], s["takeover_generation"])
        self.reference = reference
        self.anchor = reference.copy()
        self._manual = False
        self._attach_rest = None

    def _monitor(self, s):
        if self._source[0] != s["feedback_generation"]:
            raise RuntimeError("hardware connection changed")
        if s["feedback_clock"]["freeze_faults"] != self._armed_freeze_faults:
            # Catch a threshold crossing between two manager reads, even when
            # the first advancing frame has already arrived.
            if self.device.wide_move is not None:
                self.device.wide_fault = WIDE_FREEZE
                raise RuntimeError(WIDE_FREEZE)
            raise RuntimeError("source_timestamp_frozen over 500 ms")
        if self._manual or self._source[1] != s["takeover_generation"]:
            self._manual_drag(s)
            return
        if self.native_jog is not None:
            if self.native_jog.monitor(s):
                self.anchor = m.measured(self.native_jog.sent)
                self.native_jog = None
                self._epoch = secrets.randbits(48) + 1
                self._input = "consumed"
            return
        if self._foreign(s) or s["paused"] or s["errors"] or not compatible(s) or not s["enabled"]:
            raise RuntimeError("M1 Pro feedback or mode interlock changed")
        status = self._task["status"]
        if self.stroke:
            self._stroke_guard(s)
        elif self.device.wide_move is not None:
            self._check_wide(s, running=status == "running")
        else:
            reference = (
                m.feedback_reference(s["positions"])
                if status == "running"
                else m.measured(s["positions"])
            )
            if not m.near(reference, self.anchor, STEP_OBSERVATION if self.wide_allowed else STEP):
                raise RuntimeError("measured positions outside commissioning envelope")
            if self.wide_allowed and not all(
                wide.inside(self.wide_anchor, s[k], workspace=self.workspace)
                for k in ("positions", "target_positions")
            ):
                raise RuntimeError("Fine motion left the permitted travel envelope")
        if self.workspace and status in _PENDING:
            if (
                s.get("robot_type") != 4
                or s.get("payload_kg") != 0
                or any(s["payload_center_mm"])
                or s["speed_scaling"] != 100
            ):
                raise RuntimeError("Workspace binding changed during motion")
        now = time.monotonic()
        if status != "running":
            if not idle(s):
                raise RuntimeError("unowned firmware motion")
            if status in ("prepared", "preflight") and now >= self._expires:
                raise RuntimeError("single-use endpoint expired")
            return
        if s["robot_mode"] not in (5, 7):
            raise RuntimeError(f"运动期间控制器模式改变：RobotMode={s['robot_mode']}")
        if self._task.get("curve"):
            self._monitor_curve(s)
            return
        task = self._task
        if not task["start_observed"] and (
            s["robot_mode"] == 7
            or s["running"]
            or not m.near(s["positions"], self._start_q)
            or not m.near(s["target_positions"], self._start_q)
        ):
            task["start_observed"] = True
        if now >= self._deadline:
            if (
                task["acknowledged"]
                and not self.stroke
                and not task["start_observed"]
                and idle(s)
                and not s["feedback_frozen"]
                and s["feedback_age"] < 0.12
            ):
                task.update(no_start=True, error="固件已应答，但未观察到起动，目标未到达")
                if now < self._deadline + _IDLE_STOP_GRACE:
                    return
                raise RuntimeError(task["error"])
            raise RuntimeError(f"运动到位超时：RobotMode={s['robot_mode']}，未确认停稳")
        if not self._task["acknowledged"]:
            reply = self._exchange.reply
            if reply is None:
                if now >= self._exchange.deadline:
                    raise TimeoutError("firmware acknowledgement timed out; result unknown")
                return
            if isinstance(reply, Exception):
                raise RuntimeError(f"firmware acknowledgement failed: {reply}") from reply
            # Require distinct, stable, post-ACK feedback even if the firmware
            # reached the endpoint before sending its command acknowledgement.
            self._task["acknowledged"] = True
            self._after = s["timestamp_ms"]
        if s["feedback_frozen"]:
            self._settled = None
            return
        if task.get("more"):
            return
        target = self._task["positions"]
        if (
            s["timestamp_ms"] > self._after
            and idle(s)
            and m.near(s["positions"], target)
            and m.near(s["target_positions"], target)
            and m.near(s["velocities"], [0.0] * 4, m.REST_SPEED)
        ):
            if (
                self._settled is None
                or not m.near(s["positions"], self._settled[1], _REST_RANGE)
                or self._settled[2] != s["feedback_clock"]["duplicates"]
            ):
                self._settled = (
                    s["timestamp_ms"],
                    s["positions"],
                    s["feedback_clock"]["duplicates"],
                )
            if s["timestamp_ms"] - self._settled[0] >= _SETTLE_MS:
                self._finish_meter()
                self._task["status"] = "succeeded"
                if self.wide_allowed:
                    self.anchor = list(target)
                    self.device.wide_move = None
                if self.stroke:
                    self.stroke_index += 1
                    self.device.stroke_leg = None
        else:
            self._settled = None

    def _failure(self, reason):
        if self._curve_queue is not None:
            self._curve_queue.cancel()
        if self.native_jog is not None:
            self.native_jog.release()
            if self.native_jog.started is not None and not self._task["stop_confirmed"]:
                self.unconfirmed = True
        self.fault = str(reason)
        if self._task["status"] in _PENDING:
            if self.data.get("robot_mode") == 9:
                self._task["alarm_sample_ms"] = self.data["timestamp_ms"]
                self._task["alarm_generation"] = self.data["feedback_generation"]
            capture = self.device.motion_speeds if self.device else None
            if (
                capture
                and capture.ticket == self._task["id"]
                and capture.first_repeat
                and (self.fault == WIDE_FREEZE or "source_timestamp_frozen" in self.fault)
            ):
                self._task["first_repeat"] = capture.first_repeat
                if (
                    self.native_jog is None
                    and self.device.wide_move
                    and self.device.wide_move.axis != 0
                    and self._task.get("acknowledged")
                    and self.fault == WIDE_FREEZE
                    and self.device.wide_fault == WIDE_FREEZE
                    and capture.first_repeat["robot_mode"] == 7
                ):
                    self._interrupted_move = (self.device.wide_move, capture.ticket)
            self._task.update(status="aborted", error=self.fault)
            if capture and capture.ticket == self._task["id"]:
                self._finish_meter()

    def _external_power(self, s):
        """An enabled device is not necessarily an enabled ROS controller."""
        return bool(
            not self.sim
            and s.get("enabled")
            and not self.armed
            and (
                self._released
                or self._source != (s.get("feedback_generation"), s.get("takeover_generation"))
            )
        )

    def _attachable(self, s):
        # No side effects on reads. A connection alone must never arm the
        # manager, start a watchdog or mark a hardware session in progress.
        eligible = bool(
            self.writable
            and not self.sim
            and not self.stroke
            # A powered drive can be released by any client, including this
            # controller's verified stop. Attachment does not power it on.
            and s.get("enabled")
            and not self.armed
            and not self.fault
            and not self.unconfirmed
            and not self.device.interrupted
            and self._task["status"] not in _PENDING
        )
        if not eligible:
            if not self._manual:
                self._attach_rest = None
            return False
        return self._stationary_samples(s)

    def _stationary_samples(self, s):
        eligible = (
            s["enabled"]
            and s.get("connected", True)
            and s["feedback_age"] < 0.12
            and (s["feedback_clock"].get("device_delta_ms") or 0) > 0
            and idle(s)
            and compatible(s)
            and not s["user"]
            and not s["tool"]
        )
        if not eligible:
            self._attach_rest = None
            return False
        # Stationary encoders occasionally report one noisy velocity sample.
        # Require actual position stability over distinct device frames, not
        # a single low-speed sample or the passage of host wall time.
        source = (
            s["feedback_generation"],
            s["takeover_generation"],
            s["feedback_clock"]["duplicates"],
        )
        rest = self._attach_rest
        if rest is None or source != rest[0] or not m.near(s["positions"], rest[2], _REST_RANGE):
            self._attach_rest = (source, s["timestamp_ms"], s["positions"].copy())
            return False
        return s["timestamp_ms"] - rest[1] >= _SETTLE_MS

    def _observe_released_drag(self, s, attachable):
        """Track hand guidance after a clean stop without claiming the drive."""
        source = (s["feedback_generation"], s["takeover_generation"])
        if (
            self.armed
            or not self.wide_allowed
            or self.anchor is None
            or self._source is None
            or source[0] != self._source[0]
            or source[1] <= self._source[1]
            or self.device.guided_release != source
            or self.device.last_non_drag > self._source[1]
            or source == self._observed_release
            or self._task["status"] not in ("idle", "succeeded")
            or self.fault
            or self.unconfirmed
            or self.native_jog
            or self._permit
            or self._stop_candidate
            or self._interrupted_move
            or self.device.interrupted
            or s["feedback_clock"]["freeze_faults"] != self._armed_freeze_faults
        ):
            return False
        if not attachable or s["feedback_frozen"]:
            return True
        # Consume this release once. A later position change without a new
        # drag must not move the reference, even if it re-enters the workcell.
        self._observed_release = source
        reference = m.feedback_reference(s["positions"])
        if wide.setup_issue(s) or not wide.inside(
            self.wide_anchor, reference, wide.ROUNDING, self.workspace
        ):
            return False
        self.anchor = reference.copy()
        self.reference = reference
        self._epoch = secrets.randbits(48) + 1
        # _source still identifies the last armed session. Only a new
        # authorized attach can replace it or enable commands.
        return False

    def read(self):
        if self.closed:
            raise RuntimeError("M1 Pro adapter is closed")
        if self.sim:
            data = self._sample_sim()
            teaching = False
        else:
            try:
                s = self.device.read()
                self.data = s
                self.q = s["positions"]
                if self.armed:
                    self._monitor(s)
                # The generic manager watches packet delivery. Carry the true
                # measurement age separately across DDS and restore it in Transport.
                data = dict(
                    s,
                    connected=True,
                    command_ready=self.armed and not self.fault,
                    measurement_age=s["feedback_age"],
                    feedback_age=s["feedback_packet_age"],
                )
            except (OSError, ValueError, RuntimeError) as exc:
                if self.armed:
                    self._failure(exc)
                data = dict(
                    self.data,
                    connected=False,
                    command_ready=False,
                    feedback_age=1.0,
                    feedback_clock=self.device.clock.stats,
                    feedback_issue=self.device.clock.issue or self.device.last_issue,
                    errors=[str(exc)],
                )
            teaching = self._foreign(data) and not self.device.local_jog
        errors = list(data["errors"])
        if self._stop_candidate:
            try:
                still_valid = data["connected"] and self._candidate_valid(data)
            except OSError:
                still_valid = False
            if not still_valid:
                self._stop_candidate = None
        if self.fault and self.fault not in errors:
            errors.append(self.fault)
        # ros2_control and the Dashboard always receive the untouched encoders.
        # A separate start reference is for preflight and hold comparisons only.
        raw = data.pop("raw_positions", None)
        if raw is not None:
            data["control_positions"] = data["positions"]
            data["positions"] = raw
            data["target_positions"] = data.pop("raw_target_positions")
        attachable = self._attachable(data)
        pending = False
        if not self.sim and not self.armed and data.get("connected"):
            pending = self._observe_released_drag(data, attachable)
        return dict(
            data,
            errors=errors,
            backend="sim" if self.sim else "hardware",
            joint_names=list(m.NAMES),
            position_source="simulation" if self.sim else "QActual",
            device_mode=data["mode"],
            read_only=not self.writable,
            native_target_positions=data["target_positions"],
            driver_monotonic=time.monotonic(),
            firmware_epoch=self._epoch,
            firmware_input=self._input,
            alarm_disable_id=self._alarm_disable_id,
            cleared_alarm_id=self._cleared_alarm_id,
            vertical_stroke=self.stroke.snapshot() if self.stroke else None,
            wide_motion=self.wide_allowed,
            point_motion=self.point_allowed,
            linear_path=self.point_allowed,
            linear_path_full_speed=self.point_allowed,
            linear_path_acceleration=self.point_allowed,
            native_curve_path=self.point_allowed,
            native_curve_max_segments=curved.MAX_SEGMENTS if self.point_allowed else 0,
            linear_acceleration=self.point_allowed,
            native_jog=self.jog_allowed,
            workspace_spec=self.workspace_spec,
            wide_anchor=self.wide_anchor,
            fine_anchor=self.anchor,
            external_power=self._external_power(data),
            attachable=attachable,
            last_disable=self.last_disable,
            stop_candidate=self._stop_candidate,
            last_adoption=self.last_adoption,
            firmware_motion=self._task.copy(),
            stop_unconfirmed=self.unconfirmed,
            recovery_required=bool(self.fault),
            physical_teach=dict(
                active=teaching,
                pending=self._manual or pending,
                generation=data.get("takeover_generation", 0),
            ),
            freedrive=dict(available=False, active=False, confirmed=False),
        )

    def enable_observed(self, enabled, observe):
        """Let the manager publish fresh read-only samples between diagnostics."""
        return self.enable(enabled, observe=observe)

    def enable(self, enabled, *, observe=None):
        if type(enabled) is not bool or self.closed or not self.writable:
            raise RuntimeError("explicit writable enable/disable required")
        if self.sim:
            self.reference = self.q.copy()
            self.dq = [0.0] * 4
            self.enabled = self.armed = enabled
            return
        permit, self._permit = self._permit, None
        if (
            not permit
            or permit[0]
            not in ((admission.ENABLE, admission.ATTACH) if enabled else (admission.DISABLE,))
            or time.monotonic() >= permit[1]
        ):
            raise RuntimeError("fresh application authorization required")
        before = self._before_send()
        if not enabled:
            self.armed = False
            self.device.mark_control(True)
            try:
                after = self.device.dashboard(
                    "DisableRobot", send_before=permit[1], guard=self._before_send
                )
                if (
                    after["feedback_generation"],
                    after["takeover_generation"],
                ) != self._admission_source:
                    raise RuntimeError(
                        "Feedback source or physical ownership changed during disable"
                    )
                if before["enabled"]:
                    self._record_disabled_stop(before, after)
                    start, end = before["positions"], after["positions"]
                    self.last_disable = dict(
                        held_positions=start,
                        disabled_positions=end,
                        shift_si=[y - x for x, y in zip(start, end, strict=True)],
                        outside_arrival_tolerance=not m.near(start, end),
                        feedback_generation=after["feedback_generation"],
                        before_ms=before["timestamp_ms"],
                        after_ms=after["timestamp_ms"],
                    )
                    # STEP bounds one motion, not the next operator's starting
                    # pose. End only a clean, verified wide-mode fine session.
                    # Explicit workcell limits, interrupted moves and the
                    # separate fixed commissioning/benchmark scopes stay fenced.
                    self.device.power_hold = None
                    self._released = True
                    if (
                        self.wide_allowed
                        and self.anchor is not None
                        and not self.fault
                        and not self.unconfirmed
                        and self._task["status"] in ("idle", "succeeded")
                        and self._source == self._admission_source
                        and m.near(start, self.anchor, STEP)
                        and m.near(start, end, wide.CORRIDOR)
                    ):
                        self.last_disable["previous_fine_anchor"] = self.anchor.copy()
                        self.anchor = None
                if not self.fault:
                    self.device.mark_control(False)
            except (RuntimeError, OSError, ValueError) as exc:
                self._failure(f"disable unconfirmed: {exc}")
                self.unconfirmed = True
                raise
            return
        if self.fault or self.armed:
            raise RuntimeError("stop before re-arming hardware")
        attaching = permit[0] == admission.ATTACH
        if attaching and not self._attachable(before):
            raise RuntimeError("Drive is no longer ready to attach")
        if not attaching and self._external_power(before):
            raise RuntimeError("Already powered drive requires a measured attachment")
        self._verified_hold = self._stop_candidate = None
        # ATTACH already requires 120 ms of distinct stationary measurements.
        # Reuse that proof instead of blocking publication for another quiet
        # window. Recheck it below and retain dashboard/source/dispatch guards.
        if not attaching:
            before = self.device.preflight()
        if self.stroke:
            self.stroke.check(before)
            if self.anchor is not None or not m.near(before["positions"], self.stroke.origin):
                raise RuntimeError("Require a new session at the approved initial position")
        self._before_send()
        q = (
            m.checked(m.feedback_reference(before["positions"], margin=m.POWER_SHIFT))
            if (not self.stroke and (attaching or not before["enabled"]))
            else m.measured(before["positions"])
        )
        if attaching and not self._attachable(before):
            raise RuntimeError("Drive changed during stationary verification")
        if self.workspace and wide.setup_issue(before):
            raise RuntimeError(wide.setup_issue(before))
        if self.wide_allowed and not wide.inside(
            self.wide_anchor or q, wide.held_position(q, self.anchor), wide.ROUNDING, self.workspace
        ):
            raise RuntimeError("Starting pose outside the large-travel workcell")
        dashboard = (
            protocol.read_dashboard(self.device.host)
            if observe is None
            else protocol.read_dashboard(self.device.host, observe=observe)
        )
        if protocol.dashboard_issues(before, *dashboard):
            raise RuntimeError("firmware state and actual feedback disagree")
        if self.anchor is not None and not m.near(q, self.anchor, STEP):
            raise RuntimeError("outside original commissioning envelope")
        self._before_send()
        self.device.mark_control(True)
        try:
            latest = self._before_send()
            if (
                not idle(latest)
                or not compatible(latest)
                or latest["enabled"] != before["enabled"]
                or not m.near(before["positions"], latest["positions"])
                or time.monotonic() >= permit[1]
            ):
                raise RuntimeError("hardware changed before enable")
            if attaching or latest["enabled"]:
                if not latest["enabled"]:
                    raise RuntimeError("Drive lost power during attachment")
                after = latest
            else:
                after = self.device.dashboard(
                    "EnableRobot", send_before=permit[1], guard=self._before_send
                )
            tolerance = m.TOL if latest["enabled"] else m.POWER_SHIFT
            if not compatible(after) or not m.near(
                latest["positions"], after["positions"], tolerance
            ):
                raise RuntimeError("unexpected pose after enabling")
            self._source = self._admission_source
            self._armed_freeze_faults = after["feedback_clock"]["freeze_faults"]
            if self.stroke or (latest["enabled"] and not attaching):
                self.reference = m.measured(after["positions"])
            else:
                self.reference = self.device.capture_power_hold(after)
            if self.workspace and not self.workspace.containing(self.reference):
                raise RuntimeError("使能后的实测位置不在指定工作区内")
            self._input = "waiting"
            if self.anchor is None:
                self.anchor = self.reference.copy()
            if self.wide_allowed and self.wide_anchor is None:
                self.wide_anchor = self.reference.copy()
            self._released = False
            self.armed = True
        except (RuntimeError, OSError, ValueError) as exc:
            self._failure(exc)
            self.unconfirmed = True
            raise

    def _reset_after_drag(self, task, expires):
        """Fence the firmware queue once, only for a new signed endpoint."""
        source = self._admission_source
        if source != self.device.last_drag_source or source == self._reset_drag_source:
            return

        def guard():
            if self._task is not task or task["status"] != "preflight" or self.closed:
                raise RuntimeError("拖动后定位已取消")
            self._before_send()

        self.device.preflight()
        guard()
        self.device.dashboard("ResetRobot", send_before=expires, guard=guard)
        guard()
        self._reset_drag_source = source
        task["post_drag_reset"] = True

    def _prepare(self, task, expires):
        try:
            self._reset_after_drag(task, expires)
            if self.stroke:
                command = self.device.prepare_vertical(
                    self.stroke, task["positions"], self.stroke_index
                )
            elif "axis" in task:
                move = self.device.wide_move
                if move is None or list(move.target) != task["positions"]:
                    raise RuntimeError("Motion permission withdrawn")
                command = self.device.prepare_wide(move)
                if move.line:

                    def guard():
                        if self._task is not task or self.device.wide_move is not move:
                            raise RuntimeError("Linear review withdrawn")
                        self._before_send()

                    protocol.verify_line(self.device.host, move, send_before=expires, guard=guard)
            else:
                command = self.device.prepare(task["positions"], self.anchor, task.get("acc_j", 1))
            if time.monotonic() >= expires:
                raise TimeoutError("endpoint expired during preflight")
            prepared = protocol.MotionExchange(self.device.host, command)
        except (RuntimeError, OSError, ValueError) as exc:
            prepared = exc
        with self._mutex:
            if self._task is not task or task["status"] != "preflight" or self.closed:
                if not isinstance(prepared, Exception):
                    prepared.socket.close()
                return
            self._prepared = prepared
        if not isinstance(prepared, Exception):
            prepared.wait_for_reply(expires)

    def _cancel_exchange(self):
        if self._curve_queue is not None:
            self._curve_queue.cancel()
            self._curve_queue = None
        if self._next_line is not None:
            self._next_line.cancel()
            self._next_line = None
        if self.native_jog:
            self.native_jog.close()
            self.native_jog = None
        with self._mutex:
            self._curve = None
            exchange = self._exchange or self._prepared
            self._exchange = self._prepared = None
            if self._task["status"] in _PENDING:
                self._task.update(status="cancelled", error="explicit stop")
        if exchange is not None and not isinstance(exchange, Exception):
            exchange.cancel()

    def _monitor_jog(self, s):
        if (
            self._source != (s["feedback_generation"], s["takeover_generation"])
            or self._source != self._admission_source
            or self._foreign(s)
            or self.device.wide_fault
            or not compatible(s)
            or s["feedback_clock"]["freeze_faults"] != self._armed_freeze_faults
        ):
            raise RuntimeError("点动反馈或控制状态已改变")
        if self.device.wide_move:
            self._check_wide(s)

    def command(self, target):
        if not self.armed or not self.writable or self.closed:
            raise RuntimeError("M1 Pro command gate is closed")
        if self.sim:
            self.reference = m.checked(target)
            return
        if self._manual:
            return
        if self._input == "waiting":
            # ros2_control seeds each newly claimed command interface with an
            # encoder sample. It may sit a few counts beyond an exact endpoint.
            # Only this inert hold (and its identical repeats) is feedback.
            hold = m.measured(self.device.power_position(self.data, m.vector(target)))
            if not m.near(hold, self.q):
                raise RuntimeError("position controller did not start at the measured hold")
            self.reference = hold
            self._activation_hold = tuple(target)
            self._input = "idle"
            return
        if self._activation_hold is not None and tuple(target) == self._activation_hold:
            return
        self._activation_hold = None
        q = m.checked(target)
        if self.native_jog:
            self.reference = q
            self.native_jog.write(q, self._monitor_jog)
            return
        if self._task.get("curve"):
            self._command_curve(q)
            return
        if self._next_line is not None and tuple(q) == self._next_line.move.target:
            self._next_line.claimed = True
            self._write_continuation(self._next_line)
            return
        task = self._task
        if task["status"] == "prepared" and q == task["positions"]:
            if time.monotonic() >= self._expires:
                raise RuntimeError("expired endpoint")
            if self._worker and self._worker.is_alive():
                raise RuntimeError("previous firmware preflight not finished")
            self.reference = q
            task["status"] = "preflight"
            self._exchange = None
            self._worker = threading.Thread(
                target=self._prepare, args=(task, self._expires), daemon=True
            )
            self._worker.start()
            return
        if q != self.reference:
            # A newly claimed interface begins with measured encoder noise.
            # Never write it to the device and never track unapproved targets.
            if task["status"] not in ("preflight", "running") and m.near(q, self.q):
                return
            raise RuntimeError("position target has no matching one-shot authorization")
        if task["status"] != "preflight":
            return
        if self.data.get("feedback_frozen"):
            # The worker may already have prepared a socket. Leave its one-shot
            # request untouched until we can check an advancing sample again.
            return
        with self._mutex:
            pending, self._prepared = self._prepared, None
        if pending is None:
            return
        try:
            if isinstance(pending, Exception):
                raise pending
            self._exchange = pending
            s = self.device.read()
            self._monitor(s)
            if not m.near(s["positions"], self._start_q):
                raise RuntimeError("start changed before firmware submission")
            if self.stroke:
                self.stroke.endpoint(s["positions"], q, self.stroke_index)
                self.device.stroke_leg = self.stroke_index
            ratios = (
                self.stroke.ratios(self.stroke_index)
                if self.stroke
                else (task.get("speed_j", 1), task.get("acc_j", 1))
            )
            capture = MotionSpeeds(task["id"], s, ratios)
            capture.window.linear = self._admission_op in admission.LINEAR
            self.device.motion_speeds = capture
            try:
                pending.send_once(send_before=self._expires, guard=self._before_send)
            except _AwaitMeasurement:
                # The final guard runs before MotionExchange sets a deadline
                # or sends any bytes. A dispatched exchange is never retried.
                self.device.motion_speeds = None
                self._exchange = None
                with self._mutex:
                    self._prepared = pending
                return
            move = self.device.wide_move
            duration = (
                point.timeout(move.start, move.target, move.speed, bool(move.line))
                if move and not move.axis
                else 5.0
            )
            self._deadline = time.monotonic() + duration
            self._settled = None
            task.update(
                status="running",
                acknowledged=False,
                start_observed=False,
                start_positions=self._start_q.copy(),
                queue_running_at_send=s["queue_running"],
            )
        except (RuntimeError, OSError, ValueError) as exc:
            self._failure(exc)
            self.device.motion_speeds = None
            self._cancel_exchange()
            raise RuntimeError(self.fault) from exc

    def hold_reference(self):
        self._input = "waiting"
        self._epoch = secrets.randbits(48) + 1
        self._permit = None
        if self.armed and self._task["status"] in _PENDING:
            self.stop()
        self.reference = self.q.copy()

    def _stationary_alarm(self, deadline, *, clearing=False):
        def guard():
            if self._cancel_epoch != _generation() or time.monotonic() >= deadline:
                raise RuntimeError("报警处理请求已失效")
            s = self.device.stop_evidence(self._admission_source)
            if (
                s["robot_mode"] != 9
                or s["enabled"] != self._admission_enabled
                or (clearing and admission.fault_context(s) != self._alarm_review)
                or s["feedback_frozen"]
                or s["feedback_age"] >= 0.12
                or s["running"]
                or s["paused"]
                or not m.near(s["positions"], self._admission_position, _REST_RANGE)
            ):
                raise RuntimeError("报警状态变化或未确认设备静止")
            return s

        first = guard()
        # Use the same stable-position evidence as external attachment.
        # An isolated noisy velocity sample must not prevent power-off.
        while guard()["timestamp_ms"] - first["timestamp_ms"] < _SETTLE_MS:
            time.sleep(0.008)
        return guard

    def _clear_alarm(self, deadline):
        guard = self._stationary_alarm(deadline, clearing=True)
        host = self.device.host
        if (
            protocol.mode_query(host) != 9
            or protocol.read_alarm(host)["groups"] != self._alarm_review["groups"]
        ):
            raise RuntimeError("控制器报警已变化，请重新核对")
        # ClearError is not a queue fence. Never issue Continue or replay the
        # interrupted goal. The enclosing stop must still clear the queue.
        protocol.request(host, 29999, "ClearError()", send_before=deadline, guard=guard)

    def _disable_in_alarm(self, deadline):
        """A confirmed power-off does not acknowledge or clear a controller alarm."""
        guard = self._stationary_alarm(deadline)
        stopped = self.device.dashboard("DisableRobot", send_before=deadline, guard=guard)
        if self._admission_source != (
            stopped["feedback_generation"],
            stopped["takeover_generation"],
        ):
            raise RuntimeError("失能期间反馈来源改变")
        self._alarm_disable_id = self._admission_id
        self.device.power_hold = None
        self._released = True
        self.armed = False
        if idle(stopped) and compatible(stopped):
            self.device.mark_control(False)
            self.fault = ""
            self.unconfirmed = False
            self._stop_proof = (
                self._admission_source,
                stopped["timestamp_ms"],
                stopped["positions"],
            )
        else:
            self.fault = "驱动已失能，控制器报警仍在，请排除报警后确认停止"
            self.unconfirmed = True
            self.device.mark_control(True)

    def stop(self):
        self._stop_proof = None
        self._manual = False
        self._verified_hold = self._stop_candidate = None
        if self.closed:
            raise RuntimeError("M1 Pro is closed")
        if not self.writable:
            # Explicit hardware/stop must not acknowledge a physical stop on
            # externally powered equipment. Passive lifecycle exit is separate.
            s = self.device.read()
            if s["enabled"] or not idle(s):
                raise RuntimeError("read-only M1 Pro; no physical stop sent")
            return
        self._epoch = secrets.randbits(48) + 1
        self._input = "waiting"
        permit, self._permit = self._permit, None
        pending_at_stop = self._task["status"] in _PENDING
        no_start = (
            pending_at_stop and self._task.get("no_start") and not self._task.get("start_observed")
        )
        if no_start:
            self._finish_meter()
            self._task["status"] = "aborted"
        jog = self.native_jog
        self._cancel_exchange()
        wide_move = self.device.wide_move if self.device else None
        if self.device:
            self.device.wide_move = None
            self.device.motion_speeds = None
        self.reference = self.q.copy()
        if self.sim:
            self.armed = False
            self.dq = [0.0] * 4
            return
        if permit and permit[0] == admission.ALARM_DISABLE:
            self._disable_in_alarm(permit[1])
            return
        clearing = bool(permit and permit[0] == admission.CLEAR_ERROR)
        recovering = clearing or bool(permit and permit[0] == admission.RECOVER)
        if recovering:
            if time.monotonic() >= permit[1]:
                raise RuntimeError("Stop recovery authorization expired")
            self._recovery_guard()
        if self.unconfirmed and not self.armed and not recovering:
            raise RuntimeError("explicit stop recovery authorization required")
        if not (
            recovering or self.armed or self.unconfirmed or self.device.interrupted or self.fault
        ):
            if not idle(self.device.read()):
                raise RuntimeError("no motion authority; cannot confirm stationary hardware")
            return
        self.armed = False
        previous = self.fault
        try:
            ownership = self._admission_source if recovering or self.unconfirmed else self._source
            self.device.stop_evidence(ownership)
            if clearing:
                self._clear_alarm(permit[1])
            elif recovering and idle(self._recovery_guard()):
                self.device.preflight()
            stopped = self.device.dashboard(
                "ResetRobot",
                send_before=permit[1] if recovering else None,
                guard=self._recovery_guard
                if recovering
                else lambda: self.device.stop_evidence(ownership),
            )
            self.device.stop_evidence(ownership)
            if clearing:
                alarm = protocol.read_alarm(self.device.host)
                if any(alarm["groups"]):
                    raise RuntimeError(alarm["message"])
                current = self._recovery_guard()
                if (
                    protocol.mode_query(self.device.host) != stopped["robot_mode"]
                    or not idle(current)
                    or current["robot_mode"] != stopped["robot_mode"]
                    or (current["enabled"] and not self._admission_enabled)
                    or not m.near(current["positions"], stopped["positions"])
                ):
                    raise RuntimeError("未确认清除后的驱动和停止状态")
                self._cleared_alarm_id = self._admission_id
            if jog and jog.started is not None and not jog.done.is_set():
                raise RuntimeError("点动停止线程未结束")
            if (
                jog
                and jog.started is not None
                and self.workspace.containing(m.feedback_reference(stopped["positions"]))
            ):
                self.anchor = m.feedback_reference(stopped["positions"])
            if (
                wide_move
                and wide.inside(self.wide_anchor, stopped["positions"], workspace=self.workspace)
                and not self.device.wide_fault
            ):
                self.anchor = m.feedback_reference(stopped["positions"])
            self.device.mark_control(False)
            self.unconfirmed = False
            self.fault = ""
            if no_start:
                self._task["stop_confirmed"] = True
                self._released = True
            if recovering:
                self._stop_proof = (ownership, stopped["timestamp_ms"], stopped["positions"])
        except (RuntimeError, OSError, ValueError) as exc:
            self.unconfirmed = True
            self.fault = f"{previous}; stop unconfirmed: {exc}"
            # A failed idle hold is a controller fault, not a retroactive
            # cancellation of a measured success (or an earlier abort).
            if pending_at_stop:
                self._task.update(status="aborted", error=self.fault)
            self.device.mark_control(True)
            raise

    def close(self):
        if self.closed:
            return
        try:
            if self.armed:
                self.stop()
        finally:
            self.closed = True
            self._cancel_exchange()
            if self._worker:
                self._worker.join(timeout=2.0)
            if self.device:
                self.device.close()
