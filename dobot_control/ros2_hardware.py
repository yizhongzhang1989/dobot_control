"""M1 Pro adapter for the toolkit robot_python_hardware/System plugin.

Only controller_manager's write callback submits firmware moves. A one-shot,
authenticated target must agree exactly with a claimed position interface.
Periodic writes and raw trajectories cannot become a backlog of JointMovJ calls.
"""

from __future__ import annotations

import secrets
import threading
import time

from . import admission, model as m, protocol, wide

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
from .clearance import require_clear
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

_PENDING = ("prepared", "preflight", "running")
_REST_SPEED = (0.012, 0.012, 0.003, 0.09)
_REST_RANGE = (0.0003, 0.0003, 0.00005, 0.0005)


class _AwaitMeasurement(RuntimeError):
    """No bytes were sent; recheck the pending endpoint on the next write tick."""


class Backend:
    """Position SystemInterface binding. All distances, including joint3, use SI."""

    def __init__(self, config):
        if (
            not isinstance(config, dict)
            or set(config)
            - {"backend", "allow_motion", "host", "vertical", "wide_motion", "workspace"}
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
        self.workspace_spec = config.get("workspace")
        self.workspace = wide.Workspace.parse(self.workspace_spec, config.get("host"))
        if self.workspace and not self.wide_allowed:
            raise ValueError("A workspace requires explicit wide motion")
        if self.stroke and not self.stop_recovery_supported:
            raise ValueError("A vertical stroke requires a paired writable manager")
        self.stroke_index = 0
        self._stop_proof = None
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
        self.rate_limits = [2 * v for v in m.RATE]
        self.last = time.monotonic()
        self.anchor = None
        self._epoch = secrets.randbits(48) + 1
        self._permit = None
        self._prepared = None
        self._exchange = None
        self._input = "waiting"
        self._worker = None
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
        return admission.parameter_schema()

    def configure_stop_recovery(self, changes):
        """The manager may only stage a signed stop if its generic fault latch is set."""
        self._stop_proof = None
        if (
            not self.stop_recovery_supported
            or self.armed
            or not changes.get(admission.TICKET)
            or changes[admission.TICKET][0] != admission.RECOVER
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
        if not (idle(s) or ongoing) or not compatible(s):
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
        op, identifier, expires, target, generation = admission.verify(
            changes, self.key, self._epoch
        )
        if self._task["status"] in _PENDING:
            raise RuntimeError("single-flight hardware already busy")
        s = self.device.read()
        if op == admission.RECOVER and self.armed:
            raise RuntimeError("Use normal stop while armed")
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
        if op in admission.MOVES:
            q = m.checked(target)
            require_clear(s["positions"], q)
            move = None
            if op in admission.WIDE:
                if not self.wide_allowed:
                    raise RuntimeError("Single-axis travel was not enabled on the manager")
                axis, speed_j = admission.WIDE[op]
                move = wide.WideMove.validate(
                    axis,
                    q,
                    self.wide_anchor,
                    s,
                    hold=self.anchor,
                    workspace=self.workspace,
                    speed_j=speed_j,
                )
            if self._input != "idle":
                raise RuntimeError("select a fresh position controller with a measured hold first")
            if m.near(q, s["positions"]) or m.near(q, self.reference):
                raise ValueError(
                    "endpoint must differ from the held position by more than settling tolerance"
                )
            if self.stroke:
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
                        self.wide_anchor, s["positions"], q, self.anchor, self.workspace
                    )
                )
                or (self.workspace and wide.setup_issue(s))
            ):
                raise RuntimeError("endpoint outside current M1 Pro commissioning envelope")
            self._input = "consumed"
            self._interrupted_move = self._verified_hold = self._stop_candidate = None
            self._task = dict(id=identifier, status="prepared", error="", positions=q)
            if move:
                self._task.update(axis=move.axis, speed_j=move.speed, acc_j=move.acceleration)
                self.device.wide_fault = None
                self.device.wide_move = move
            self._expires = expires
            self._start_q = m.checked(s["positions"])
            self._permit = None
        elif op == admission.ATTACH:
            if not self._attachable(s) or not m.near(s["positions"], m.checked(target)):
                raise RuntimeError("Powered drive is no longer idle at the reviewed position")
            self._permit = (op, expires)
        else:
            if target != [0.0] * 4 or (op == admission.ENABLE and self.fault):
                raise RuntimeError("enable blocked; verify stop and recovery")
            self._permit = (op, expires)
        self._cancel_epoch = generation
        self._admission_op = op
        self._stop_proof = None
        self._admission_source = (s["feedback_generation"], s["takeover_generation"])
        self._admission_position = list(s["positions"])
        self._admission_enabled = s["enabled"]
        self._epoch = secrets.randbits(48) + 1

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
                raise RuntimeError("Single-axis start changed")
        if self._admission_op in admission.MOVES:
            require_clear(s["positions"], self._task["positions"])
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

    def _stroke_guard(self, s):
        self.stroke.check(s, self.device.stroke_leg)
        if self.device.stroke_fault:
            raise RuntimeError(self.device.stroke_fault)
        if s["feedback_clock"]["freeze_faults"] or s["feedback_generation"] != 1:
            raise RuntimeError("Benchmark interrupted by long freeze or reconnected feedback")

    def _check_wide(self, s):
        if self.device.wide_move is None or self.device.wide_fault:
            raise RuntimeError(self.device.wide_fault or "Single-axis permission withdrawn")
        self.device.wide_move.check(s)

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

    def _monitor(self, s):
        if self._source != (s["feedback_generation"], s["takeover_generation"]):
            raise RuntimeError("hardware connection or physical authority changed")
        if s["feedback_clock"]["freeze_faults"] != self._armed_freeze_faults:
            # Catch a threshold crossing between two manager reads, even when
            # the first advancing frame has already arrived.
            if self.device.wide_move is not None:
                self.device.wide_fault = WIDE_FREEZE
                raise RuntimeError(WIDE_FREEZE)
            raise RuntimeError("source_timestamp_frozen over 500 ms")
        if self._foreign(s) or s["paused"] or s["errors"] or not compatible(s) or not s["enabled"]:
            raise RuntimeError("M1 Pro feedback or mode interlock changed")
        if self.stroke:
            self._stroke_guard(s)
        elif self.device.wide_move is not None:
            self._check_wide(s)
        elif not m.near(
            m.checked(s["positions"]), self.anchor, STEP_OBSERVATION if self.wide_allowed else STEP
        ):
            raise RuntimeError("measured positions outside commissioning envelope")
        elif self.wide_allowed and not all(
            wide.inside(self.wide_anchor, s[k], workspace=self.workspace)
            for k in ("positions", "target_positions")
        ):
            raise RuntimeError("Fine motion left the permitted travel envelope")
        status = self._task["status"]
        if self.workspace and status in _PENDING:
            horizontal = any(
                abs(self._task["positions"][i] - self._start_q[i]) > wide.HOLD_NOISE[i]
                for i in (0, 1)
            )
            if (
                horizontal
                and min(s["positions"][2], s["target_positions"][2])
                < wide.HORIZONTAL_CLEARANCE - wide.HOLD_NOISE[2]
            ):
                raise RuntimeError("Horizontal motion fell below the commissioned clearance")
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
        if s["robot_mode"] not in (5, 7) or now >= self._deadline:
            raise RuntimeError("firmware deadline or mode changed")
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
        target = self._task["positions"]
        if (
            s["timestamp_ms"] > self._after
            and idle(s)
            and m.near(s["positions"], target)
            and m.near(s["target_positions"], target)
            and m.near(s["velocities"], [0.0] * 4, _REST_SPEED)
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
            if s["timestamp_ms"] - self._settled[0] >= 120:
                capture = self.device.motion_speeds
                self.device.motion_speeds = None
                if capture is not None and capture.ticket == self._task["id"]:
                    self._task["measured_speeds"] = capture.snapshot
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
        self.fault = str(reason)
        if self._task["status"] in _PENDING:
            capture = self.device.motion_speeds if self.device else None
            if (
                capture
                and capture.ticket == self._task["id"]
                and capture.first_repeat
                and (self.fault == WIDE_FREEZE or "source_timestamp_frozen" in self.fault)
            ):
                self._task["first_repeat"] = capture.first_repeat
                if (
                    self.device.wide_move
                    and self._task.get("acknowledged")
                    and self.fault == WIDE_FREEZE
                    and self.device.wide_fault == WIDE_FREEZE
                    and capture.first_repeat["robot_mode"] == 7
                ):
                    self._interrupted_move = (self.device.wide_move, capture.ticket)
            self._task.update(status="aborted", error=self.fault)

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
            and self._external_power(s)
            and not self.fault
            and not self.unconfirmed
            and not self.device.interrupted
            and self._task["status"] not in _PENDING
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
        return s["timestamp_ms"] - rest[1] >= 120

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
            teaching = self._foreign(data)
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
            vertical_stroke=self.stroke.snapshot() if self.stroke else None,
            wide_motion=self.wide_allowed,
            workspace_spec=self.workspace_spec,
            wide_anchor=self.wide_anchor,
            fine_anchor=self.anchor,
            external_power=self._external_power(data),
            attachable=self._attachable(data),
            last_disable=self.last_disable,
            stop_candidate=self._stop_candidate,
            last_adoption=self.last_adoption,
            firmware_motion=self._task.copy(),
            stop_unconfirmed=self.unconfirmed,
            recovery_required=bool(self.fault),
            physical_teach=dict(
                active=teaching, pending=False, generation=data.get("takeover_generation", 0)
            ),
            freedrive=dict(available=False, active=False, confirmed=False),
        )

    def enable(self, enabled):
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
                    # The cumulative workcell, interrupted moves and the
                    # separate fixed commissioning/benchmark scopes stay fenced.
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
        before = self.device.preflight()
        if self.stroke:
            self.stroke.check(before)
            if self.anchor is not None or not m.near(before["positions"], self.stroke.origin):
                raise RuntimeError("Require a new session at the approved initial position")
        self._before_send()
        q = m.checked(before["positions"])
        if attaching and not self._attachable(before):
            raise RuntimeError("Drive changed during stationary verification")
        if self.workspace and wide.setup_issue(before):
            raise RuntimeError(wide.setup_issue(before))
        if self.wide_allowed and not wide.inside(
            self.wide_anchor or q, wide.held_position(q, self.anchor), wide.ROUNDING, self.workspace
        ):
            raise RuntimeError("Starting pose outside the large-travel workcell")
        if protocol.dashboard_issues(before, *protocol.read_dashboard(self.device.host)):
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
                or not m.near(q, latest["positions"])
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
            if not compatible(after) or not m.near(q, after["positions"]):
                raise RuntimeError("unexpected pose after enabling")
            self._source = self._admission_source
            self._armed_freeze_faults = after["feedback_clock"]["freeze_faults"]
            self.reference = m.checked(after["positions"])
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

    def _prepare(self, task, expires):
        try:
            if self.stroke:
                command = self.device.prepare_vertical(
                    self.stroke, task["positions"], self.stroke_index
                )
            elif "axis" in task:
                move = self.device.wide_move
                if move is None or list(move.target) != task["positions"]:
                    raise RuntimeError("Single-axis permission withdrawn")
                command = self.device.prepare_wide(move)
            else:
                command = self.device.prepare(task["positions"], self.anchor)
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
        with self._mutex:
            exchange = self._exchange or self._prepared
            self._exchange = self._prepared = None
            if self._task["status"] in _PENDING:
                self._task.update(status="cancelled", error="explicit stop")
        if exchange is not None and not isinstance(exchange, Exception):
            exchange.cancel()

    def command(self, target):
        if not self.armed or not self.writable or self.closed:
            raise RuntimeError("M1 Pro command gate is closed")
        q = m.checked(target)
        if self.sim:
            self.reference = q
            return
        if self._input == "waiting":
            # Activation has to write the current measured hold before any
            # permit is issued. Never let a cached command arm a new endpoint.
            if not m.near(q, self.q):
                raise RuntimeError("position controller did not start at the measured hold")
            self.reference = q
            self._input = "idle"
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
            raise RuntimeError("forward target has no matching one-shot authorization")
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
            self._deadline = time.monotonic() + 5.0
            self._settled = None
            task.update(status="running", acknowledged=False)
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

    def stop(self):
        self._stop_proof = None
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
        recovering = bool(permit and permit[0] == admission.RECOVER)
        if recovering:
            if time.monotonic() >= permit[1]:
                raise RuntimeError("Stop recovery authorization expired")
            self._recovery_guard()
        if self.unconfirmed and not self.armed:
            if not permit or permit[0] != admission.RECOVER or time.monotonic() >= permit[1]:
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
            if recovering and idle(self._recovery_guard()):
                self.device.preflight()
            stopped = self.device.dashboard(
                "ResetRobot",
                send_before=permit[1] if recovering else None,
                guard=self._recovery_guard
                if recovering
                else lambda: self.device.stop_evidence(ownership),
            )
            self.device.stop_evidence(ownership)
            if (
                wide_move
                and wide.inside(self.wide_anchor, stopped["positions"], workspace=self.workspace)
                and not self.device.wide_fault
            ):
                self.anchor = list(stopped["positions"])
            self.device.mark_control(False)
            self.unconfirmed = False
            self.fault = ""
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
