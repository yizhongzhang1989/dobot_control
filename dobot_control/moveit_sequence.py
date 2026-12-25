"""M1 native implementation of the standard MoveIt sequence endpoints.

IK, primitive validation, controller ownership and native queueing stay here.
The application submits Cartesian constraints and never imports this module.
"""

import copy
import math
import time
from contextlib import contextmanager
from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation

from robot_application_toolkit.control_lease import control_scope
from robot_application_toolkit.motion_sequence import CartesianSequence, parse_sequence
from robot_application_toolkit.sequence_evidence import SequenceEvidence

from . import curved, model as m, point
from .line_path import PULSE_TIMEOUT

PIPELINE = "dobot_native"


@dataclass
class Prepared:
    path: list
    identity: tuple
    start: list
    segments: list
    sequence: object

    @property
    def response(self):
        # Materialize the deeply nested ROS message only in the sequence
        # frontend. The control process retains plain geometric data.
        from moveit_msgs.msg import MotionSequenceResponse, MoveItErrorCodes, RobotTrajectory
        from trajectory_msgs.msg import JointTrajectoryPoint

        response = MotionSequenceResponse()
        response.error_code.val = MoveItErrorCodes.SUCCESS
        response.sequence_start.joint_state.name = m.NAMES
        response.sequence_start.joint_state.position = self.start
        trajectory = RobotTrajectory()
        trajectory.joint_trajectory.joint_names = m.NAMES
        trajectory.joint_trajectory.points = [JointTrajectoryPoint(positions=q) for q in self.path]
        response.planned_trajectories = [trajectory]
        return response


def percentage(value):
    ratio = round(value * 100)
    if not 1 <= ratio <= 100 or not math.isclose(value * 100, ratio, abs_tol=1e-8):
        raise ValueError("Native scaling requires an exact integer percentage in 1..100")
    return ratio


def native_path(sequence, area):
    if sequence.group != "arm" or sequence.base_frame != "base_link" or sequence.link != "flange":
        raise ValueError("M1 sequence requires arm / base_link / flange")
    if set(sequence.joint_names) != set(m.NAMES):
        raise ValueError("Sequence joint names differ from the M1 model")
    start = m.checked([sequence.start_positions[sequence.joint_names.index(n)] for n in m.NAMES])
    previous, segments = start, []
    for index, segment in enumerate(sequence.segments):
        offset = Rotation.from_quat(segment.orientation).apply(sequence.target_offset)

        def solve(xyz, seed):
            try:
                return m.ik(
                    dict(
                        position=(np.asarray(xyz) - offset).tolist(),
                        orientation=list(segment.orientation),
                    ),
                    seed,
                )
            except ValueError as exc:
                point = ", ".join(f"{v * 1000:.3f}" for v in xyz)
                raise ValueError(
                    f"路径第 {index + 1}/{len(sequence.segments)} 段，"
                    f"约束点 XYZ=[{point}] mm：{exc}"
                ) from exc

        goal = solve(segment.position, previous)
        item = dict(
            positions=goal,
            speed=percentage(segment.velocity_scale),
            acceleration=percentage(segment.acceleration_scale),
            # Nonzero radii are supported only at already tangent joins.
            # There is no conversion from a length into a CP percentage.
            # curved.plan rejects any join requiring a geometric corner cut.
            cp=100 if segment.blend_radius else 0,
        )
        if segment.via is not None:
            item["via"] = solve(segment.via, previous)
        segments.append(item)
        previous = goal
    moves = curved.plan(start, segments, area)
    # Preserve non-overlapping MoveIt blend regions. M1 only performs native
    # lookahead on the original C1 path; it never invents a fillet of this radius.
    for i, segment in enumerate(sequence.segments):
        previous_radius = sequence.segments[i - 1].blend_radius if i else 0.0
        chord = math.dist(moves[i].line.start[:3], moves[i].line.end[:3])
        if previous_radius + segment.blend_radius >= chord:
            raise ValueError("Sequence blend regions overlap")
    return start, segments, moves


class NativeSequenceProvider:
    def __init__(self, robot):
        if not robot._curves_supported:
            raise ValueError("Loaded controller has no native curve execution")
        self.robot = robot
        self.evidence = SequenceEvidence()

    def profile(self):
        return dict(
            evidence_schema=1,
            start_pose_field="kinematic_tcp_pose",
            start_tolerances=list(m.REST_RANGE),
            planning_service="plan_sequence_path",
            sequence_action="sequence_move_group",
            pipeline=PIPELINE,
            group="arm",
            base_frame="base_link",
            link="flange",
            max_items=self.robot._curve_max_segments,
            min_items=2,
            velocity_scale=[0.01, 1.0],
            acceleration_scale=[0.01, 1.0],
            scale_resolution=0.01,
            planners=["LIN", "CIRC"],
            blending="tangent_only",
            planned_trajectory_timing="untimed_geometry",
            collision_checked=False,
            producer_heartbeat=True,
            producer_heartbeat_timeout_s=PULSE_TIMEOUT,
            execution=dict(
                planner="driver_native_geometry",
                controller="native_command_queue",
                cancel="goal_uuid",
                completion="hold_and_release",
                producer_loss="hold_and_release",
            ),
            observation=dict(
                source="30004",
                position="measured_joints_fk",
                rates=[
                    dict(key="speed", label="SpeedL", unit="%"),
                    dict(key="acceleration", label="AccL", unit="%"),
                    dict(key="global_speed", label="全局倍率", unit="%"),
                ],
            ),
            rate_basis=dict(
                source="Dobot per-command SpeedL and AccL; global firmware override is separate",
                units="firmware percent; not SI speed or measured acceleration",
            ),
        )

    def prepare(self, request):
        robot = self.robot
        sequence = (
            request
            if isinstance(request, CartesianSequence)
            else parse_sequence(request, max_items=robot._curve_max_segments, pipelines=[PIPELINE])
        )
        with robot._lock:
            state = robot.state()
            if issue := point.review_issue(state, 0.12):
                raise RuntimeError(issue)
            identity = point.identity(state)
        start, segments, moves = native_path(sequence, robot.workspace)
        if not m.near(start, m.start_positions(state), m.REST_RANGE):
            raise RuntimeError("Sequence start differs from measured robot state")
        with robot._lock:
            if point.identity(robot.state()) != identity:
                raise RuntimeError("Controller changed during sequence planning")
        # This method releases its own lock during expensive path geometry.
        # An outer lock would starve state publication and stop on long paths.
        review = robot._preview_curves(segments, start=start)
        if review["identity"] != identity:
            raise RuntimeError("Controller changed during sequence planning")
        # This pipeline returns an untimed geometric plan. Native firmware owns
        # timing; do not fabricate timestamps or advertise ExecuteTrajectory.
        path = [
            list(q)
            for i, move in enumerate(moves)
            for q in (move.line.samples if i == 0 else move.line.samples[1:])
        ]
        return Prepared(path, identity, start, segments, sequence)

    @contextmanager
    def execution(self, prepared, goal_id, check):
        robot = self.robot
        with robot._lock:
            state = robot.state()
            if issue := point.review_issue(state, 0.12):
                raise RuntimeError(issue)
            if point.identity(state) != prepared.identity or not m.near(
                m.start_positions(state), prepared.start, m.REST_RANGE
            ):
                raise RuntimeError("Sequence controller or start changed before execution")
            if not state["enabled"]:
                raise RuntimeError("Sequence execution requires an already enabled robot")
            lease = robot.sequence_lease.acquire("moveit:" + goal_id, 30.0)
        sequence = prepared.sequence
        self.evidence.begin(
            goal_id,
            joint_names=m.NAMES,
            base_frame=sequence.base_frame,
            link=sequence.link,
            target_offset=sequence.target_offset,
        )
        succeeded = held = False
        with control_scope(lease["token"]):
            try:
                check()
                with robot._lock:
                    snapshot = robot.state() if not robot.armed else None
                    if snapshot is not None and not snapshot["enabled"]:
                        raise RuntimeError("Robot was disabled before attachment")
                if snapshot is not None:
                    # The existing attachment transaction serializes admission
                    # while leaving measured state publication and stop live.
                    robot._arm(attach=snapshot)
                review = robot._preview_curves(prepared.segments, start=prepared.start)
                with robot._lock:
                    check()
                    task = robot._start_curves(review["plan_id"])
                run = NativeSequenceRun(
                    robot, task["id"], goal_id, self.evidence, sequence, prepared.segments
                )
                yield run
                succeeded = run.succeeded
            finally:
                try:
                    state = robot.stop()
                    graph = state["ros2_control"]
                    if (
                        not state["connected"]
                        or state["motion"]
                        or state["stop_unconfirmed"]
                        or state["mode"] not in ("idle", "disabled")
                        or any(graph[k] for k in ("armed", "claimed", "stopping"))
                    ):
                        raise RuntimeError("Sequence hold and controller release unconfirmed")
                    held = True
                finally:
                    self.evidence.finish(
                        goal_id,
                        succeeded=succeeded,
                        stop_confirmed=held,
                        final_generation=state.get("command_generation") if held else None,
                    )
                    # Retire only application ownership. A failed hold leaves
                    # the controller's existing fault/stop-unconfirmed latch
                    # intact and is reported as failure by the action server.
                    # Explicit recovery must remain usable from the normal UI.
                    if robot.sequence_lease.snapshot()["active"]:
                        robot.sequence_lease.release()
                    else:
                        robot.sequence_lease.take_expiration()


class NativeSequenceRun:
    def __init__(self, robot, motion_id, goal_id, evidence, sequence, targets):
        self.robot, self.motion_id, self.goal_id = robot, motion_id, goal_id
        self.records = []
        self.evidence, self.sequence, self.targets = evidence, sequence, targets
        self.succeeded = False

    def poll(self):
        self.robot.sequence_lease.renew(30.0)
        reply = self.robot._pulse_lines(
            dict(id=self.motion_id, cursor=len(self.records), stamp_ns=time.time_ns())
        )
        for raw in reply["completed"]:
            record = copy.deepcopy(raw)
            record["observed_rates"] = normalized_rates(raw.get("measured_speeds"))
            segment = self.sequence.segments[record["segment"]]
            record["endpoint_kind"] = "tangent_join" if segment.blend_radius else "exact_stop"
            record["native_endpoint_within_tolerance"] = raw["endpoint_observed"]
            record["endpoint_observed"] = False
            if record.get("positions") is not None:
                pose = m.fk(record["positions"])
                offset = Rotation.from_quat(pose["orientation"]).apply(self.sequence.target_offset)
                pose["position"] = (np.asarray(pose["position"]) + offset).tolist()
                record["constrained_pose"] = pose
                if segment.blend_radius:
                    # The native bit means exact joint endpoint tolerance.
                    # Tangent joins are observed while passing, using the
                    # existing verification envelope, not commanded stops.
                    distance = record.get("distance_m")
                    record["endpoint_observed"] = (
                        type(distance) in (int, float) and 0 <= distance <= 0.003
                    )
                else:
                    record["endpoint_observed"] = raw["endpoint_observed"] and m.near(
                        record["positions"], self.targets[record["segment"]]["positions"]
                    )
            record["source"] = "30004"
            self.evidence.append(self.goal_id, record)
        self.records.extend(copy.deepcopy(reply["completed"]))
        if reply["status"] not in ("running", "succeeded"):
            raise RuntimeError(reply["error"] or "Native sequence interrupted")
        self.succeeded = reply["status"] == "succeeded"
        return reply["status"]


def normalized_rates(raw):
    """Translate firmware observations only; keep the original record alongside them."""
    if (
        not isinstance(raw, dict)
        or raw.get("source") != "30004"
        or type(raw.get("samples")) is not int
        or raw["samples"] <= 0
    ):
        return None
    values = {}
    for key, native in (
        ("speed", "speed_l"),
        ("acceleration", "acc_l"),
        ("global_speed", "override_seen"),
    ):
        observed = raw.get(native)
        if (
            isinstance(observed, list)
            and observed
            and all(type(v) in (int, float) and 0 <= v <= 100 for v in observed)
        ):
            values[key] = sorted(set(observed))
    return dict(source="30004", samples=raw["samples"], values=values)
