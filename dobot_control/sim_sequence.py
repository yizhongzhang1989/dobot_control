"""Single TCP LIN/CIRC through the standard action on the M1 simulator only.

The simulated plant supports timed joint trajectories. This provider cannot be
constructed for hardware and never advertises native SpeedL/AccL observations.
"""

import copy
import math
import time
from contextlib import contextmanager
from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation

from robot_application_toolkit.control_lease import control_scope
from robot_application_toolkit.motion_planning import matrix_pose
from robot_application_toolkit.motion_sequence import CartesianSequence, parse_sequence
from robot_application_toolkit.sequence_evidence import SequenceEvidence
from robot_application_toolkit.sequence_planning import SequenceLimits, plan_sequence

from . import model as m, point
from .moveit_sequence import percentage

PIPELINE = "m1_sim_joint_spline"


@dataclass
class Prepared:
    sequence: object
    plan: object
    identity: tuple
    model: object

    @property
    def response(self):
        from builtin_interfaces.msg import Duration
        from moveit_msgs.msg import MotionSequenceResponse, MoveItErrorCodes, RobotTrajectory
        from trajectory_msgs.msg import JointTrajectoryPoint

        response = MotionSequenceResponse()
        response.error_code.val = MoveItErrorCodes.SUCCESS
        response.sequence_start.joint_state.name = list(self.sequence.joint_names)
        response.sequence_start.joint_state.position = list(self.sequence.start_positions)
        trajectory = RobotTrajectory()
        trajectory.joint_trajectory.joint_names = list(self.sequence.joint_names)
        for t, q, v in zip(self.plan.times, self.plan.positions, self.plan.velocities):
            ns = round(t * 1e9)
            trajectory.joint_trajectory.points.append(
                JointTrajectoryPoint(
                    positions=q.tolist(),
                    velocities=v.tolist(),
                    time_from_start=Duration(sec=ns // 10**9, nanosec=ns % 10**9),
                )
            )
        response.planned_trajectories = [trajectory]
        return response


class SimSequenceProvider:
    def __init__(self, robot):
        if robot.hardware or robot.backend != "sim":
            raise ValueError("Timed M1 sequence execution is simulation-only")
        self.robot = robot
        self.evidence = SequenceEvidence()

    def limits(self):
        values = self.robot.parameters.values
        return SequenceLimits(
            tuple(values["motion.joint_velocity_limits"]),
            tuple(values["motion.joint_acceleration_limits"]),
            values["motion.linear_speed"],
            values["motion.angular_speed"],
        )

    def profile(self):
        limits = self.limits()
        return dict(
            evidence_schema=1,
            start_pose_field="kinematic_tcp_pose",
            start_tolerances=list(m.TOL),
            planning_service="plan_sequence_path",
            sequence_action="sequence_move_group",
            pipeline=PIPELINE,
            group="arm",
            base_frame="base_link",
            link="flange",
            min_items=1,
            max_items=1,
            planners=["LIN", "CIRC"],
            single_item_planners=["LIN", "CIRC"],
            velocity_scale=[0.01, 1.0],
            acceleration_scale=[0.01, 1.0],
            scale_resolution=0.01,
            blending="none",
            planned_trajectory_timing="timed_joint_spline",
            collision_checked=False,
            producer_heartbeat=True,
            producer_heartbeat_timeout_s=0.75,
            execution=dict(
                planner="driver_joint_spline",
                controller="follow_joint_trajectory",
                cancel="goal_uuid",
                completion="hold_and_release",
                producer_loss="hold_and_release",
            ),
            observation=dict(
                source="ros2_control.simulated_state", position="measured_joints_fk", rates=[]
            ),
            rate_basis=dict(
                source="M1 simulation motion parameters; not physical robot performance",
                units="joint rad/s or m/s; rad/s² or m/s²; Cartesian m/s and rad/s",
                joint_velocity=list(limits.velocity),
                joint_acceleration=list(limits.acceleration),
                linear_velocity=limits.linear_velocity,
                angular_velocity=limits.angular_velocity,
            ),
        )

    def prepare(self, request):
        sequence = (
            request
            if isinstance(request, CartesianSequence)
            else parse_sequence(request, max_items=1, pipelines=[PIPELINE])
        )
        if (sequence.group, sequence.base_frame, sequence.link) != ("arm", "base_link", "flange"):
            raise ValueError("M1 仿真序列需要 arm/base_link/flange")
        if list(sequence.joint_names) != m.NAMES or len(sequence.segments) != 1:
            raise ValueError("M1 仿真序列需要声明的关节顺序和一个 LIN/CIRC 目标")
        for segment in sequence.segments:
            percentage(segment.velocity_scale)
            percentage(segment.acceleration_scale)
        robot = self.robot
        with robot._lock:
            state = robot.state()
            if issue := point.review_issue(state, 0.12):
                raise RuntimeError(issue)
            identity = point.identity(state)
            model = copy.copy(robot.model)
            model.tool_transform = np.eye(4)
            model.tool_transform[:3, 3] = sequence.target_offset
            model.tcp_offset = np.asarray(sequence.target_offset)
            limits = self.limits()
        if not m.near(sequence.start_positions, state["positions"]):
            raise RuntimeError("仿真预检起点与实际关节状态不一致")
        deadline = time.monotonic() + sequence.planning_time

        def check():
            if robot.closed.is_set() or time.monotonic() >= deadline:
                raise RuntimeError("仿真预检超时或控制器正在退出")

        plan = plan_sequence(model, sequence, limits, check=check).plan
        if plan.duration > 120:
            raise ValueError("仿真路径超过 120 秒，请缩短行程")
        if point.identity(robot.state()) != identity:
            raise RuntimeError("仿真预检期间控制器或坐标改变")
        return Prepared(sequence, plan, identity, model)

    @contextmanager
    def execution(self, prepared, goal_id, check):
        robot = self.robot
        with robot._lock:
            state = robot.state()
            if robot.hardware or not state["enabled"] or point.identity(state) != prepared.identity:
                raise RuntimeError("仿真实例、使能或预检绑定已改变")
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
                if not robot.armed:
                    robot._arm()
                task = robot._submit(
                    "moveit_sequence",
                    list(sequence.start_positions),
                    prepared.plan.positions[-1].tolist(),
                    robot._generation,
                    prepared.plan,
                )
                run = SimRun(robot, task["id"], goal_id, self.evidence, prepared)
                yield run
                succeeded = run.succeeded
            finally:
                try:
                    state = robot.stop()
                    graph = state["ros2_control"]
                    if (
                        state["motion"]
                        or state["stop_unconfirmed"]
                        or not state["connected"]
                        or any(graph[k] for k in ("armed", "claimed", "stopping"))
                    ):
                        raise RuntimeError("仿真序列停止和释放未确认")
                    held = True
                finally:
                    self.evidence.finish(
                        goal_id,
                        succeeded=succeeded,
                        stop_confirmed=held,
                        final_generation=state.get("command_generation") if held else None,
                    )
                    if robot.sequence_lease.snapshot()["active"]:
                        robot.sequence_lease.release()
                    else:
                        robot.sequence_lease.take_expiration()


class SimRun:
    def __init__(self, robot, motion_id, goal_id, evidence, prepared):
        self.robot, self.motion_id, self.goal_id = robot, motion_id, goal_id
        self.evidence, self.prepared = evidence, prepared
        self.succeeded = False

    def poll(self):
        self.robot.sequence_lease.renew(30.0)
        with self.robot._lock:
            task = self.robot.motion(self.motion_id)
            state = self.robot.state()
        if task["status"] not in ("running", "succeeded"):
            raise RuntimeError(task.get("error") or "仿真 TCP 动作中断")
        if task["status"] == "succeeded" and not self.succeeded:
            pose = matrix_pose(self.prepared.model.forward(np.asarray(state["positions"])))
            goal = self.prepared.sequence.segments[0]
            distance = math.dist(pose["position"], goal.position)
            angle = (
                Rotation.from_quat(pose["orientation"]).inv() * Rotation.from_quat(goal.orientation)
            ).magnitude()
            if distance > 0.003 or angle > 0.003:
                raise RuntimeError("仿真实际终点偏离所选 TCP 目标")
            self.evidence.append(
                self.goal_id,
                dict(
                    segment=0,
                    positions=state["positions"],
                    joint_velocities=state["velocities"],
                    timestamp_ms=state["timestamp"] * 1000,
                    constrained_pose=pose,
                    source="ros2_control.simulated_state",
                    observed_rates=None,
                    endpoint_kind="exact_stop",
                    endpoint_observed=True,
                    distance_m=distance,
                    orientation_error_rad=angle,
                ),
            )
            self.succeeded = True
        return task["status"]
