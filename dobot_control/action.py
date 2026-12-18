"""Public trajectory action: simulated paths or one measured firmware joint move."""

import time

from control_msgs.action import FollowJointTrajectory as Follow
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from .model import NAMES, checked


class Trajectory:
    def __init__(self, node):
        self.node = node
        self.robot = node.robot
        self.server = ActionServer(
            node.node,
            Follow,
            "follow_joint_trajectory",
            self.execute,
            callback_group=ReentrantCallbackGroup(),
            goal_callback=self.accept,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
        )

    def accept(self, request):
        trajectory = request.trajectory
        stamp = trajectory.header.stamp
        tolerance = request.goal_time_tolerance
        if (
            stamp.sec
            or stamp.nanosec
            or tolerance.sec
            or tolerance.nanosec
            or request.path_tolerance
            or request.goal_tolerance
            or request.multi_dof_trajectory.points
            or request.multi_dof_trajectory.joint_names
            or request.component_path_tolerance
            or request.component_goal_tolerance
            or sorted(trajectory.joint_names) != NAMES
            or not trajectory.points
            or any(p.velocities or p.accelerations or p.effort for p in trajectory.points)
        ):
            return GoalResponse.REJECT
        with self.robot._lock:
            try:
                self.robot._ready()
                if self.robot.hardware:
                    p = trajectory.points[0]
                    if (
                        len(trajectory.points) != 1
                        or p.time_from_start.sec
                        or p.time_from_start.nanosec
                        or len(p.positions) != len(NAMES)
                    ):
                        return GoalResponse.REJECT
                    checked([p.positions[trajectory.joint_names.index(n)] for n in NAMES])
            except (ValueError, RuntimeError):
                return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def execute(self, handle):
        trajectory = handle.request.trajectory
        names = list(trajectory.joint_names)
        result = Follow.Result()
        try:
            if self.robot.hardware:
                # Never let a public action bypass the endpoint review or report
                # the inner controller's success as firmware completion.
                with self.robot._lock:
                    if handle.is_cancel_requested:
                        handle.canceled()
                        return result
                    q = [trajectory.points[0].positions[names.index(n)] for n in NAMES]
                    review = self.robot._preview_point(positions=q, speed_j=10)
                    task = self.robot.movej(point_id=review["plan_id"])
            else:
                points = [
                    dict(
                        positions=list(p.positions),
                        time_from_start=p.time_from_start.sec + p.time_from_start.nanosec * 1e-9,
                    )
                    for p in trajectory.points
                ]
                task = self.robot.trajectory(points, names)
            while True:
                with self.robot._lock:
                    motion = self.robot.motion(task["id"])
                    status = motion["status"]
                    if status != "running":
                        break
                    if handle.is_cancel_requested:
                        self.robot.stop()
                        handle.canceled()
                        return result
                    state = self.robot.state()
                if state["connected"] and len(state["positions"]) == len(NAMES):
                    feedback = Follow.Feedback(joint_names=names)
                    feedback.header.stamp = self.node.node.get_clock().now().to_msg()
                    feedback.actual.positions = [state["positions"][NAMES.index(n)] for n in names]
                    handle.publish_feedback(feedback)
                time.sleep(0.02)
            if status == "succeeded":
                handle.succeed()
            else:
                handle.abort()
                result.error_code = Follow.Result.GOAL_TOLERANCE_VIOLATED
                result.error_string = motion["error"] or status
        except (RuntimeError, ValueError) as exc:
            handle.abort()
            result.error_code = Follow.Result.INVALID_GOAL
            result.error_string = str(exc)
        return result
