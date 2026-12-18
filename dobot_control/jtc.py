"""One asynchronous FollowJointTrajectory goal per firmware joint endpoint."""

from . import model as m


class JointEndpoint:
    """The action confirms the ROS reference, not the firmware transaction."""

    def __init__(self, transport, start, positions, timeout):
        from control_msgs.action import FollowJointTrajectory
        from control_msgs.msg import JointTolerance
        from rclpy.duration import Duration
        from trajectory_msgs.msg import JointTrajectoryPoint

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(m.NAMES)
        # A single t=0 point has no spline segment. A timed point would either
        # interpolate or postpone dispatch past the one-shot admission window.
        goal.trajectory.points = [JointTrajectoryPoint(positions=positions)]
        # Humble checks path tolerance even on the first t=0 sample. The
        # firmware is still at the start, not yet at the step reference.
        goal.path_tolerance = [
            JointTolerance(name=name, position=abs(b - a) + tol)
            for name, a, b, tol in zip(m.NAMES, start, positions, m.TOL)
        ]
        goal.goal_time_tolerance = Duration(seconds=timeout).to_msg()
        goal.goal_tolerance = [
            JointTolerance(name=name, position=tol, velocity=rate)
            for name, tol, rate in zip(m.NAMES, m.TOL, m.REST_SPEED)
        ]
        self.acceptance = transport.action.send_goal_async(goal)
        self.result = None

    def poll(self, task, elapsed):
        if self.result is None:
            if not self.acceptance.done():
                if elapsed > 1.2:
                    task["jtc_status"] = "unknown"
                    raise RuntimeError("JTC acceptance timeout; result unknown")
                return False
            handle = self.acceptance.result()
            if not handle.accepted:
                task["jtc_status"] = "rejected"
                raise RuntimeError("JTC rejected joint endpoint")
            task["jtc_goal_id"] = bytes(handle.goal_id.uuid).hex()
            task["jtc_status"] = "accepted"
            self.result = handle.get_result_async()
        if not self.result.done():
            return False
        reply = self.result.result()
        if reply.status != 4 or reply.result.error_code != 0:
            task["jtc_status"] = "failed"
            raise RuntimeError(reply.result.error_string or f"JTC status {reply.status}")
        task["jtc_status"] = "succeeded"
        return True
