"""The v1 compatibility endpoints feed the very same ros2_control application."""

from rclpy.callback_groups import ReentrantCallbackGroup
from std_srvs.srv import SetBool, Trigger
from robot_application_toolkit.ros_control import RosControlServer


class Interface:
    def __init__(self, node, robot):
        self.robot = robot
        self.node = node
        group = ReentrantCallbackGroup()
        self.rpc = RosControlServer(node, robot, callback_group=group)
        node.create_service(Trigger, "stop", self.stop, callback_group=group)
        node.create_service(SetBool, "enable", self.enable, callback_group=group)
        if not robot.hardware or robot.point_allowed:
            from .action import Trajectory

            self.action = Trajectory(self)
        if (
            robot._curves_supported
            or (robot.point_allowed and robot.linear_acceleration)
            or not robot.hardware
        ):
            from robot_application_toolkit.moveit_process import ProcessSequenceServer
            from .moveit_sequence import NativeSequenceProvider
            from .sim_sequence import SimSequenceProvider
            from .line_path import PULSE_TIMEOUT

            provider = (
                NativeSequenceProvider(robot) if robot.hardware else SimSequenceProvider(robot)
            )
            self.sequence = ProcessSequenceServer(node, provider, heartbeat_timeout=PULSE_TIMEOUT)
            robot.sequence_provider = provider
            robot.sequence_profile = provider.profile()

    def close(self):
        if hasattr(self, "sequence"):
            self.sequence.close()
        self.rpc.close()
        if hasattr(self, "action"):
            self.action.server.destroy()

    def stop(self, request, response):
        try:
            self.robot.stop()
            response.success = True
            response.message = "held; explicit enable required"
        except RuntimeError as exc:
            response.message = str(exc)
        return response

    def enable(self, request, response):
        # Hardware uses the same pinned transaction service as the Dashboard.
        if self.robot.hardware:
            response.message = "use /control on a writable hardware instance"
            return response
        try:
            if request.data:
                self.robot.enable()
            else:
                self.robot.disable()
            response.success = True
        except (ValueError, RuntimeError) as exc:
            response.message = str(exc)
        return response
