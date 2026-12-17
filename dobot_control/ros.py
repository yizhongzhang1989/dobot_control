"""The v1 compatibility endpoints feed the very same ros2_control application."""

from geometry_msgs.msg import PoseStamped, TwistStamped
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.callback_groups import ReentrantCallbackGroup
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool, Trigger
from robot_application_toolkit.ros_control import RosControlServer

from .model import NAMES


def xyz(v):
    return [v.x, v.y, v.z]


class Interface:
    def __init__(self, node, robot):
        self.robot = robot
        self.node = node
        group = ReentrantCallbackGroup()
        self.rpc = RosControlServer(node, robot, callback_group=group)
        node.create_service(Trigger, "stop", self.stop, callback_group=group)
        node.create_service(SetBool, "enable", self.enable, callback_group=group)
        if not robot.hardware:
            from .action import Trajectory

            self.action = Trajectory(self)
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
            for name, msg in (
                ("servo_joints", JointState),
                ("servo_pose", PoseStamped),
                ("servo_twist", TwistStamped),
            ):
                self.node.create_subscription(msg, name, self.stream, qos)

    def close(self):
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

    def stream(self, msg):
        age = self.node.get_clock().now().nanoseconds - (
            msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        )
        if not (msg.header.stamp.sec or msg.header.stamp.nanosec) or not 0 <= age <= 150_000_000:
            return
        try:
            if isinstance(msg, JointState):
                if (
                    sorted(msg.name) != NAMES
                    or len(msg.position) != 4
                    or msg.velocity
                    or msg.effort
                ):
                    raise ValueError("expected all four named positions")
                self.robot.servo_joints([msg.position[msg.name.index(n)] for n in NAMES])
            elif isinstance(msg, PoseStamped):
                if msg.header.frame_id not in ("base", "base_link"):
                    raise ValueError("expected base_link")
                p = msg.pose
                self.robot.servo_pose(
                    dict(
                        position=xyz(p.position),
                        orientation=xyz(p.orientation) + [p.orientation.w],
                    )
                )
            else:
                self.robot.servo_twist(
                    xyz(msg.twist.linear), xyz(msg.twist.angular), msg.header.frame_id
                )
        except (RuntimeError, ValueError) as exc:
            self.node.get_logger().warning(str(exc), throttle_duration_sec=2.0)
