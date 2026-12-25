"""Application services above a paired controller_manager; never opens robot sockets."""

import argparse
import signal
import threading
import time

from robot_application_toolkit.ros2_control import Ros2ControlTransport

from . import model as m
from .controller import Controller
from .frames import FrameModel


class Transport(Ros2ControlTransport):
    def __init__(self, namespace):
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import JointState

        super().__init__(namespace, node_name="m1_control_transport", joint_names=m.NAMES)
        self._joint_type = JointState
        self.joints = self.node.create_publisher(
            JointState,
            "joint_states",
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
        )

    def publish_state(self, state):
        super().publish_state(state)
        if state["connected"]:
            # Humble's raw broadcaster has implementation-dependent joint order.
            joint = self._joint_type(
                name=m.NAMES, position=state["positions"], velocity=state["velocities"]
            )
            joint.header.stamp = self.node.get_clock().now().to_msg()
            if state["backend"] == "sim":
                joint.effort = state["efforts"]
            self.joints.publish(joint)

    def controllers(self):
        return {
            c.name: c.state for c in self.call(self.list_client, self._List.Request()).controller
        }

    def read(self):
        sample = super().read()
        source = sample.get("driver_monotonic")
        if source is not None:
            # The manager runs on this computer. A delayed DDS frame must
            # not reset its apparent age when it is finally delivered.
            transport_age = time.monotonic() - source
            packet_age = max(transport_age, sample["feedback_age"])
            sample["feedback_packet_age"] = packet_age
            measurement_age = sample.pop("measurement_age", None)
            sample["feedback_age"] = (
                packet_age
                if measurement_age is None
                else max(packet_age, measurement_age + transport_age)
            )
            if transport_age < 0 or packet_age >= 0.2:
                sample.update(connected=False, command_ready=False)
                if "ros2_control hardware feedback is stale" not in sample["errors"]:
                    sample["errors"].append("Hardware source stamp is stale")
        return sample


def main():
    import rclpy
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.utilities import remove_ros_args
    from .ros import Interface

    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--namespace", default="/dobot")
    parser.add_argument("--backend", choices=["sim", "hardware"], default="sim")
    parser.add_argument("--host", default="192.168.1.6")
    parser.add_argument("--allow-motion", action="store_true")
    parser.add_argument("--settings-file")
    parser.add_argument("--tcp-config-json")
    args = parser.parse_args(remove_ros_args()[1:])
    model = FrameModel.from_startup(args.tcp_config_json or None)
    stopped = threading.Event()
    controller = interface = None

    def quit_handler(*_):
        if controller:
            controller.request_stop()
        stopped.set()

    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, quit_handler)
    transport = Transport(args.namespace)
    # Service callbacks may synchronously wait on hardware. Keep ROS replies,
    # action completions and feedback on the toolkit transport's own executor.
    node = rclpy.create_node("robot_interface", namespace=args.namespace, context=transport.context)
    executor = MultiThreadedExecutor(num_threads=6, context=transport.context)
    executor.add_node(node)
    try:
        transport.ready()
        if stopped.is_set():
            return
        controller = Controller(
            transport,
            model,
            backend=args.backend,
            host=args.host,
            allow_motion=args.allow_motion,
            settings_file=args.settings_file,
        )
        controller._controllers = transport.controllers()
        interface = Interface(node, controller)
        controller.start()
        print(f"M1 Pro ros2_control ready: {args.namespace} ({args.backend})", flush=True)
        next_poll = time.monotonic()
        pending = None
        while not stopped.is_set():
            executor.spin_once(timeout_sec=0.04)
            now = time.monotonic()
            if pending is not None and pending.done():
                controller._controllers = {c.name: c.state for c in pending.result().controller}
                pending = None
            if now >= next_poll and pending is None:
                pending = transport.list_client.call_async(transport._List.Request())
                next_poll = now + 0.5
            elif pending is not None and now > next_poll + 1.0:
                controller._controllers = {}
    finally:
        try:
            try:
                if interface and hasattr(interface, "sequence"):
                    interface.sequence.retire()
            finally:
                if controller:
                    controller.close()
        finally:
            executor.shutdown(timeout_sec=3.0)
            if interface:
                interface.close()
            node.destroy_node()
            transport.close()


if __name__ == "__main__":
    main()
