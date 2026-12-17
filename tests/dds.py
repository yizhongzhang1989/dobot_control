"""Run explicitly against an installed ROS package. Always launches simulation."""

import os
import signal
import socket
import subprocess
import time
import uuid

import pytest


def test_installed_controller(tmp_path):
    assert os.getenv("ROBOT_TEST_ROS") == "1" and os.getenv("ROS_LOCALHOST_ONLY") == "1"
    assert os.environ["ROS_DOMAIN_ID"] not in ("0", "42")
    import rclpy
    from rclpy.action import ActionClient
    from control_msgs.action import FollowJointTrajectory as Follow
    from trajectory_msgs.msg import JointTrajectoryPoint
    from std_srvs.srv import SetBool
    from sensor_msgs.msg import JointState
    from geometry_msgs.msg import PoseStamped
    from rclpy.qos import qos_profile_sensor_data
    from robot_application_toolkit.ros_state import RosRobotClient
    from robot_application_toolkit.check import validate_snapshot
    from robot_application_toolkit.client import RobotClient

    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
    ns = "/dobot_test_" + uuid.uuid4().hex[:10]
    process = subprocess.Popen(
        [
            "ros2",
            "launch",
            "dobot_control",
            "control.launch.py",
            f"namespace:={ns}",
            f"dashboard_port:={port}",
        ],
        start_new_session=True,
        env=dict(os.environ, XDG_STATE_HOME=str(tmp_path)),
    )
    rclpy.init()
    node = rclpy.create_node("test_m1", namespace=ns)

    def wait(future):
        rclpy.spin_until_future_complete(node, future, timeout_sec=4.0)
        assert future.done()
        return future.result()

    try:
        with RosRobotClient(ns, timeout=5.0) as client:
            info = client.info()
            assert info["backend"] == "sim" and info["control_framework"] == "ros2_control"
            assert info["parameters_node"] == ns + "/robot_interface"
            assert client.query_state()["controllers"] == {
                "joint_state_broadcaster": "active",
                "forward_position_controller": "inactive",
                "joint_trajectory_controller": "inactive",
            }
            assert not validate_snapshot(info, client.query_state())
            assert not client.state()["enabled"]
            from dobot_control.trial import trial

            assert trial(client, "sim", False)["execute"] is False
            report = trial(client, "sim", True)
            assert report["measured"] == [report["target"], report["start"]]
            assert report["after_disable"] == report["start"]
            assert report["return_error_si"] == report["disable_shift_si"] == [0.0] * 4
            web = RobotClient(f"http://127.0.0.1:{port}")
            assert web.enable()["command_ready"]
            assert client.query_state()["command_ready"]
            assert (
                client.wait(client.movej([0.01, 0.8, 0.12, 0.0], duration=0.2))["status"]
                == "succeeded"
            )
            client.disable()
            exercise_web_transport(web, client, port)
            messages = {}
            for topic, cls in [("joint_states", JointState), ("tcp_pose", PoseStamped)]:
                node.create_subscription(
                    cls,
                    topic,
                    lambda msg, key=topic: messages.update({key: msg}),
                    qos_profile_sensor_data,
                )
            switch = node.create_client(SetBool, "enable")
            assert switch.wait_for_service(timeout_sec=2.0)
            assert wait(switch.call_async(SetBool.Request(data=True))).success
            exercise_teleop(ns, node, client)
            action = ActionClient(node, Follow, "follow_joint_trajectory")
            assert action.wait_for_server(timeout_sec=2.0)
            goal = Follow.Goal()
            goal.trajectory.joint_names = info["joint_names"]
            point = JointTrajectoryPoint(positions=[0.25, 0.8, 0.12, 0.0])
            point.time_from_start.sec = 2
            goal.trajectory.points = [point]
            handle = wait(action.send_goal_async(goal))
            assert handle.accepted
            deadline = time.monotonic() + 2.0
            while time.monotonic() < deadline and (
                len(messages) < 2 or not client.state()["motion"]
            ):
                rclpy.spin_once(node, timeout_sec=0.02)
            assert messages["joint_states"].name == info["joint_names"]
            assert messages["tcp_pose"].header.frame_id == ns.strip("/") + "/base_link"
            assert wait(handle.cancel_goal_async()).goals_canceling
            assert wait(handle.get_result_async()).status == 5
            assert not client.query_state()["command_ready"]
            assert wait(switch.call_async(SetBool.Request(data=False))).success
            deadline = time.monotonic() + 1.0
            while web.state()["enabled"] and time.monotonic() < deadline:
                time.sleep(0.02)
            assert not web.state()["enabled"]
            if os.environ.get("ROBOT_TEST_BROWSER") == "1":
                from browser_ui import exercise_browser

                exercise_browser(port, client)
    finally:
        node.destroy_node()
        rclpy.shutdown()
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
        assert process.wait(timeout=8) == 0


def exercise_teleop(ns, node, client):
    from robot_application_toolkit.teleop_node import SpaceMouseTeleop
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.parameter import Parameter
    from sensor_msgs.msg import Joy

    executor = SingleThreadedExecutor()
    teleop = SpaceMouseTeleop(
        namespace=ns,
        parameter_overrides=[
            Parameter("require_deadman", value=True),
            Parameter("input_topic", value=ns + "/joy"),
        ],
    )
    executor.add_node(teleop)
    publisher = node.create_publisher(Joy, "joy", 1)

    def spin(seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.005)

    def send(held):
        msg = Joy(axes=[0.0, 0.0, 0.0, 0.0, 0.0, 0.5], buttons=[int(held)])
        msg.header.stamp = node.get_clock().now().to_msg()
        publisher.publish(msg)
        spin(0.03)

    try:
        spin(0.35)
        before = client.query_state()["positions"]
        send(False)
        for _ in range(8):
            send(True)
        moving = client.query_state()
        assert moving["mode"] == "servo_twist"
        assert moving["positions"][3] > before[3] + 0.001
        assert moving["positions"][:3] == pytest.approx(before[:3])
        spin(0.55)
        stopped = client.query_state()
        assert stopped["mode"] == "idle"
        for _ in range(5):
            send(True)
        assert client.query_state()["positions"] == stopped["positions"]
        send(False)
        send(True)
        assert client.query_state()["mode"] == "servo_twist"
        send(False)
        spin(0.35)
        assert client.query_state()["mode"] == "idle"
    finally:
        executor.shutdown()
        teleop.destroy_node()
        node.destroy_publisher(publisher)


def exercise_web_transport(web, client, port):
    import asyncio
    import aiohttp
    import copy

    async def stream():
        async with aiohttp.ClientSession() as session:
            async with session.ws_connect(f"http://127.0.0.1:{port}/ws/state") as ws:
                state = await ws.receive_json(timeout=1.0)
                assert state["instance_id"] == client.info()["instance_id"]
            async with session.ws_connect(
                f"http://127.0.0.1:{port}/ws/control",
            ) as ws:
                await ws.send_json({"type": "joints", "positions": [1]})
                assert not (await ws.receive_json(timeout=1))["accepted"]
                await ws.send_json(
                    {
                        "type": "twist",
                        "linear": [0.0, 0.0, 0.006],
                        "angular": [0.0, 0.0, 0.0],
                        "frame": "base_link",
                    }
                )
                assert (await ws.receive_json(timeout=1))["streaming"]

    try:
        web.enable()
        start = client.query_state()["tcp_pose"]
        via = copy.deepcopy(start)
        via["position"][0] += 0.001
        via["position"][1] += 0.001
        end = copy.deepcopy(start)
        end["position"][0] += 0.002
        assert web.wait(web.movec(via, end, duration=0.75))["status"] == "succeeded"
        actual = client.query_state()
        assert actual["tcp_pose"]["position"] == pytest.approx(end["position"], abs=0.0001)
        assert web.wait(web.movel(start, duration=0.6))["status"] == "succeeded"
        task = web.trajectory(
            [{"positions": [0.0, 0.12, 0.8, 0.02], "time_from_start": 0.4}],
            list(reversed(actual["joint_names"])),
        )
        assert web.wait(task)["status"] == "succeeded"
        assert client.query_state()["positions"] == pytest.approx(
            [0.02, 0.8, 0.12, 0.0], abs=0.0001
        )
        asyncio.run(stream())
        time.sleep(0.4)
        held = client.query_state()
        assert not held["streaming"] and held["positions"][2] > 0.1201
        web.stop()
    finally:
        web.disable()
