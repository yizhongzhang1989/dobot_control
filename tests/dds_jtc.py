"""Humble JTC compatibility probes. Real controller_manager, loopback firmware only."""

import time

import pytest
import yaml
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rcl_interfaces.srv import GetParameters
from trajectory_msgs.msg import JointTrajectoryPoint

from dds_support import ROOT, firmware, manager
from dobot_control.admission import authorize_enable, authorize_target
from loopback import wait

TARGET = [0.16, 0.68, 0.11, 0.3]


@pytest.fixture
def jtc(tmp_path, paired_env, request):
    method = getattr(request, "param", "none")
    config = yaml.safe_load((ROOT / "config/ros2_controllers.yaml").read_text())
    config["/**/joint_trajectory_controller"]["ros__parameters"]["interpolation_method"] = method
    path = tmp_path / "jtc.yaml"
    path.write_text(yaml.safe_dump(config))
    with (
        firmware() as device,
        manager(tmp_path, "hardware", True, wide=True, point=True, controllers=path) as t,
    ):
        authorize_enable(t, True)
        t.set_enabled(True)
        t.select(t.trajectory_controller)
        assert t.action.wait_for_server(timeout_sec=3)
        client = t.node.create_client(
            GetParameters, t.trajectory_controller + "/get_parameters", callback_group=t.group
        )
        params = t.call(client, GetParameters.Request(names=["interpolation_method"]))
        assert params.values[0].string_value == method
        wait(lambda: t.read().get("firmware_input") == "idle")
        yield device, t


def submit(t, points, *, endpoint=TARGET):
    # Only the first intended endpoint is authorized. Never admit interpolated samples.
    authorize_target(t, endpoint, wide_axis=0, speed_j=40)
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = list(t.joint_names)
    for ms, q in points:
        goal.trajectory.points.append(
            JointTrajectoryPoint(positions=q, time_from_start=Duration(nanosec=ms * 1_000_000))
        )
    handle = t.wait(t.action.send_goal_async(goal))
    assert handle.accepted
    return handle, handle.get_result_async()


def moves(device):
    return [cmd for _, cmd in device.log if cmd.startswith(("JointMovJ(", "MovL("))]


@pytest.mark.parametrize("jtc", ["splines", "none"], indirect=True)
def test_zero_time_endpoint_can_finish_before_firmware(jtc):
    device, t = jtc
    _, result = submit(t, [(0, TARGET)])
    # The 20 Hz hardware snapshot can lag the wire and the JTC result.
    wait(lambda: device.mode == 7 and t.read()["firmware_motion"]["status"] == "running")
    # Encoders at target but controller still running: JTC has no firmware mode input.
    device.q = TARGET
    assert t.wait(result).status == GoalStatus.STATUS_SUCCEEDED
    assert device.mode == 7 and t.read()["firmware_motion"]["status"] == "running"
    device.mode = 5
    wait(lambda: t.read()["firmware_motion"]["status"] == "succeeded")
    t.hold()
    assert len(moves(device)) == 1 and "SpeedJ=40,AccJ=5" in moves(device)[0]


@pytest.mark.parametrize("with_start", [False, True])
def test_none_uses_segment_end_not_interpolated_references(jtc, with_start):
    device, t = jtc
    points = [(700, TARGET)]
    if with_start:
        points.insert(0, (0, t.read()["positions"]))
    start = time.monotonic()
    _, result = submit(t, points)
    wait(lambda: device.mode == 7)
    delay = time.monotonic() - start
    print(f"start point: {with_start}, first JointMovJ: {delay:.3f} s")
    if with_start:
        assert delay < 0.6
    else:
        assert delay >= 0.7
    device.q = TARGET
    device.mode = 5
    assert t.wait(result).status == GoalStatus.STATUS_SUCCEEDED
    wait(lambda: t.read()["firmware_motion"]["status"] == "succeeded")
    t.hold()
    assert len(moves(device)) == 1


def test_none_large_step_violates_path_tolerance(jtc):
    device, t = jtc
    far = [0.45, *TARGET[1:]]
    _, result = submit(t, [(0, t.read()["positions"]), (700, far)], endpoint=far)
    reply = t.wait(result)
    assert reply.result.error_code == FollowJointTrajectory.Result.PATH_TOLERANCE_VIOLATED
    t.hold()
    assert not moves(device)


def wait_command_fault(t):
    wait(lambda: any("no matching one-shot authorization" in e for e in t.read()["errors"]))
    wait(lambda: not t.read()["ros2_control"]["armed"])
    assert not t.read()["command_ready"]


@pytest.mark.parametrize("jtc", ["splines"], indirect=True)
def test_timed_spline_rejected_before_first_move(jtc):
    device, t = jtc
    _, result = submit(t, [(700, TARGET)])
    wait_command_fault(t)
    assert t.wait(result).status == GoalStatus.STATUS_ABORTED
    assert not moves(device)


def test_none_advances_without_waiting_for_firmware(jtc):
    device, t = jtc
    points = [(0, t.read()["positions"]), (350, TARGET), (700, [0.14, 0.66, 0.108, 0.28])]
    _, result = submit(t, points)
    wait(lambda: device.mode == 7)
    wait_command_fault(t)
    assert t.wait(result).status == GoalStatus.STATUS_ABORTED
    assert len(moves(device)) == 1


@pytest.mark.parametrize("stop", ["cancel", "hold"])
def test_action_cancel_vs_hardware_stop(jtc, stop):
    device, t = jtc
    handle, result = submit(t, [(0, TARGET)])
    wait(lambda: device.mode == 7 and t.read()["firmware_motion"].get("acknowledged"))
    if stop == "cancel":
        assert t.wait(handle.cancel_goal_async()).goals_canceling
        assert t.wait(result).status == GoalStatus.STATUS_CANCELED
        # JTC's hold reference differs from the authorized target. The driver
        # stops on a command fault; this is not a normal cancellation.
        wait_command_fault(t)
    else:
        t.hold()
        assert t.wait(result).status == GoalStatus.STATUS_ABORTED
        wait(lambda: not t.read()["ros2_control"]["armed"])
        assert not t.read()["errors"] and not t.read()["recovery_required"]
    wait(lambda: device.mode == 5)
    assert len(moves(device)) == 1
    assert sum(cmd == "ResetRobot()" for _, cmd in device.log) == 1


@pytest.mark.parametrize("wide_dashboard", [True], indirect=True)
def test_reviewed_jtc_endpoint_uses_firmware_deadline_and_settling(wide_dashboard):
    device, robot, web = wide_dashboard
    robot.enable()
    try:
        q = [-0.65, 0.8, 0.17, -0.7]
        for bad in (False, 0, 101, 1.5):
            with pytest.raises(RuntimeError):
                robot.preview_point(positions=q, speed_j=7, acc_j=bad)
        review = robot.preview_point(positions=q, speed_j=7, acc_j=23)
        assert review["acc_j"] == 23
        review["acc_j"] = 99  # client-side changes cannot override an approved target
        receipt = robot.submit_point(review)
        assert receipt["status"] == "accepted", receipt
        motion_id = receipt["motion"]["id"]
        wait(lambda: device.mode == 7)
        wait(lambda: web.state()["controllers"].get("joint_trajectory_controller") == "active")
        assert "SpeedJ=7,AccJ=23," in moves(device)[0]
        time.sleep(3.2)  # exceed the default three-second JTC goal timeout
        assert robot.motion(motion_id)["status"] == "running"
        device.q = q
        wait(lambda: robot.motion(motion_id).get("jtc_status") == "succeeded")
        assert web.motion(motion_id)["status"] == "running"
        device.mode = 5
        wait(lambda: robot.motion(motion_id)["status"] == "succeeded")
        assert len(moves(device)) == 1
    finally:
        robot.stop()
        robot.disable()


@pytest.mark.parametrize("wide_dashboard", [True], indirect=True)
def test_public_action_waits_for_idle_and_cancels_through_stop(wide_dashboard):
    from rclpy.action import ActionClient

    device, robot, web = wide_dashboard
    action = ActionClient(
        robot._node, FollowJointTrajectory, robot.namespace + "/follow_joint_trajectory"
    )

    def resolve(future):
        wait(future.done)
        return future.result()

    def send(q, ms=0):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ["joint4", "joint3", "joint2", "joint1"]
        goal.trajectory.points = [
            JointTrajectoryPoint(
                positions=q[::-1], time_from_start=Duration(nanosec=ms * 1_000_000)
            )
        ]
        return resolve(action.send_goal_async(goal))

    try:
        assert action.wait_for_server(timeout_sec=3)
        assert not send(TARGET).accepted
        robot.enable()
        assert not send(TARGET, 100).accepted
        assert not moves(device)
        handle = send(TARGET)
        assert handle.accepted
        result = handle.get_result_async()
        wait(lambda: device.mode == 7)
        assert web.state()["motion"]["positions"] == pytest.approx(TARGET)
        device.q = TARGET
        wait(lambda: (robot.query_state()["motion"] or {}).get("jtc_status") == "succeeded")
        assert not result.done()
        device.mode = 5
        assert resolve(result).status == GoalStatus.STATUS_SUCCEEDED
        handle = send([0.5, 0.8, 0.15, -1.0])
        wait(lambda: device.mode == 7)
        assert resolve(handle.cancel_goal_async()).goals_canceling
        assert resolve(handle.get_result_async()).status == GoalStatus.STATUS_CANCELED
        assert len(moves(device)) == 2 and device.mode == 5
        assert sum(cmd == "ResetRobot()" for _, cmd in device.log) == 1
        s = robot.query_state()
        assert not s["errors"] and not s["recovery_required"] and not s["command_ready"]
    finally:
        action.destroy()
        robot.disable()


@pytest.mark.parametrize("wide_dashboard", [True], indirect=True)
def test_jtc_success_cannot_mask_bad_firmware_reply(wide_dashboard):
    device, robot, _ = wide_dashboard
    device.motion_delay = 0.30
    device.echo_bad = True
    robot.enable()
    review = robot.preview_point(positions=TARGET, speed_j=12, acc_j=14)
    receipt = robot.submit_point(review)
    wait(lambda: device.mode == 7)
    device.q = TARGET
    device.mode = 5
    result = robot.wait_result(receipt, timeout=4)
    assert result["motion"]["jtc_status"] == "succeeded"
    assert result["status"] == "aborted"
    assert len(moves(device)) == 1
    assert not robot.query_state()["command_ready"]
    device.echo_bad = False
    robot.stop()
    robot.disable()
