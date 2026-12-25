"""MoveIt action -> real ROS controller -> localhost native firmware double."""

import json
import os
import time
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack

import pytest

pytest.importorskip("moveit_msgs.action")

from action_msgs.msg import GoalStatus
from moveit_msgs.msg import MoveItErrorCodes
from robot_application_toolkit.motion_sequence import CartesianSegment, CartesianSequence
from robot_application_toolkit.moveit_client import MoveItSequenceClient

from dobot_control import model as m
from curve_device import CurveDevice
import dds_support
from loopback import wait
from test_curved import path

pytestmark = pytest.mark.skipif(os.getenv("ROBOT_TEST_ROS") != "1", reason="isolated DDS only")


@pytest.mark.parametrize("previous_run", [False, True])
def test_long_feature_planning_keeps_state_and_cancellation_live(
    tmp_path, monkeypatch, paired_env, previous_run
):
    from robot_calibration_ros.tcp_verification.ros_sequence import compile_sequence
    from robot_calibration_ros.tcp_verification.rounded import rounded_route
    from robot_calibration_ros.tcp_verification.sequence_state import tool_pose

    with dds_support.curve_firmware_process() as device, ExitStack() as lifetime:
        try:
            device.q = m.ik(m.pose(0.28, 0.22, 0.115, 0.75), [1, -1, 0.115, 0.5])
            device.duration = 1.0
            with dds_support.manager(
                tmp_path, "hardware", True, app=True, wide=True, point=True
            ) as robot:
                robot.enable()
                client = sequence_client(lifetime, robot)
                assert client.ready(3)
                state = robot.query_state()
                profile = robot.info()["moveit_sequence"]
                tool = dict(position=[0.0, 0.0, -0.134], orientation=[0.0, 0.0, 0.0, 1.0])
                mount, pose = tool_pose(state, tool, profile)
                xyz = [
                    [0.195 + x * 0.01, -0.11 + y * 0.02, -0.03] for y in range(8) for x in range(17)
                ]
                board = dict(
                    reference=dict(xyz=xyz),
                    targets=[dict(index=i, point_m=p) for i, p in enumerate(xyz)],
                    visit_speeds=dict.fromkeys(("traverse", "approach", "lift", "return"), 30),
                    visit_accelerations=dict.fromkeys(
                        ("traverse", "approach", "lift", "return"), 30
                    ),
                    point_distance_mm=0.0,
                )
                compiled = compile_sequence(
                    profile,
                    m.NAMES,
                    state["positions"],
                    mount,
                    tool,
                    rounded_route(board, pose["position"], pose["orientation"]),
                )
                assert len(compiled.request.segments) > 600
                if previous_run:
                    # Finish a real synthetic feature route, retaining the full
                    # native observation window before the next long preview.
                    warm = compile_sequence(
                        profile,
                        m.NAMES,
                        state["positions"],
                        mount,
                        tool,
                        rounded_route(
                            dict(board, targets=board["targets"][:16]),
                            pose["position"],
                            pose["orientation"],
                        ),
                    )
                    device.duration = 0.3
                    receipt = client.execute(warm.request.message())
                    try:
                        assert receipt.wait(60).status == GoalStatus.STATUS_SUCCEEDED
                        assert robot.motion(receipt.id)["stop_confirmed"]
                        assert len(device.finished) == len(warm.request.segments)
                    except BaseException:
                        receipt.cancel()
                        receipt.wait(10)
                        raise
                    device.started = []
                    device.duration = 1.0
                with ThreadPoolExecutor(max_workers=1) as pool:
                    future = pool.submit(client.preview, compiled.request.message())
                    while not future.done():
                        assert robot.state()["connected"]  # Enforces existing 200 ms freshness.
                        time.sleep(0.02)
                    assert future.result().error_code.val == MoveItErrorCodes.SUCCESS
                receipt = client.execute(compiled.request.message())
                deadline = time.monotonic() + 10
                while not device.started and time.monotonic() < deadline:
                    receipt.heartbeat()
                    assert robot.state()["connected"]
                    time.sleep(0.02)
                assert device.started
                receipt.cancel()
                assert receipt.wait(5).status == GoalStatus.STATUS_CANCELED
                assert robot.motion(receipt.id)["stop_confirmed"]
        finally:
            lifetime.close()


def sequence_client(lifetime, robot):
    from robot_application_toolkit.ros_state import RosRobotClient

    # Own the action node beyond the controller_manager's shutdown. Destroying
    # DDS action resources can hold this process's GIL, starving its Python
    # firmware double. The real device is a separate process; reproduce that
    # lifetime boundary rather than relaxing any feedback watchdog.
    observer = lifetime.enter_context(RosRobotClient(namespace=robot.namespace))
    client = MoveItSequenceClient(
        observer._node,
        planning_service=robot.namespace + "/plan_sequence_path",
        sequence_action=robot.namespace + "/sequence_move_group",
    )
    lifetime.callback(client.close)
    return client


def request(start, rows):
    segments = []
    for row in rows:
        pose = m.fk(row["positions"])
        segments.append(
            CartesianSegment(
                tuple(pose["position"]),
                tuple(pose["orientation"]),
                row["speed"] / 100,
                row["acceleration"] / 100,
                via=tuple(m.fk(row["via"])["position"]) if "via" in row else None,
                blend_radius=0.001 if row["cp"] else 0.0,
            )
        )
    return CartesianSequence(
        "arm",
        "base_link",
        "flange",
        tuple(m.NAMES),
        tuple(start),
        tuple(segments),
        pipeline="dobot_native",
    ).message()


@pytest.mark.parametrize("finish", ["complete", "cancel", "heartbeat"])
def test_standard_single_tcp_uses_one_native_command_and_releases(
    tmp_path, monkeypatch, paired_env, finish
):
    monkeypatch.setattr(dds_support, "Device", CurveDevice)
    with dds_support.firmware() as device, ExitStack() as lifetime:
        try:
            start, _ = path()
            device.q = start
            device.duration = 0.3 if finish == "complete" else 2.0
            with dds_support.manager(
                tmp_path, "hardware", True, app=True, wide=True, point=True
            ) as robot:
                robot.enable()
                client = sequence_client(lifetime, robot)
                assert client.ready(3)
                for number in range(2 if finish == "complete" else 1):
                    # Reacquisition needs distinct stationary feedback after
                    # release, just like the dashboard's motion-ready gate.
                    wait(
                        lambda: robot.query_state().get("attach_pending")
                        or robot.query_state()["ros2_control"]["armed"]
                    )
                    state = robot.query_state()
                    q = state["positions"]
                    goal = list(q)
                    goal[2] += 0.005 if number == 0 else -0.005
                    goal[3] += 0.03 if number == 0 else -0.03
                    message = request(q, [dict(positions=goal, speed=100, acceleration=100, cp=0)])
                    before = len(device.started)
                    preview = client.preview(message)
                    assert preview.error_code.val == MoveItErrorCodes.SUCCESS
                    assert len(message.items) == 1 and len(device.started) == before
                    receipt = client.execute(message)
                    if finish != "complete":
                        wait(lambda: len(device.started) > before, 5)
                        if finish == "cancel":
                            receipt.cancel()
                        else:
                            time.sleep(1.0)
                    result = receipt.wait(8)
                    assert len(device.started) == before + 1, receipt.failure_reason(result)
                    evidence = robot.motion(receipt.id)
                    assert evidence["stop_confirmed"]
                    if finish == "complete":
                        assert result.status == GoalStatus.STATUS_SUCCEEDED
                        assert result.result.response.error_code.val == MoveItErrorCodes.SUCCESS
                        assert len(evidence["completed"]) == 1
                        record = evidence["completed"][0]
                        assert record["endpoint_observed"] and record["source"] == "30004"
                        assert m.near(record["positions"], goal)
                        sent = [c for _, c in device.log if c.startswith("MovL(")]
                        assert "SpeedL=100,AccL=100" in sent[-1]
                    else:
                        expected = (
                            GoalStatus.STATUS_CANCELED
                            if finish == "cancel"
                            else GoalStatus.STATUS_ABORTED
                        )
                        assert result.status == expected
                        if finish == "heartbeat":
                            assert "heartbeat" in receipt.failure_reason(result).lower()
                    state = robot.query_state()
                    assert not state["motion"] and not state["stop_unconfirmed"]
                    assert not any(
                        state["ros2_control"][k] for k in ("armed", "claimed", "stopping")
                    )
        finally:
            device.close()


@pytest.mark.parametrize("finish", ["complete", "reattach", "cancel", "heartbeat", "external-stop"])
def test_standard_sequence_executes_native_rates_and_confirms_hold(
    tmp_path, monkeypatch, paired_env, finish
):
    monkeypatch.setattr(dds_support, "Device", CurveDevice)
    with dds_support.firmware() as device, ExitStack() as lifetime:
        try:
            start, rows = path()
            for row, rates in zip(rows, [(50, 30), (60, 35), (100, 100)]):
                row.update(speed=rates[0], acceleration=rates[1])
            device.q = start
            completed = finish in ("complete", "reattach")
            device.duration = 0.2 if completed else 1.0
            with dds_support.manager(
                tmp_path, "hardware", True, app=True, wide=True, point=True
            ) as robot:
                robot.enable()
                if finish == "reattach":
                    robot.stop()
                    wait(lambda: robot.query_state().get("attach_pending"))
                    device.dashboard_delay = 0.08  # Real queries can cumulatively exceed 200 ms.
                info = robot.info()
                assert info["moveit_sequence"]["pipeline"] == "dobot_native"
                assert info["moveit_sequence"]["planned_trajectory_timing"] == "untimed_geometry"
                client = sequence_client(lifetime, robot)
                assert client.ready(3)
                preview = client.preview(request(start, rows))
                assert preview.error_code.val == MoveItErrorCodes.SUCCESS
                assert preview.planned_trajectories[0].joint_trajectory.joint_names == m.NAMES
                assert not device.started
                receipt = client.execute(request(start, rows))
                with pytest.raises(TimeoutError):
                    receipt.wait(0.05)
                if finish == "reattach":
                    deadline = time.monotonic() + 5
                    while not device.started and time.monotonic() < deadline:
                        receipt.heartbeat()
                        observed = robot.state()
                        assert observed["connected"] and not observed["errors"]
                        time.sleep(0.02)
                wait(lambda: device.started)
                with pytest.raises(RuntimeError, match="exclusive"):
                    robot.movej(start)
                if finish == "cancel":
                    receipt.cancel()
                elif finish == "external-stop":
                    robot.stop()
                elif finish == "heartbeat":
                    # No wait()/heartbeat call: the action server must retire
                    # the original producer and clear the queued native path.
                    time.sleep(1.8)
                result = receipt.wait(5)
                if completed:
                    assert result.status == GoalStatus.STATUS_SUCCEEDED
                    assert result.result.response.error_code.val == MoveItErrorCodes.SUCCESS
                    commands = [c for _, c in device.log if c.startswith(("MovL(", "Arc("))]
                    assert len(commands) == len(device.finished) == 3
                    for command, row in zip(commands, rows):
                        assert (
                            f"SpeedL={row['speed']},AccL={row['acceleration']},CP={row['cp']}"
                            in command
                        )
                    state = robot.query_state()
                    actual = robot.motion(state["last_motion"]["id"])["completed"]
                    assert len(actual) == 3 and actual[-1]["endpoint_observed"]
                    assert all(r["measured_speeds"]["samples"] > 0 for r in actual)
                else:
                    expected = (
                        GoalStatus.STATUS_CANCELED
                        if finish == "cancel"
                        else GoalStatus.STATUS_ABORTED
                    )
                    assert result.status == expected
                    before = list(device.started)
                    time.sleep(0.1)
                    assert device.started == before and not device.queue
                evidence = robot.motion(receipt.id)
                assert evidence["id"] == receipt.id and evidence["stop_confirmed"]
                assert evidence["status"] == ("succeeded" if completed else "aborted")
                if completed:
                    assert len(evidence["completed"]) == 3
                    last = evidence["completed"][-1]
                    assert last["source"] == "30004" and last["constrained_pose"]
                    assert m.near(last["positions"], rows[-1]["positions"])
                final = robot.query_state()
                assert final["enabled"] and not final["stop_unconfirmed"]
                assert not any(final["ros2_control"][k] for k in ("armed", "claimed", "stopping"))
                # Internal action ownership is gone; the normal shared ROS
                # control entry remains usable after action cleanup.
                robot.enable()
                robot.stop()
        finally:
            device.close()


@pytest.mark.parametrize("invalid", ["disabled", "start", "scale", "orientation"])
def test_invalid_standard_goal_never_powers_or_moves(tmp_path, monkeypatch, paired_env, invalid):
    monkeypatch.setattr(dds_support, "Device", CurveDevice)
    with dds_support.firmware() as device, ExitStack() as lifetime:
        try:
            start, rows = path()
            device.q = start
            with dds_support.manager(
                tmp_path, "hardware", True, app=True, wide=True, point=True
            ) as robot:
                if invalid != "disabled":
                    robot.enable()
                before = list(device.log)
                message = request(start, rows)
                if invalid == "start":
                    message.items[0].req.start_state.joint_state.position[2] += 0.002
                elif invalid == "scale":
                    message.items[0].req.max_velocity_scaling_factor = 0.105
                elif invalid == "orientation":
                    q = (
                        message.items[0]
                        .req.goal_constraints[0]
                        .orientation_constraints[0]
                        .orientation
                    )
                    q.x, q.y, q.z, q.w = 0.5, -0.5, 0.5, 0.5
                client = sequence_client(lifetime, robot)
                assert client.ready(3)
                result = client.execute(message).wait(5)
                assert result.status == GoalStatus.STATUS_ABORTED
                assert not device.started
                writes = [
                    c
                    for _, c in device.log[len(before) :]
                    if c.startswith(("EnableRobot", "MovL", "Arc"))
                ]
                assert not writes
                if invalid == "disabled":
                    assert not robot.query_state()["enabled"]
                # A rejected goal never acquires/releases the controller that
                # this test enabled. Retire that test-owned session explicitly
                # before concurrent launch-process shutdown.
                robot.stop()
        finally:
            device.close()


@pytest.mark.parametrize("finish", ["complete", "camera-loss"])
@pytest.mark.parametrize("path_mode", ["straight", "rounded"])
def test_generic_feature_executor_over_standard_action(
    tmp_path, monkeypatch, paired_env, finish, path_mode
):
    """Synthetic images/board and localhost firmware; never a hardware acceptance."""
    from types import SimpleNamespace

    import numpy as np
    from robot_calibration_ros.tcp_verification.geometry import cartesian_route
    from robot_calibration_ros.tcp_verification.ros_sequence import compile_sequence
    from robot_calibration_ros.tcp_verification.sequence_run import SequenceRun
    from robot_calibration_ros.tcp_verification.sequence_state import identity, tool_pose
    from robot_calibration_ros.tcp_verification.rounded import rounded_route

    class Camera:
        sequence = 0

        def read(self, **kwargs):
            if finish == "camera-loss" and device.started:
                raise RuntimeError("synthetic camera disconnected")
            self.sequence += 1
            return SimpleNamespace(
                sequence=self.sequence,
                image=np.zeros((8, 8, 3), np.uint8),
                received_monotonic=time.monotonic(),
                received_at_unix=time.time(),
                connection_id=1,
            )

    monkeypatch.setattr(dds_support, "Device", CurveDevice)
    with dds_support.firmware() as device, ExitStack() as lifetime:
        try:
            start, _ = path()
            device.q, device.duration = start, 0.3
            with dds_support.manager(
                tmp_path, "hardware", True, app=True, wide=True, point=True
            ) as robot:
                robot.enable()
                state = robot.query_state()
                profile = robot.info()["moveit_sequence"]
                tool = dict(position=[0.01, -0.004, -0.03], orientation=[0.0, 0.0, 0.6, 0.8])
                mount, pose = tool_pose(state, tool, profile)
                target = list(pose["position"])
                target[2] -= 0.02
                other = [target[0] + 0.02, target[1], target[2]]
                board = dict(
                    reference=dict(xyz=[target, other]),
                    targets=[dict(index=i, point_m=p) for i, p in enumerate((target, other))],
                    visit_speeds=dict(traverse=50, approach=60, lift=100, **{"return": 100}),
                    visit_accelerations=dict(traverse=30, approach=35, lift=100, **{"return": 100}),
                    point_distance_mm=0.0,
                )
                route = rounded_route if path_mode == "rounded" else cartesian_route
                steps = route(board, pose["position"], pose["orientation"])
                compiled = compile_sequence(
                    profile, m.NAMES, state["positions"], mount, tool, steps
                )
                plan = dict(
                    steps=steps,
                    board=board,
                    controller_identity=identity(state),
                    sequence_profile=profile,
                    start_tcp_m=pose["position"],
                    tool=dict(definition=tool),
                )
                action = sequence_client(lifetime, robot)
                assert action.ready(3)
                assert (
                    action.preview(compiled.request.message()).error_code.val
                    == MoveItErrorCodes.SUCCESS
                )
                run = SequenceRun(
                    plan,
                    compiled,
                    robot,
                    action,
                    dict(top=Camera(), wrist=Camera()),
                    SimpleNamespace(freeze=lambda _: board, check_reviewed=lambda a, b: None),
                    tmp_path,
                    lambda: True,
                )
                if finish == "complete":
                    result = run.run()
                    assert result["status"] == "completed" and result["stop_confirmed"]
                    assert result["position_verified"] and len(result["completed"]) == 2
                    assert (
                        len(result["observations"]) == len(compiled.request.segments)
                        and run.phase == "return"
                    )
                    first = result["completed"][0]
                    expected_q = list(state["positions"])
                    expected_q[2] -= 0.02
                    assert m.near(first["joints"], expected_q)
                    # The report must retain the actual nearby sample, not
                    # replace it with the mathematically exact target point.
                    measured = dict(state, kinematic_tcp_pose=m.fk(first["joints"]))
                    assert first["measured_tcp_m"] == pytest.approx(
                        tool_pose(measured, tool, profile)[1]["position"], abs=1e-12
                    )
                else:
                    with pytest.raises(RuntimeError, match="disconnected|执行未成功"):
                        run.run()
                    assert run.report["stop_confirmed"] and not run.report["position_verified"]
                    assert not device.queue
                    assert run.report["final_tcp_m"] == pytest.approx(
                        tool_pose(robot.query_state(), tool, profile)[1]["position"]
                    )
                    stopped = json.loads((tmp_path / "stopped-sequence.json").read_text())
                    assert stopped["id"] == run.receipt.id and stopped["stop_confirmed"]
                    assert stopped["completed"] == robot.motion(run.receipt.id)["completed"]
        finally:
            device.close()
