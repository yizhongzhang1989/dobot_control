"""Application contract tests. No ROS transport thread, firmware or network."""

import threading
import time
from concurrent.futures import Future
from types import SimpleNamespace

import pytest
from dds_support import assert_sim_snapshot

from dobot_control import model as m
from dobot_control.controller import Controller
from dobot_control.frames import FrameModel
from dobot_control.ros2_hardware import Backend


class SimTransport:
    namespace = "/test"
    trajectory_controller = "joint_trajectory_controller"
    position_controller = "forward_position_controller"

    def __init__(self):
        self.device = Backend(dict(backend="sim"))
        self.selected = None
        self.goal = Future()
        self.lose_hold = False

    def read(self):
        data = self.device.read()
        return dict(
            data,
            driver_monotonic=time.monotonic(),
            ros2_control={"armed": self.device.armed, "claimed": bool(self.selected)},
        )

    def select(self, name=None):
        self.selected = name

    def set_enabled(self, enable):
        self.device.enable(enable)

    def watchdog(self, enabled):
        self.watched = enabled

    def hold(self):
        if self.lose_hold:
            raise RuntimeError("no acknowledgement")
        self.selected = None
        self.device.stop()

    def trajectory(self, plan, *_):
        self.plan = plan
        self.goal = Future()
        return None, self.goal

    def position(self, goal):
        self.device.command(goal)


@pytest.fixture
def controller(tmp_path):
    c = Controller(SimTransport(), FrameModel(), root=tmp_path)
    yield c
    c.close()


def test_hardware_native_tcp_and_joint_fk_remain_distinct(tmp_path):
    class Transport(SimTransport):
        def read(self):
            state = super().read()
            pose = m.fk(state["positions"])
            pose["position"][0] += 1e-6
            return dict(
                state, backend="hardware", read_only=True, tcp_pose=pose, firmware_input="idle"
            )

    c = Controller(Transport(), FrameModel(), root=tmp_path, backend="hardware")
    try:
        state = c.state()
        assert state["kinematic_tcp_pose"] == c.model.fk(state["positions"])
        assert state["tcp_pose"]["position"][0] == pytest.approx(
            state["kinematic_tcp_pose"]["position"][0] + 1e-6, abs=1e-12
        )
    finally:
        c.close()


@pytest.mark.parametrize("blocked", ["select", "authorize"])
def test_slow_admission_allows_read_and_stop_without_late_publish(tmp_path, monkeypatch, blocked):
    from dobot_control import admission

    marker = tmp_path / "cancel"
    marker.touch()
    monkeypatch.setenv(admission.CANCEL_ENV, str(marker))
    entered, resume = threading.Event(), threading.Event()
    writes = []

    def delay():
        entered.set()
        assert resume.wait(2)

    class Transport(SimTransport):
        publisher = SimpleNamespace(get_subscription_count=lambda: 1)
        action = SimpleNamespace(server_is_ready=lambda: True, send_goal_async=writes.append)

        def read(self):
            s = super().read()
            s["ros2_control"]["verified_stop_recovery"] = True
            return dict(s, backend="hardware", firmware_input="idle")

        def select(self, name=None):
            if name and blocked == "select":
                delay()
            if self.device.armed:
                super().select(name)

        def position(self, q):
            writes.append(q)

    def authorize(*args, cancel_epoch, **kwargs):
        assert cancel_epoch == 0
        if blocked == "authorize":
            delay()
        return 77

    monkeypatch.setattr(admission, "authorize_target", authorize)
    monkeypatch.setattr(admission, "authorize_enable", lambda *a, **kw: None)
    c = Controller(Transport(), FrameModel(), root=tmp_path, backend="hardware", allow_motion=True)
    try:
        start = c.enable()["positions"]
        goal = start.copy()
        goal[2] += 0.001
        motion = c.movej(goal)
        assert entered.wait(1)
        assert c.state()["motion"]["id"] == motion["id"]
        assert not c.stop()["stop_unconfirmed"]
        assert c.motion(motion["id"])["status"] == "cancelled"
        assert c._dispatch_thread.is_alive()
        with pytest.raises(RuntimeError, match="handoff"):
            c.enable()
        resume.set()
        c._dispatch_thread.join(1)
        assert not c._dispatch_thread.is_alive() and not writes
    finally:
        resume.set()
        c.close()


@pytest.mark.parametrize("cancel", [False, True])
def test_slow_attachment_keeps_reads_live_and_cannot_rearm_after_stop(
    tmp_path, monkeypatch, cancel
):
    from dobot_control import admission

    marker = tmp_path / "cancel"
    marker.touch()
    monkeypatch.setenv(admission.CANCEL_ENV, str(marker))
    entered, resume = threading.Event(), threading.Event()
    enabled, failures = [], []

    class Transport(SimTransport):
        def read(self):
            s = super().read()
            s["ros2_control"]["verified_stop_recovery"] = True
            return dict(
                s,
                backend="hardware",
                firmware_input="idle",
                robot_mode=5,
                attachable=True,
                feedback_generation=0,
                takeover_generation=0,
            )

        def set_enabled(self, value):
            enabled.append(value)
            super().set_enabled(value)

    def authorize(transport, snapshot, epoch):
        entered.set()
        assert resume.wait(2)
        if admission.cancel_generation() != epoch:
            raise RuntimeError("Attachment cancelled")

    monkeypatch.setattr(admission, "authorize_attach", authorize)
    c = Controller(Transport(), FrameModel(), root=tmp_path, backend="hardware", allow_motion=True)
    c.transport.device.enable(True)

    def attach():
        try:
            c._arm(attach=c.transport.read())
        except Exception as exc:
            failures.append(exc)

    thread = threading.Thread(target=attach)
    thread.start()
    try:
        assert entered.wait(1)
        assert c.state()["mode"] == "attaching"
        with pytest.raises(RuntimeError, match="attachment"):
            c.enable()
        with pytest.raises(RuntimeError, match="attachment"):
            c.configure_settings({}, None)
        if cancel:
            assert not c.stop()["stop_unconfirmed"]
        resume.set()
        thread.join(1)
        assert not thread.is_alive()
        if cancel:
            assert failures and not enabled and not c.armed
        else:
            assert not failures and enabled == [True] and c.armed
    finally:
        resume.set()
        thread.join(1)
        c.close()


@pytest.mark.parametrize(
    "q", [[0.3, -1, 0.081, 2.0], [-0.5, 0.8, 0.06, -4.0], [0.2, 0.9, 0.15, 5.9]]
)
def test_scara_ik_tracks_elbow_and_wrap(q):
    assert m.ik(m.fk(q), q) == pytest.approx(q)


def test_bad_pose():
    with pytest.raises(ValueError):
        m.ik(m.pose(0.45, 0.0, 0.12, 0.0), [0.0, 0.9, 0.12, 0.0])
    with pytest.raises(ValueError):
        m.xyzr(dict(position=[0.0, 0.0, 0.0], orientation=[0.5, 0.0, 0.0, 1.0]))


def test_overlapping_stops_share_one_cancellation_epoch(controller, monkeypatch):
    from dobot_control import admission

    c = controller
    entered, finish = threading.Event(), threading.Event()
    signals, results = [], []
    monkeypatch.setattr(c, "hardware", True)
    monkeypatch.setattr(admission, "cancel_pending", lambda: signals.append("cancel"))
    monkeypatch.setattr(c, "state", lambda: {})

    def hold(*args, **kwargs):
        entered.set()
        assert finish.wait(2)

    monkeypatch.setattr(c, "_hold", hold)
    first = threading.Thread(target=lambda: results.append(c.stop()))
    second = threading.Thread(target=lambda: results.append(c.stop()))
    first.start()
    assert entered.wait(1)
    second.start()
    deadline = time.monotonic() + 1
    while c._stop_callers != 2 and time.monotonic() < deadline:
        time.sleep(0.001)
    assert c._stop_callers == 2
    assert signals == ["cancel"] and c.stopping.is_set()
    finish.set()
    first.join(2)
    second.join(2)
    assert not first.is_alive() and not second.is_alive()
    assert len(results) == 2 and not c.stopping.is_set()
    c.stop()
    assert signals == ["cancel", "cancel"]


@pytest.mark.parametrize("fresh_inactive", [True, False])
def test_stop_recovery_after_publication_race_requires_fresh_inactive_fault(
    controller, monkeypatch, fresh_inactive
):
    from dobot_control import admission

    c = controller
    c.enable()
    monkeypatch.setattr(c, "hardware", True)
    events = []
    original_read, original_hold = c.transport.read, c.transport.hold
    failed = False

    def read():
        data = original_read()
        data["ros2_control"]["stopping"] = False
        if failed:
            data["errors"] = ["native cancellation raced the published snapshot"]
            data["connected"] = fresh_inactive
        return data

    def hold():
        nonlocal failed
        events.append("hold")
        original_hold()
        if events.count("hold") == 1:
            failed = True
            raise RuntimeError("Fault latched; explicit stop recovery authorization required")
        failed = False

    monkeypatch.setattr(c.transport, "read", read)
    monkeypatch.setattr(c.transport, "hold", hold)
    monkeypatch.setattr(admission, "cancel_pending", lambda: None)
    monkeypatch.setattr(admission, "authorize_recovery", lambda _: events.append("recover"))
    if fresh_inactive:
        assert not c.stop()["stop_unconfirmed"]
        assert events == ["hold", "recover", "hold"]
    else:
        with pytest.raises(RuntimeError, match="stop unconfirmed"):
            c.stop()
        assert events == ["hold"]
        assert c.stop_unconfirmed


@pytest.mark.parametrize(
    "bad", [[0.0, 1.0, 7.0, 0.0], [0.0, float("nan"), 0.1, 0.0], [True, 0.0, 0.1, 0.0], [0.0] * 6]
)
def test_reject_invalid_joint_commands(bad, controller):
    c = controller
    c.enable()
    with pytest.raises(ValueError):
        c.movej(bad)
    assert c.state()["motion"] is None


def test_shared_producers_serialize_motion_and_stop_is_global(controller):
    c = controller
    assert_sim_snapshot(c.info(), c.state())
    assert "shared_commands" in c.info()["capabilities"]
    assert "control_lease" not in c.state()
    with pytest.raises(RuntimeError):
        c.movej([0.08, 0.8, 0.12, 0.0])
    c.enable()
    task = c.movej([0.08, 0.8, 0.12, 0.0], 0.7)
    with pytest.raises(RuntimeError):
        c.movej([0.07, 0.8, 0.12, 0.0])
    c.stop()
    assert c.motion(task["id"])["status"] == "cancelled"
    assert not c.state()["command_ready"]
    with pytest.raises(RuntimeError):
        c.movej([0.07, 0.8, 0.12, 0.0])
    assert c.enable()["command_ready"]


def test_action_result_alone_is_not_measured_success(controller):
    c = controller
    c.enable()
    task = c.movej([0.05, 0.8, 0.12, 0.0], 0.4)
    c.transport.goal.set_result(SimpleNamespace(status=4, result=SimpleNamespace(error_code=0)))
    c._tick(time.monotonic() + 0.5, 0.01)
    assert c.motion(task["id"])["status"] == "running"
    c._tick(time.monotonic() + 4, 0.01)
    assert c.motion(task["id"])["status"] == "aborted"
    assert c.state()["recovery_required"] and not c.state()["command_ready"]


def test_no_servo_capabilities_or_stream_configuration(controller):
    from dobot_control.client import M1RosClient

    for name in ("servo_joints", "servo_pose", "servo_twist"):
        assert not callable(getattr(M1RosClient, name, None))
    info = controller.info()
    assert not {
        "servo_joints",
        "servo_twist",
        "servo_pose",
        "drag_stream",
        "joint_follow",
    }.intersection(info["capabilities"])
    assert not {
        "stream_timeout",
        "stream_input",
        "stream_topic",
        "servo_topics",
        "vla_profile",
        "drag_profile",
    }.intersection(info)
    assert "motion.stream_timeout" not in controller.settings()["fields"]
    with pytest.raises(RuntimeError, match="未开启原生点动"):
        controller.movej(jog={"axis": "J1+"})


def test_failed_stop_and_explicit_recovery(controller):
    c = controller
    c.enable()
    task = c.movej([0.1, 0.8, 0.12, 0.0], duration=0.6)
    c.transport.lose_hold = True
    with pytest.raises(RuntimeError):
        c.stop()
    assert c.motion(task["id"])["status"] == "aborted"
    assert c.state()["stop_unconfirmed"]
    with pytest.raises(RuntimeError):
        c.enable()
    c.transport.lose_hold = False
    c.stop()
    c.enable()
    assert not c.state()["motion"] and not c.state()["recovery_required"]


def test_profile_guards_and_meaningful_planning_limits(controller):
    c = controller
    with pytest.raises(ValueError):
        c.save_settings("../bad")
    c.save_settings("initial")
    assert c.load_settings("initial")["frames"]["tcp"]["active"] == "flange"
    c.configure_settings({"motion.joint_velocity_limits": [0.2, 0.2, 0.002, 0.3]}, revision=0)
    with pytest.raises(RuntimeError):
        c.configure_settings({"motion.linear_speed": 0.03}, revision=0)
    c.enable()
    with pytest.raises(RuntimeError):
        c.configure_settings({"motion.linear_speed": 0.03}, revision=1)
    with pytest.raises(ValueError):
        c.movej([0.0, 0.8, 0.125, 0.0], duration=0.5)
    task = c.movej([0.0, 0.8, 0.125, 0.0])
    assert task["duration"] >= 4.68


def test_named_tcp_revision_and_readonly_snapshot(controller):
    c = controller
    original = c.state()["tcp_pose"]["position"]
    frames = c.configure_frames(tool=m.pose(0, 0, 0.02, 0.0), revision=0)
    assert frames["revision"] == 1
    assert c.state()["tcp_pose"]["position"][2] == pytest.approx(original[2] + 0.02)
    with pytest.raises(RuntimeError):
        c.configure_frames(reference=m.pose(0.01, 0.02, 0.03, 0.0), revision=0)
    assert c.state()["positions"] == [0.0, 0.8, 0.12, 0.0]


@pytest.mark.parametrize("connected,age", [(True, 0.03), (False, 0.4), (True, 0.25)])
def test_web_switch_reads_pinned_snapshot_and_never_reuses_stale_state(connected, age):
    from dobot_control.web import _feedback

    class Client:
        server_instance = "robot"

        def state(self):
            raise RuntimeError("ROS robot state is missing, invalid or stale")

        def query_state(self):
            return dict(connected=connected, feedback_age=age, instance_id="robot")

    if connected and age >= 0.2:
        with pytest.raises(RuntimeError, match="stale"):
            _feedback(Client())
    else:
        assert _feedback(Client()) == Client().query_state()
    unbound = Client()
    unbound.server_instance = None
    with pytest.raises(RuntimeError, match="missing"):
        _feedback(unbound)


@pytest.mark.parametrize("kind", ["curve_path", "line_path"])
@pytest.mark.parametrize("count", [3, 601, 1024])
def test_live_state_summarizes_paths_without_losing_queryable_evidence(controller, kind, count):
    import json

    c = controller
    records = [
        dict(segment=i, positions=[0.1, 0.6, 0.1, 0.2], measured_speeds=dict(samples=50))
        for i in range(count)
    ]
    c.history["finished"] = dict(
        id="finished",
        kind=kind,
        status="succeeded",
        firmware_status="succeeded",
        completed=records,
        positions=[0.1, 0.6, 0.1, 0.2],
        segments=count,
    )
    state = c.state()["last_motion"]
    assert state["id"] == "finished" and state["status"] == "succeeded"
    assert state["firmware_status"] == "succeeded" and state["completed_count"] == count
    assert "completed" not in state and len(json.dumps(state)) < 512
    state["positions"][0] = 0.9
    result = c.motion("finished")
    assert result["completed"] == records and result["positions"][0] == 0.1
    result["completed"][0]["positions"][0] = 0.8
    assert c.motion("finished")["completed"][0]["positions"][0] == 0.1


@pytest.mark.parametrize("kind", ["curve_path", "line_path"])
def test_live_path_summary_counts_observed_records_before_completion(controller, kind):
    c = controller
    with c._lock:
        c.active = dict(id="running", kind=kind, status="running")
        c._line_records = [dict(segment=i) for i in range(17)]
        try:
            state = c.state()["motion"]
            assert state["completed_count"] == 17 and "completed" not in state
            assert "completed" not in c.active
        finally:
            c.active = None
