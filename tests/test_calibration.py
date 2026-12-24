"""SCARA math, observability, custody and toolkit transactions. No ROS or hardware."""

import copy
import json
import math
from types import SimpleNamespace
from threading import RLock

import numpy as np
import pytest
from robot_application_toolkit.configuration_parameters import ConfigurationParameters
from robot_application_toolkit.motion_planning import Planner, pose_matrix
from robot_application_toolkit.tcp_configuration import model_binding

from dobot_control import model as arm
from dobot_control.calibration import CalibrationSession, fit_reference, fit_tcp
from dobot_control.frames import FrameModel

OFFSET = [0.012, -0.006, -0.023]
PIN = [0.29, 0.02, 0.10]
FIXTURE = arm.pose(0.26, -0.01, 0.12, 0.38)
POINTS = [[0.0, 0.0, 0.0], [0.04, 0.0, 0.0], [0.015, 0.04, 0.0], [0.03, 0.02, 0.0]]


def pose_for_pin(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    x, y, z = OFFSET
    return arm.pose(PIN[0] - c * x + s * y, PIN[1] - s * x - c * y, PIN[2] - z, yaw)


def measured(model, flange):
    return dict(
        enabled=False,
        connected=True,
        feedback_age=0.004,
        instance_id="one",
        mode="disabled",
        backend="sim",
        positions=arm.ik(flange, [0.0, 1.0, 0.12, 0.0]),
        velocities=[0.0] * 4,
        tcp_pose=model.tcp_pose(flange),
        frames=model.frames(),
        target_positions=[0.1, 0.6, 0.17, 0.7],
        errors=[],
    )


def test_frame_kinematics_and_planner_use_same_named_tool():
    m = FrameModel(reference=FIXTURE)
    changes = dict(
        tcp={"active": "tip", "definitions": {"tip": arm.pose(*OFFSET, 0.2)}}, revision=0
    )
    m.commit_frames(*m.validate_frames(**changes))
    q = [-0.32, 0.94, 0.1, -3.98]
    tcp = m.fk(q)
    assert m.ik(tcp, q) == pytest.approx(q)
    assert pose_matrix(m.flange_pose(tcp)) == pytest.approx(pose_matrix(arm.fk(q)))
    reference_goal = arm.pose(0.01, 0.02, 0.03, -0.2)
    base_goal = m.base_pose(reference_goal, "reference")
    assert pose_matrix(base_goal) == pytest.approx(
        pose_matrix(FIXTURE) @ pose_matrix(reference_goal)
    )
    loaded = FrameModel.from_startup(
        json.dumps(
            {"tcp": m.frames()["tcp"], "model_bindings": {"tip": model_binding(m.metadata())}}
        )
    )
    assert loaded.forward(q) == pytest.approx(m.forward(q))
    end = copy.deepcopy(tcp)
    end["position"][2] += 0.004
    plan = Planner(m, max_velocity=0.2).cartesian(np.asarray(q), end, duration=1.0)
    assert m.forward(plan.sample(plan.duration)[0]) == pytest.approx(pose_matrix(end))
    for k in range(4):
        q1 = q.copy()
        q1[k] += 1.0e-6
        delta = (m.forward(q1)[:3, 3] - m.forward(q)[:3, 3]) / 1.0e-6
        assert np.allclose(delta, m.jacobian(q)[:3, k], atol=1e-6)


def test_model_binding_and_interlocks():
    m = FrameModel()
    before = m.frames()
    with pytest.raises(RuntimeError):
        m.validate_frames(tcp={"active": "flange"}, revision=1)
    with pytest.raises(ValueError):
        m.validate_frames(tool=dict(position=[0.0, 0.0, 0.1], orientation=[1.0, 0.0, 0.0, 0.0]))
    with pytest.raises(ValueError):
        m.validate_frames(tcp={"mount_frame": "wrong"}, revision=0)
    with pytest.raises(ValueError):
        FrameModel.from_startup(
            json.dumps({"tcp": before["tcp"], "model_bindings": {"flange": {}}})
        )
    assert m.frames() == before


def test_native_atomic_parameter_adapter_preserves_named_table():
    m = FrameModel()

    def commit(**kw):
        return m.commit_frames(*m.validate_frames(**kw))

    c = SimpleNamespace(
        model=m,
        _lock=RLock(),
        shared_commands=True,
        frames=m.frames,
        validate_frames=m.validate_frames,
        configure_frames=commit,
    )
    params = ConfigurationParameters(c)
    params.apply(
        {"tcp.active": "new", "tcp.definitions.new.pose": [*OFFSET, 0.0, 0.0, 0.0, 1.0]},
        frames_revision=0,
    )
    assert params.snapshot()["tcp.active"] == "new"
    assert m.frames()["tool"]["position"] == OFFSET
    before = m.frames()
    with pytest.raises(ValueError):
        params.apply(
            {"tcp.active": "flange", "reference.pose": [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0]}
        )
    assert m.frames() == before
    with pytest.raises(RuntimeError):
        params.apply({"tcp.active": "flange"}, frames_revision=0)


def tcp_samples():
    return [
        dict(flange_pose=pose_for_pin(r), role="fit" if i < 3 else "validation")
        for i, r in enumerate((-0.9, -0.2, 0.63, 1.4))
    ]


def test_unobservable_z_and_independent_validation():
    samples = tcp_samples()
    result = fit_tcp(samples)
    assert result["position_m"][:2] == pytest.approx(OFFSET[:2])
    assert result["position_m"][2] is None
    assert result["pose"] is None and not result["applicable"]
    with pytest.raises(ValueError):
        fit_tcp(samples, reference_z_m=PIN[2])
    kw = dict(reference_z_m=PIN[2], height_source="height gauge")
    assert not fit_tcp(samples[:3], **kw)["applicable"]
    samples[-1]["flange_pose"]["position"][1] += 0.001
    result = fit_tcp(samples, **kw)
    assert result["pose"]["position"] == pytest.approx(OFFSET)
    assert result["fit"]["max_m"] < 1e-12
    assert result["validation"]["max_m"] == pytest.approx(0.001)
    assert not result["applicable"]


def test_reject_yaw_duplicates_and_small_span():
    samples = tcp_samples()
    samples[-1]["flange_pose"] = pose_for_pin(2 * math.pi - 0.9)
    with pytest.raises(ValueError, match="独立腕角"):
        fit_tcp(samples)
    samples = tcp_samples()
    for i in range(3):
        samples[i]["flange_pose"] = pose_for_pin(i * 0.05)
    with pytest.raises(ValueError, match="分布过窄"):
        fit_tcp(samples)


def test_reference_fit_no_reflection_or_collinear_solution():
    model = FrameModel(reference=FIXTURE)
    samples = [
        dict(
            point_m=p,
            tcp_pose=model.base_pose(arm.pose(*p, 0.0), "reference"),
            role="fit" if i < 3 else "validation",
        )
        for i, p in enumerate(POINTS)
    ]
    result = fit_reference(samples)
    assert result["applicable"]
    assert result["fit"]["count"] == 3 and result["validation"]["count"] == 1
    assert pose_matrix(result["pose"]) == pytest.approx(pose_matrix(FIXTURE))
    samples[3]["tcp_pose"]["position"][2] -= 0.002
    assert not fit_reference(samples)["applicable"]
    mirrored = copy.deepcopy(samples)
    for sample in mirrored:
        sample["point_m"][1] *= -1
    with pytest.raises(ValueError, match="镜像"):
        fit_reference(mirrored)
    samples[2]["point_m"] = [0.02, 0.0, 0.0]
    with pytest.raises(ValueError, match="共线"):
        fit_reference(samples)


def test_session_uses_flange_restores_yaw_and_saves_without_auto_applying(tmp_path):
    m = FrameModel(tcp=dict(active="old", definitions={"old": arm.pose(0.004, -0.002, 0.01, 0.17)}))
    info = dict(m.metadata(), backend="sim", instance_id="one")
    session = CalibrationSession(tmp_path)
    frames = m.frames()
    job = session.start(
        {},
        frames,
        info,
        action="begin",
        kind="tcp",
        name="tip",
        reference_z_m=PIN[2],
        height_source="laboratory height gauge",
    )
    job_id = job["id"]
    for s in tcp_samples():
        state = measured(m, s["flange_pose"])
        session.start(state, frames, info, job_id=job_id, action="capture", role=s["role"])
    result = session.start({}, frames, info, job_id=job_id, action="solve")["result"]
    assert result["applicable"] and not result["orientation_calibrated"]
    assert result["position_m"] == pytest.approx(OFFSET)
    assert not list(tmp_path.iterdir())
    session.start({}, frames, info, job_id=job_id, action="save")
    assert json.loads(session.file(job_id, "report.json").read_text())["saved"]
    assert len(session.file(job_id, "samples.csv").read_text().splitlines()) == 5
    assert m.frames() == frames
    with pytest.raises(ValueError):
        session.file(job_id, "../samples.csv")
    with pytest.raises(RuntimeError):
        session.changes(job_id, frames, dict(info, backend="hardware"))
    changes = session.changes(job_id, frames, info)
    updated = m.commit_frames(*m.validate_frames(**changes))
    assert updated["tcp"]["active"] == "tip" and "old" in updated["tcp"]["definitions"]
    assert updated["tool"]["orientation"] == pytest.approx(frames["tool"]["orientation"])
    with pytest.raises(RuntimeError, match="readback"):
        session.mark_applied(job_id, dict(updated, tool=arm.pose(0.0, 0.0, 0.0, 0.0)))
    assert session.snapshot()["status"] == "solved"
    assert session.mark_applied(job_id, updated)["status"] == "applied"
    with pytest.raises(RuntimeError):
        session.changes(job_id, updated, info)


def test_reference_samples_use_measured_tcp_and_reject_revision_changes():
    model = FrameModel()
    info = dict(model.metadata(), backend="sim", instance_id="one")
    session = CalibrationSession()
    frames = model.frames()
    job_id = session.start({}, frames, info, action="begin", kind="reference")["id"]
    fixture = FrameModel(reference=FIXTURE)
    for i, p in enumerate(POINTS):
        state = measured(model, fixture.base_pose(arm.pose(*p, 0.0), "reference"))
        session.start(
            state,
            frames,
            info,
            job_id=job_id,
            action="capture",
            point_m=p,
            role="fit" if i < 3 else "validation",
        )
    session.start({}, frames, info, job_id=job_id, action="solve")
    update = session.changes(job_id, frames, info)
    assert pose_matrix(update["reference"]) == pytest.approx(pose_matrix(FIXTURE))
    session.start({}, frames, info, job_id=job_id, action="remove", index=2)
    assert session.snapshot()["result"] is None
    with pytest.raises(RuntimeError):
        session.changes(job_id, frames, info)
    with pytest.raises(RuntimeError):
        session.start(state, dict(frames, revision=1), info, job_id=job_id, action="solve")


def test_hardware_window_counts_distinct_frames_and_rejects_movement(monkeypatch):
    now = [0.0]
    monkeypatch.setattr("dobot_control.calibration.time.monotonic", lambda: now[0])
    session = CalibrationSession()
    model = FrameModel()
    state = measured(model, pose_for_pin(0.3))
    state.update(backend="hardware", timestamp_ms=150, velocities=[0.005, 0.003, 0.0012, 0.13])
    for _ in range(5):
        session.observe(state)
        now[0] += 0.05
    with pytest.raises(RuntimeError):
        session.require_stationary(state)
    for _ in range(4):
        now[0] += 0.05
        state["timestamp_ms"] += 50
        session.observe(state)
    session.require_stationary(state)
    state["positions"][2] += 0.001
    state["timestamp_ms"] += 50
    with pytest.raises(RuntimeError):
        session.require_stationary(state)
    with pytest.raises(RuntimeError):
        session.require_stationary(dict(state, feedback_age=0.12))
    with pytest.raises(RuntimeError):
        session.require_stationary(dict(state, ros2_control={"armed": True}))


@pytest.mark.parametrize(
    "fault",
    [
        dict(motion={"id": "moving"}),
        dict(drag=True),
        dict(command_ready=False),
        dict(errors=["alarm"]),
        dict(ros2_control=dict(armed=True, claimed=True, stopping=True)),
    ],
)
def test_ready_shared_driver_can_be_measured_but_motion_and_faults_cannot(monkeypatch, fault):
    now = [0.0]
    monkeypatch.setattr("dobot_control.calibration.time.monotonic", lambda: now[0])
    session = CalibrationSession()
    state = measured(FrameModel(), pose_for_pin(0.3))
    state.update(
        backend="hardware",
        mode="idle",
        device_mode="idle",
        enabled=True,
        command_ready=True,
        command_generation=7,
        ros2_control=dict(armed=True, claimed=True, stopping=False),
    )
    for i in range(4):
        now[0] = i * 0.05
        state["timestamp_ms"] = 1000 + i * 50
        session.observe(state)
    session.require_stationary(state)
    with pytest.raises(RuntimeError):
        session.require_stationary(dict(state, **fault))
    # Another command starts a new measured window even if the pose is unchanged.
    with pytest.raises(RuntimeError, match="120 ms"):
        session.require_stationary(dict(state, command_generation=8))
