"""SCARA work frames and the toolkit's named TCP and Cartesian planner adapters.

The controller owns the lock, stationary checks and invalidation of plans.
This module never writes coordinates to the robot's User/Tool registers.
"""

import copy
import hashlib
import math
from importlib.resources import files

import numpy as np
from robot_application_toolkit.motion_planning import matrix_pose, pose_matrix
from robot_application_toolkit.tcp_configuration import (
    IDENTITY,
    TcpConfiguration,
    apply_model,
    startup_configuration,
    verify_startup_bindings,
)

from . import model as arm


def _yaw_pose(value):
    """Accept only native finite SI numbers, unit XYZW and attainable orientation."""
    x, y, z, yaw = arm.xyzr(value)
    if math.hypot(x, y, z) > 10.0:
        raise ValueError("Reference position must be within 10 m of the robot")
    return arm.pose(x, y, z, yaw)


def _validate_tools(tcp, tool=None):
    if tcp is not None and not isinstance(tcp, dict):
        raise ValueError("Expected a named TCP mapping")
    definitions = (tcp or {}).get("definitions", {})
    if not isinstance(definitions, dict):
        raise ValueError("TCP definitions must be a mapping")
    for entry in [*definitions.values(), *([tool] if tool is not None else [])]:
        if not isinstance(entry, dict):
            raise ValueError("TCP definitions must contain poses")
        arm.xyzr({key: entry.get(key) for key in ("position", "orientation")})


def _joint_list(q):
    return arm.vector(q.tolist() if isinstance(q, np.ndarray) else q)


class FrameModel:
    """Named tools mounted at the URDF flange, not at its downstream display link."""

    def __init__(self, tcp=None, reference=None, bindings=None):
        self.names = list(arm.NAMES)
        self.lower, self.upper, self.velocity = np.asarray(arm.BOUNDS, dtype=float).T
        self.description = files("dobot_control").joinpath("assets/model/m1pro.urdf").read_bytes()
        self.geometry_hash = hashlib.sha256(self.description).hexdigest()
        self.revision = 0
        self.reference = _yaw_pose(IDENTITY if reference is None else reference)
        _validate_tools(tcp)
        apply_model(self, TcpConfiguration("flange", tcp))
        if bindings is not None:
            if not isinstance(bindings, dict):
                raise ValueError("Expected model_bindings keyed by TCP name")
            verify_startup_bindings(self, bindings)

    @classmethod
    def from_startup(cls, text):
        tcp, bindings = startup_configuration(text)
        return cls(tcp=tcp, bindings=bindings)

    def metadata(self):
        return dict(
            name="Dobot M1 Pro",
            dof=4,
            joint_names=self.names.copy(),
            joint_types=["revolute", "revolute", "prismatic", "revolute"],
            joint_limits=[dict(lower=a, upper=b, velocity=v) for a, b, v in arm.BOUNDS],
            angle_offsets=[0.0] * 4,
            base_frame="base_link",
            tcp_frame="tcp",
            tcp_mount_frame="flange",
            model_geometry_sha256=self.geometry_hash,
            model_sha256=self.geometry_hash,
            tcp_configuration=self.tcp_configuration.snapshot(),
            tcp_offset=self.tcp_offset.tolist(),
            tcp_orientation=self.frames()["tool"]["orientation"],
            end_effector="m1pro",
            model_url="/robot/model.urdf",
            kinematics="m1pro_scara",
        )

    def frames(self):
        tcp = self.tcp_configuration.snapshot()
        active = tcp["definitions"][tcp["active"]]
        return dict(
            revision=self.revision,
            model_sha256=self.geometry_hash,
            tool={k: active[k].copy() for k in ("position", "orientation")},
            tcp=tcp,
            reference=copy.deepcopy(self.reference),
        )

    def validate_frames(self, tool=None, reference=None, tcp=None, revision=None):
        if revision is not None and (type(revision) is not int or revision != self.revision):
            raise RuntimeError("Coordinate revision changed; read frames again")
        if tcp is not None and revision is None:
            raise ValueError("Named TCP changes require the current coordinate revision")
        _validate_tools(tcp, tool)
        candidate = self.tcp_configuration.changed(tool=tool, tcp=tcp)
        updated = _yaw_pose(self.reference if reference is None else reference)
        return candidate, updated

    def commit_frames(self, candidate, reference):
        """Commit a validated pair while the controller still holds the transaction lock."""
        apply_model(self, candidate)
        self.reference = copy.deepcopy(reference)
        self.revision += 1
        return self.frames()

    def base_pose(self, pose, frame="base"):
        pose = _yaw_pose(pose)
        if frame in ("base_link", "base"):
            return pose
        if frame == "reference":
            return matrix_pose(pose_matrix(self.reference) @ pose_matrix(pose))
        raise ValueError("Expected base_link or reference for an absolute TCP pose")

    def tcp_pose(self, flange_pose):
        return matrix_pose(pose_matrix(_yaw_pose(flange_pose)) @ self.tool_transform)

    def flange_pose(self, tcp_pose, frame="base"):
        target = pose_matrix(self.base_pose(tcp_pose, frame))
        return matrix_pose(target @ np.linalg.inv(self.tool_transform))

    def fk(self, q):
        return self.tcp_pose(arm.fk(_joint_list(q)))

    pose = fk

    def ik(self, pose, seed, frame="base"):
        return arm.ik(self.flange_pose(pose, frame), _joint_list(seed))

    def forward(self, q):
        return pose_matrix(self.fk(q))

    def inverse(self, target, seed):
        if isinstance(target, dict):
            return np.asarray(self.ik(target, seed))
        transform = np.asarray(target, dtype=float)
        if transform.shape != (4, 4) or not np.isfinite(transform).all():
            raise ValueError("Expected a finite 4x4 target transform")
        pose = matrix_pose(transform)
        if not np.allclose(pose_matrix(pose), transform, rtol=0, atol=1e-8):
            raise ValueError("Expected a rigid transform")
        return np.asarray(self.ik(pose, seed))

    def jacobian(self, q):
        """Geometric base-frame Jacobian, including the active tool's moment arm."""
        q = _joint_list(q)
        x, y, _ = self.fk(q)["position"]
        a = q[0]
        ex, ey = 0.2 * math.cos(a), 0.2 * math.sin(a)
        fx, fy, _ = arm.fk(q)["position"]
        return np.array(
            [
                [-y, ey - y, 0.0, fy - y],
                [x, x - ex, 0.0, x - fx],
                [0.0, 0.0, 1.0, 0.0],
                [0.0] * 4,
                [0.0] * 4,
                [1.0, 1.0, 0.0, 1.0],
            ]
        )
