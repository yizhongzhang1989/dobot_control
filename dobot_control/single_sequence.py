"""Observe a standard one-item sequence executed by the existing native MovL path."""

import math

import numpy as np
from scipy.spatial.transform import Rotation

from . import model as m


class NativePointRun:
    def __init__(self, robot, motion_id, goal_id, evidence, sequence):
        self.robot, self.motion_id, self.goal_id = robot, motion_id, goal_id
        self.evidence, self.sequence = evidence, sequence
        self.succeeded = False
        self.last_stamp, self.samples = -math.inf, 0
        self.values = dict(speed=set(), acceleration=set(), global_speed=set())

    def poll(self):
        robot = self.robot
        robot.sequence_lease.renew(30.0)
        with robot._lock:
            task = robot.motion(self.motion_id)
            state = robot.state()
            firmware_matches = (
                robot._ticket is not None
                and (state.get("firmware_motion") or {}).get("id") == robot._ticket
            )
        stamp = state.get("timestamp_ms", -math.inf)
        if firmware_matches and state.get("robot_mode") == 7 and stamp > self.last_stamp:
            self.samples += 1
            self.last_stamp = stamp
            for key, field in (
                ("speed", "linear_speed_ratio"),
                ("acceleration", "linear_acceleration_ratio"),
                ("global_speed", "speed_scaling"),
            ):
                value = state.get(field)
                if type(value) in (int, float) and 0 <= value <= 100:
                    self.values[key].add(value)
        if task["status"] not in ("running", "succeeded"):
            raise RuntimeError(task.get("error") or "原生 TCP 单段运动已中断")
        if task["status"] == "succeeded" and not self.succeeded:
            endpoint = task["completed"][0]
            pose = m.fk(endpoint["positions"])
            pose["position"] = (
                np.asarray(pose["position"])
                + Rotation.from_quat(pose["orientation"]).apply(self.sequence.target_offset)
            ).tolist()
            target = self.sequence.segments[0]
            distance = math.dist(pose["position"], target.position)
            angle = (
                Rotation.from_quat(pose["orientation"]).inv()
                * Rotation.from_quat(target.orientation)
            ).magnitude()
            if distance > 0.003 or angle > 0.003:
                raise RuntimeError("原生 TCP 单段终点与标准序列目标不一致")
            rates = (
                dict(
                    source="30004",
                    sampling="controller_snapshot",
                    samples=self.samples,
                    values={k: sorted(v) for k, v in self.values.items()},
                )
                if self.samples
                else None
            )
            self.evidence.append(
                self.goal_id,
                dict(
                    segment=0,
                    positions=endpoint["positions"],
                    timestamp_ms=endpoint["timestamp_ms"],
                    joint_velocities=endpoint["joint_velocities"],
                    constrained_pose=pose,
                    distance_m=distance,
                    orientation_error_rad=angle,
                    endpoint_observed=True,
                    native_endpoint_within_tolerance=True,
                    endpoint_kind="exact_stop",
                    observed_rates=rates,
                    measured_speeds=task.get("measured_speeds"),
                    source="30004",
                ),
            )
            self.succeeded = True
        return task["status"]
