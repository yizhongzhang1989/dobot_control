"""Synthetic sensor inputs for the real toolkit verification executor."""

import time
from types import SimpleNamespace

import numpy as np


class Sensor:
    def __init__(self):
        self.sequence = 0

    def read(self, **_):
        time.sleep(0.012)
        self.sequence += 1
        image = np.zeros((120, 160, 3), np.uint8)
        image[0, 0, 0] = self.sequence % 256
        return SimpleNamespace(
            image=image,
            sequence=self.sequence,
            connection_id=1,
            received_at_unix=time.time(),
            received_monotonic=time.monotonic(),
        )


def execute(client, board, steps, folder):
    from robot_calibration_ros.point_capture import identity
    from robot_calibration_ros.tcp_verification.adapters.m1.backend import VerificationRun
    from robot_calibration_ros.tcp_verification.adapters.m1.scara_probe import preview_visit_path

    state, info = client.query_state(), client.info()
    limits = info["native_curve_limits"]
    review = preview_visit_path(client, state, steps, limits)
    plan = dict(
        mode="loopback",
        position_only=True,
        board=board,
        steps=steps,
        rounds=1,
        start=state["positions"],
        generation=state["command_generation"],
        controller_identity=identity(state),
        server=client.server_instance,
        tool=dict(definition=dict(position=[0, 0, 0])),
        blockers=[],
        contact_profile=None,
        line_speed=None,
        line_acceleration=None,
        require_50_30=False,
        linear_path_limits=limits,
        planned_ratios=review["planned_ratios"],
    )
    observation = dict(
        observation=dict(corner_indices=[t["index"] for t in board["targets"]]),
        board_to_base=np.eye(4).tolist(),
        pose=dict(reprojection_rms_px=0.0),
    )
    source = SimpleNamespace(observe=lambda image: observation, check_visible=lambda a, b: 0.0)
    run = VerificationRun(
        plan, client, Sensor(), Sensor(), Sensor(), None, source, folder, lambda: True
    )
    result = run.run()
    assert result["status"] == "completed" and result["stop_confirmed"]
    assert not result["position_verified"] and not result["physical_corner_centering_verified"]
    assert len(result["completed"]) == len(board["targets"])
    assert result["measured_legs"] == len(steps)
    return result
