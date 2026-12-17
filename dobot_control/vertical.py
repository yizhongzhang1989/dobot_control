"""One fixed vertical stroke per isolated benchmark session. Never a dashboard setting."""

from dataclasses import dataclass

from . import model as m

# Upstroke mm, firmware SpeedJ, AccJ, return SpeedJ. Neither travel nor speed
# may be entered as freeform values. A return is a separately authorized goal.
STAGES = (
    (4, 1, 1, 1),
    (10, 3, 2, 3),
    (25, 5, 3, 5),
    (40, 10, 5, 5),
    (60, 15, 6, 5),
    (80, 20, 8, 5),
)
FIXED = (0.0006, 0.0006, 0.0001, 0.001)
GUARD = (0.001, 0.001, 0.0005, 0.002)


@dataclass(frozen=True)
class VerticalStroke:
    stage: int
    origin: tuple

    def __post_init__(self):
        if type(self.stage) is not int or not 1 <= self.stage <= len(STAGES):
            raise ValueError("Unknown vertical test stage")
        object.__setattr__(self, "origin", tuple(m.checked(self.origin)))
        if not 0.075 <= self.origin[2] or self.top[2] > 0.21:
            raise ValueError("Need clearance at both ends: 75..210 mm")

    @property
    def spec(self):
        return STAGES[self.stage - 1]

    @property
    def top(self):
        q = list(self.origin)
        q[2] += self.spec[0] / 1000
        return q

    @property
    def steps(self):
        return [FIXED[0], FIXED[1], self.spec[0] / 1000 + 0.0004, FIXED[3]]

    def ratios(self, leg):
        if leg not in (0, 1):
            raise ValueError("A vertical stroke has two separate motion legs")
        _, speed, acc, back = self.spec
        return (speed, acc) if not leg else (back, min(acc, 3))

    def check(self, s, leg=None):
        for key in ("positions", "target_positions"):
            q = m.checked(s[key])
            center = list(self.origin)
            center[2] = q[2]
            if (
                not m.near(center, q, GUARD)
                or not self.origin[2] - 0.0005 <= q[2] <= self.top[2] + 0.0005
            ):
                raise RuntimeError("Outside the single-axis vertical corridor: " + key)
        ratio = s["joint_speed_ratio"], s["joint_acceleration_ratio"]
        # The controller emits the per-command override only briefly at
        # dispatch. It reports the playback settings again during travel.
        if (
            s["payload_kg"] != 0
            or any(s["payload_center_mm"])
            or s["speed_scaling"] != 100
            or (ratio != (50, 50) and (leg is None or ratio != self.ratios(leg)))
        ):
            raise RuntimeError("Controller payload or playback configuration changed")
        cap_z = 0.25 if leg is None else min(0.25, 0.01 * self.ratios(leg)[0] + 0.008)
        if any(abs(v) > cap for v, cap in zip(s["velocities"], (0.055, 0.055, cap_z, 0.25))):
            raise RuntimeError("Measured velocity outside test envelope")

    def endpoint(self, start, goal, index):
        if index not in (0, 1):
            raise RuntimeError("This single stroke is finished")
        expected, target = (self.origin, self.top) if index == 0 else (self.top, self.origin)
        if not m.near(start, expected, FIXED) or not m.near(goal, target, (1e-9,) * 4):
            raise RuntimeError("Unexpected benchmark start or endpoint")
        return self.ratios(index)

    def snapshot(self):
        return dict(stage=self.stage, origin=list(self.origin))

    @classmethod
    def parse(cls, value):
        if value is None:
            return None
        if not isinstance(value, dict) or set(value) != {"stage", "origin"}:
            raise ValueError("Expected an explicit frozen vertical test")
        return cls(**value)
