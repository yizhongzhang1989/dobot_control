"""Controller side of the toolkit atomic parameter and calibration contracts."""

import json
from pathlib import Path

from robot_application_toolkit.cartesian_preview import preview

from . import rehearsal
from .calibration import CalibrationSession
from .settings import Settings


class Configuration:
    def _init_configuration(self, root, settings_file):
        self.parameters = Settings(self.model, self.backend, self.transport.namespace, root)
        self.planner = self.parameters.planner
        self.calibration_session = CalibrationSession(
            None if root is None else Path(root) / "calibration"
        )
        if settings_file:
            source = json.loads(Path(settings_file).expanduser().read_text(encoding="utf8"))
            self.parameters.commit(self.parameters.validate(source, None))

    def frames(self):
        with self._lock:
            return self.model.frames()

    def settings(self):
        with self._lock:
            return self.parameters.snapshot()

    def _stationary(self):
        self._sequence_guard()
        if not self.writable or self.closed.is_set() or self.stopping.is_set():
            raise RuntimeError("Configuration writes require an available writable controller")
        if self.armed or self.jog_session or self.active:
            raise RuntimeError("Stop and release motion controllers before changing configuration")
        self.calibration_session.require_stationary(self.state())

    def validate_frames(self, **changes):
        with self._lock:
            self._stationary()
            return self.model.validate_frames(**changes)

    def configure_frames(self, **changes):
        with self._lock:
            candidate = self.validate_frames(**changes)
            result = self.model.commit_frames(*candidate)
            self._event("工具或参考坐标已更新")
            return result

    def configure_settings(self, changes, revision=None):
        with self._lock:
            self._stationary()
            values = self.parameters.validate(changes, revision)
            self.parameters.commit(values)
            self._event("运行参数已更新")
            return self.settings()

    def configure_settings_and_frames(self, changes, coordinates, revision=None):
        with self._lock:
            self._stationary()
            values = self.parameters.validate(changes, revision)
            frames = self.model.validate_frames(**coordinates, revision=self.model.revision)
            self.parameters.commit(values)
            self.model.commit_frames(*frames)
            self._event("参数及坐标已原子更新")
            return self.settings()

    def save_settings(self, name, revision=None):
        with self._lock:
            self._require()
            self._stationary()
            if revision is not None and revision != self.parameters.revision:
                raise RuntimeError("Settings revision changed")
            result = self.parameters.save(name, self.frames())
            self._event("已保存配置 " + name)
            return result

    def load_settings(self, name):
        with self._lock:
            return self.parameters.load(name)

    def preview_cartesian_path(
        self,
        poses=None,
        *,
        speed=0.005,
        angular_speed=0.05,
        point_target=None,
        lines=None,
        native_segments=None,
        native_start=None,
        waypoints=None,
        xyzr_si=None,
    ):
        if (
            sum(
                v is not None
                for v in (poses, point_target, waypoints, xyzr_si, lines, native_segments)
            )
            != 1
        ):
            raise ValueError("Expected one preview request")
        if native_segments is not None:
            return self._preview_curves(native_segments, start=native_start)
        if native_start is not None:
            raise ValueError("Native start requires a native curve request")
        if lines is not None:
            return self._preview_lines(lines)
        if waypoints is not None or xyzr_si is not None:
            with self._lock:
                if waypoints is not None:
                    return rehearsal.preview(self.info(), self.state(), waypoints)
                return rehearsal.preview_flange(self.info(), self.state(), xyzr_si)
        if point_target is not None:
            if not isinstance(point_target, dict):
                raise ValueError("Expected one point target")
            return self._preview_point(**point_target)
        if self.hardware:
            raise RuntimeError("Use a single TCP point preview for hardware MovL")
        return preview(self, poses, speed=speed, angular_speed=angular_speed)

    def calibration(self):
        with self._lock:
            return self.calibration_session.snapshot()

    def start_calibration(self, **payload):
        with self._lock:
            self._require()
            if payload.get("action") not in ("cancel", "save"):
                self._stationary()
            result = self.calibration_session.start(
                self.state(), self.frames(), self.info(), **payload
            )
            self._event("标定 · " + payload["action"])
            return result

    def apply_calibration(self, job_id):
        with self._lock:
            self._require()
            self._stationary()
            changes = self.calibration_session.changes(job_id, self.frames(), self.info())
            updated = self.configure_frames(**changes)
            return self.calibration_session.mark_applied(job_id, updated)

    def calibration_file(self, job_id, name):
        with self._lock:
            return self.calibration_session.file(job_id, name)
