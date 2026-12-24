"""M1 Pro additions to the standard ROS 2 client. Never replay writes."""

import json
import math
import time

from robot_application_toolkit.ros_state import RosControlUnavailable, RosRobotClient


class M1RosClient(RosRobotClient):
    # The generic toolkit client also serves robots with streaming drives.
    # Do not expose its servo commands on the M1 client or its scoped copies.
    servo_joints = servo_pose = servo_twist = None

    def clear_fault(self, *, review, confirmed):
        """Confirm the fault snapshot shown to the operator; never resume motion."""
        if confirmed is not True or not isinstance(review, dict) or not review:
            raise ValueError("需要现场确认和当前故障信息")
        return self._rpc(
            "firmware_mode", dict(action="clear_fault", review=review, confirmed=True), timeout=6.0
        )

    def preview_point(
        self, *, speed_j, positions=None, pose=None, frame="base", acc_j=None, acc_l=None
    ):
        """Review a joint endpoint or TCP pose, without submitting any motion."""
        if not self.server_instance:
            self.info()
        target = dict(speed_j=speed_j, positions=positions, pose=pose, frame=frame)
        if acc_j is not None:
            target["acc_j"] = acc_j
        if acc_l is not None:
            target["acc_l"] = acc_l
        return self._rpc("preview_cartesian_path", {"point_target": target})

    def submit_point(self, review):
        """Submit one original plan ID, never substitute a target or retry."""
        if not isinstance(review, dict) or not review.get("plan_id"):
            raise ValueError("Expected a point preview")
        return self._submit_once(
            lambda client: client._rpc(
                "movel" if review.get("interpolation") == "MovL" else "movej",
                {"point_id": review["plan_id"]},
            )
        )

    def preview_flange(self, xyzr_si):
        """Inspect all base-frame flange solutions (m, m, m, rad); never dispatch."""
        return self._rpc("preview_cartesian_path", {"xyzr_si": xyzr_si})

    def preview_lines(self, lines):
        return self._rpc("preview_cartesian_path", {"lines": lines})

    def preview_curves(self, segments, *, start=None):
        return self._rpc(
            "preview_cartesian_path", {"native_segments": segments, "native_start": start}
        )

    def submit_curves(self, review):
        return self._submit_once(lambda c: c._rpc("movel", {"curve_id": review["plan_id"]}))

    def pulse_curves(self, motion_id, cursor):
        pulse = dict(id=motion_id, cursor=cursor, stamp_ns=time.time_ns())
        return self._rpc("movel", {"curve_pulse": pulse}, timeout=0.5)

    def submit_lines(self, review):
        return self._submit_once(lambda c: c._rpc("movel", {"path_id": review["plan_id"]}))

    def pulse_lines(self, motion_id, cursor):
        pulse = dict(id=motion_id, cursor=cursor, stamp_ns=time.time_ns())
        return self._rpc("movel", {"path_pulse": pulse}, timeout=0.5)

    def preview_joint_path(self, waypoints):
        """Read a pinned ROS snapshot and interpolate absolute joint waypoints in SI."""
        return self._rpc("preview_cartesian_path", {"waypoints": waypoints})

    def movej(self, positions, duration=None, *, joint_goal_tolerances=None, acc_j=None):
        if acc_j is None:
            return super().movej(positions, duration, joint_goal_tolerances=joint_goal_tolerances)
        return self._rpc(
            "movej",
            dict(
                positions=list(positions),
                duration=duration,
                joint_goal_tolerances=joint_goal_tolerances,
                acc_j=acc_j,
            ),
        )

    def submit_movej(self, positions, duration=None, *, joint_goal_tolerances=None, acc_j=None):
        """Return a receipt instead of raising on a submission or transport failure."""
        return self._submit_once(
            lambda c: c.movej(
                positions, duration, joint_goal_tolerances=joint_goal_tolerances, acc_j=acc_j
            )
        )

    def submit_wide_joint(self, axis, position, *, start_state, speed_j=None, acc_j=None):
        """Return the receipt for one reviewed endpoint without replaying it."""
        return self._submit_once(
            lambda c: c.move_wide_joint(
                axis, position, start_state=start_state, speed_j=speed_j, acc_j=acc_j
            )
        )

    def _submit_once(self, send):
        instance = self.server_instance

        def receipt(status, error="", request_id=None, task=None):
            return dict(
                status=status,
                server_instance=instance,
                request_id=request_id,
                motion_id=task["id"] if task else None,
                motion=task,
                error=error,
            )

        if self.read_only:
            return receipt("not_sent", "Read-only ROS client")
        try:
            if not instance:
                self.info()
                instance = self.server_instance
                if not instance:
                    return receipt("not_sent", "Controller identity unavailable")
            writer = self.scoped()
        except (OSError, RuntimeError) as exc:
            return receipt("not_sent", str(exc))
        with writer:
            writer.server_instance = instance
            # scoped() copies the parent, including the last *unrelated* request.
            writer.last_request_id = None
            try:
                task = send(writer)
            except (OSError, RuntimeError, ValueError, TypeError, KeyError, OverflowError) as exc:
                request_id = writer.last_request_id
                if not request_id:
                    return receipt("not_sent", str(exc))
                # Only a definitive negative reply can be treated as a rejection.
                status = "rejected" if str(exc).startswith("ROS REJECTED:") else "unknown"
                return receipt(status, str(exc), request_id)
            if not isinstance(task, dict) or not isinstance(task.get("id"), str) or not task["id"]:
                return receipt("unknown", "Malformed motion admission", writer.last_request_id)
            return receipt("accepted", request_id=writer.last_request_id, task=task)

    def wait_result(self, motion=None, *, request_id=None, timeout=10.0, poll_interval=0.05):
        """Observe one admission or motion without throwing on a failed action.

        Use the original, pinned client. Pass the admission reply, a motion ID,
        or the original ROS request ID if the admission reply was lost. This
        only reads status. It does not stop, enable or submit a command.
        An unknown result does not imply the robot is stationary.
        """
        if (motion is None) == (request_id is None):
            raise ValueError("Provide one motion or one original request ID")
        is_receipt = isinstance(motion, dict) and "server_instance" in motion
        if is_receipt:
            if motion.get("status") == "not_sent":
                return dict(motion, interrupted_reads=0)
            if motion["server_instance"] != self.server_instance:
                return dict(
                    status="unknown",
                    request_id=motion.get("request_id"),
                    motion_id=motion.get("motion_id"),
                    motion=None,
                    error="Controller instance changed",
                    interrupted_reads=0,
                )
            if motion.get("status") == "rejected":
                return dict(motion, interrupted_reads=0)
            request_id = motion.get("request_id")
            motion_id = motion.get("motion_id")
        else:
            motion_id = motion.get("id") if isinstance(motion, dict) else motion
        identifier = request_id if request_id is not None else motion_id
        if not isinstance(identifier, str) or not identifier or len(identifier) > 128:
            raise ValueError("Missing or invalid request or motion ID")
        if any(
            type(v) not in (float, int) or not math.isfinite(v) or v <= 0
            for v in (timeout, poll_interval)
        ):
            raise ValueError("Expected positive, finite wait and polling times")
        if not self.server_instance or self.read_only:
            raise RuntimeError("Call info() on the original controller before observing a motion")
        deadline = time.monotonic() + timeout
        interrupted_reads = 0
        detail = "No terminal result before the deadline"

        def outcome(status, error="", task=None):
            return dict(
                status=status,
                request_id=request_id,
                motion_id=motion_id,
                motion=task,
                error=error,
                interrupted_reads=interrupted_reads,
            )

        # Pin the original dispatcher identity. Read calls must not
        # overwrite last_request_id on the submitting client during reconciliation.
        instance = self.server_instance
        try:
            observer = self.scoped()
        except (RuntimeError, OSError) as exc:
            return outcome("unknown", str(exc))
        with observer:
            observer.server_instance = instance
            while (left := deadline - time.monotonic()) > 0:
                try:
                    budget = min(left, self.timeout)
                    if motion_id is None:
                        record = observer._rpc(
                            "request_status", {"request_id": request_id}, timeout=budget
                        )
                        if not isinstance(record, dict):
                            return outcome("unknown", "Malformed request status")
                        if record.get("code") == "IN_PROGRESS":
                            detail = "Original request is still in progress"
                        elif (
                            record.get("server_instance") != observer.server_instance
                            or record.get("request_id") != request_id
                        ):
                            return outcome("unknown", "Request identity mismatch")
                        elif record.get("success") is False and record.get("code") == "REJECTED":
                            return outcome("rejected", record.get("message") or "Request rejected")
                        elif record.get("success") is not True or record.get("code") != "OK":
                            return outcome(
                                "unknown",
                                record.get("message")
                                or "Original request did not return an admission",
                            )
                        else:
                            reply = json.loads(record["result_json"])
                            if (
                                not isinstance(reply, dict)
                                or not isinstance(reply.get("id"), str)
                                or not reply["id"]
                                or reply.get("status")
                                not in ("running", "queued", "succeeded", "aborted", "cancelled")
                            ):
                                return outcome(
                                    "unknown", "Original request is not a motion admission"
                                )
                            motion_id = reply["id"]
                            detail = "Admission recovered; motion outcome unknown"
                            continue
                    else:
                        task = observer._rpc("motion", {"motion_id": motion_id}, timeout=budget)
                        if not isinstance(task, dict) or task.get("id") != motion_id:
                            return outcome("unknown", "Motion identity mismatch")
                        status = task.get("status")
                        if status in ("succeeded", "aborted", "cancelled"):
                            return outcome(status, task.get("error", ""), task)
                        if status not in ("queued", "running"):
                            return outcome("unknown", "Unrecognized motion state")
                        detail = "Motion still pending at the deadline"
                except (OSError, RosControlUnavailable) as exc:
                    interrupted_reads += 1
                    detail = str(exc)
                except (RuntimeError, KeyError, ValueError, TypeError) as exc:
                    # A changed dispatcher, expired result or unrecognized reply
                    # must not fall through to a different controller or goal.
                    return outcome("unknown", str(exc))
                time.sleep(max(0, min(poll_interval, deadline - time.monotonic())))
        return outcome("unknown", detail)

    def record_result(self, receipt, stream, *, timeout=10.0):
        """Observe a submit_* receipt and append one token-free JSON line. Never replay."""
        if not isinstance(receipt, dict) or "server_instance" not in receipt:
            raise ValueError("Expected an original submission receipt")
        entry = dict(
            timestamp_ns=time.time_ns(),
            server_instance=receipt["server_instance"],
            request_id=receipt.get("request_id"),
            motion_id=receipt.get("motion_id"),
            submission=receipt.get("status"),
        )
        try:
            result = self.wait_result(receipt, timeout=timeout)
        except (OSError, RuntimeError) as exc:
            entry.update(status="unknown", observation_error=type(exc).__name__)
        else:
            entry.update(
                status=result["status"],
                motion_id=result.get("motion_id"),
                interrupted_reads=result["interrupted_reads"],
                firmware_status=(result.get("motion") or {}).get("firmware_status"),
            )
        stream.write(json.dumps(entry, allow_nan=False) + "\n")
        stream.flush()
        return entry

    def adopt_verified_stop(self, candidate, *, confirmed):
        """Adopt a reviewed disabled measurement. Never enables or moves."""
        if confirmed is not True or not isinstance(candidate, dict):
            raise RuntimeError("An explicitly reviewed stop candidate is required")
        info = self.info()
        if (
            "adopt_verified_stop" not in info["capabilities"]
            or candidate.get("instance_id") != info["instance_id"]
        ):
            raise RuntimeError("Controller does not match the reviewed stop")
        return self._rpc(
            "hold_reference",
            dict(action="adopt_verified_stop", candidate=candidate, confirmed=True),
        )

    def move_wide_joint(self, axis, position, *, start_state, speed_j=None, acc_j=None):
        """Submit one absolute SI target from a reviewed, enabled query_state() snapshot.

        The controller handles its own watchdog. This returns admission,
        not arrival. Read motion(id) or wait for the measured terminal result.
        """
        if not self.server_instance:
            self.info()
        # The toolkit pins a ROS dispatcher UUID, distinct from the application
        # instance published by info() and the robot state topic.
        # A failed preflight is not a lost motion reply. Keep its request ID
        # separate from the writer, even when the info read itself times out.
        with self.scoped() as reader:
            reader.server_instance = self.server_instance
            info = reader.info()
        s = start_state
        if (
            not isinstance(s, dict)
            or info.get("model") != "Dobot M1 Pro"
            or "wide_joint" not in info.get("capabilities", [])
            or s.get("instance_id") != info["instance_id"]
            or s.get("backend") != "hardware"
            or not (s.get("command_ready") or s.get("attach_pending"))
            or not s.get("wide_joint")
            or not (
                s.get("wide_anchor") or (s.get("attach_pending") and s["wide_joint"].get("anchor"))
            )
        ):
            raise RuntimeError("Expected an enabled snapshot from this M1 Pro controller")
        body = dict(
            axis=axis,
            position=position,
            anchor=s.get("wide_anchor") or s["wide_joint"]["anchor"],
            start=s["positions"],
            frames_revision=s["frames"]["revision"],
            feedback_generation=s["feedback_generation"],
        )
        if speed_j is not None:
            if type(speed_j) is not int or speed_j < 1:
                raise ValueError("Expected a positive integer SpeedJ ratio")
            if "wide_joint_speed" not in info["capabilities"]:
                raise RuntimeError("Controller does not support selecting a motion speed")
            body["speed_j"] = speed_j
        if acc_j is not None:
            body["acc_j"] = acc_j
        return self._rpc("movej", {"wide": body})
