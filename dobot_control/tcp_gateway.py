"""8096 preview/session adapter for the shared standard MoveIt sequence client.

No Cartesian RPC or hardware connection is used here. A consumed preview keeps
its original action receipt, including when the HTTP admission reply is lost.
"""

import copy
import math
import threading
import time
import uuid
from collections import OrderedDict

from robot_application_toolkit.cartesian_request import single_tcp_request
from robot_application_toolkit.moveit_client import MoveItSequenceClient
from robot_application_toolkit.motion_planning import matrix_pose, pose_matrix
from robot_application_toolkit.sequence_capabilities import sequence_endpoint, validate_profile

from . import point, wide


class TcpGateway:
    def __init__(self, robot, feedback):
        self.robot, self.feedback = robot, feedback
        self.lock = threading.RLock()
        self.plans = OrderedDict()
        self.runs = OrderedDict()
        self.client = None
        self.binding = None
        self.closed = False

    def _transport(self, info):
        profile = validate_profile(info.get("moveit_sequence"), len(info["joint_names"]))
        binding = (info["instance_id"], profile)
        with self.lock:
            if self.closed:
                raise RuntimeError("TCP 网关正在退出")
            if self.binding is not None and self.binding[0] != binding[0]:
                raise RuntimeError("控制器实例已改变，请重新连接控制台")
            if self.binding is not None and self.binding != binding:
                if any(not run["terminal"] for run in self.runs.values()):
                    raise RuntimeError("动作尚未结束，序列能力却发生变化，请核实控制器")
                self.client.close()
                self.client = None
                self.plans.clear()
            if self.client is None:
                self.client = MoveItSequenceClient(
                    self.robot._node,
                    planning_service=sequence_endpoint(
                        self.robot.namespace, profile["planning_service"]
                    ),
                    sequence_action=sequence_endpoint(
                        self.robot.namespace, profile["sequence_action"]
                    ),
                )
                self.binding = copy.deepcopy(binding)
            return self.client, profile

    def preview(self, payload, info, observer):
        if set(payload) - {"pose", "frame", "speed_j", "acc_l", "via"} or "pose" not in payload:
            raise ValueError("TCP 预检需要 pose、frame、speed_j 和可选 acc_l/via")
        client, profile = self._transport(info)
        state = self.feedback(observer)
        if issue := point.review_issue(state, 0.12):
            raise RuntimeError(issue)
        frame = payload.get("frame", "base")
        if frame not in ("base", "reference"):
            raise ValueError("TCP 参考系必须为 base 或 reference")
        speed, acceleration = payload.get("speed_j"), payload.get("acc_l")
        if type(speed) is not int or not 1 <= speed <= 100:
            raise ValueError("TCP 速度必须为 1–100% 的整数")
        frames = state["frames"]
        target = pose_matrix(payload["pose"])
        if frame == "reference":
            target = pose_matrix(frames["reference"]) @ target
        # Resolve the existing direction-dependent default without changing
        # the selected manual value or the controller's global override.
        if acceleration is None:
            start_pose = state.get(profile.get("start_pose_field", "tcp_pose"))
            if not start_pose:
                raise RuntimeError("缺少与实测关节一致的 TCP 起点")
            dz = target[2, 3] - start_pose["position"][2]
            direction = (
                "horizontal" if abs(dz) <= wide.HOLD_NOISE[2] else ("up" if dz > 0 else "down")
            )
            limits = info.get("tcp_sequence_limits") or info["point_limits"]
            acceleration = limits["linear_directions"][direction]["default_acc_l"]
        if type(acceleration) is not int or not 1 <= acceleration <= 100:
            raise ValueError("TCP 加速度必须为 1–100% 的整数")
        start = state["positions"]
        sequence = single_tcp_request(
            profile,
            info["joint_names"],
            start,
            payload["pose"],
            frames["tool"],
            velocity=speed / 100,
            acceleration=acceleration / 100,
            reference=frames["reference"] if frame == "reference" else None,
            via=payload.get("via"),
        )
        if not client.ready(2):
            raise RuntimeError("标准 MoveIt 序列预检/执行接口未就绪")
        response = client.preview(sequence.message())
        if response.error_code.val != 1:
            raise RuntimeError(client.preview_failure(response))
        current = self.feedback(observer)
        if point.identity(current) != point.identity(state):
            raise RuntimeError("预检期间控制器或坐标发生改变，请重新核对")
        path = []
        for trajectory in response.planned_trajectories:
            joint = trajectory.joint_trajectory
            if list(joint.joint_names) != info["joint_names"]:
                raise RuntimeError("标准预检返回的关节顺序与设备声明不一致")
            for item in joint.points:
                row = list(item.positions)
                if len(row) != len(start) or not all(math.isfinite(v) for v in row):
                    raise RuntimeError("标准预检返回无效关节路径")
                path.append(row)
        if not path:
            raise RuntimeError("标准预检未返回路径")
        plan_id = uuid.uuid4().hex
        result = dict(
            plan_id=plan_id,
            identity=list(point.identity(state)),
            start=list(start),
            positions=path[-1],
            path=path,
            valid_s=30.0,
            motion_authorized=False,
            interpolation="MovL" if payload.get("via") is None else "Arc",
            speed_j=speed,
            speed_l=speed,
            acc_l=acceleration,
            segments=[dict(positions=path[-1])],
            sequence_profile=profile,
            tool=copy.deepcopy(frames["tcp"]),
            frame=frame,
            target=copy.deepcopy(payload["pose"]),
            tcp_pose=matrix_pose(target),
            collision_checked=profile["collision_checked"],
        )
        with self.lock:
            self.plans[plan_id] = (sequence, copy.deepcopy(result), time.monotonic() + 30)
            while len(self.plans) > 16:
                self.plans.popitem(last=False)
        return result

    def execute(self, plan_id, info, observer):
        client, profile = self._transport(info)
        state = self.feedback(observer)
        with self.lock:
            if plan_id in self.runs:
                raise RuntimeError("该预检已提交；请按原预检编号查询动作，不要再次执行")
            if any(not r["terminal"] for r in self.runs.values()):
                raise RuntimeError("已有 TCP 动作尚未确认终态，请查询或取消原动作")
            plan = self.plans.get(plan_id)
            if plan is None or time.monotonic() >= plan[2]:
                raise RuntimeError("TCP 预检不存在或已过期，请重新核对")
            sequence, review, _ = plan
            if point.identity(state) != tuple(review["identity"]) or any(
                abs(a - b) > tolerance
                for a, b, tolerance in zip(
                    state["positions"], review["start"], profile["start_tolerances"], strict=True
                )
            ):
                raise RuntimeError("TCP 预检起点、坐标或控制器已改变")
            if issue := point.review_issue(state, 0.12):
                raise RuntimeError(issue)
            if not state["enabled"] or not (
                state["command_ready"] or state.get("attach_pending") or info["backend"] == "sim"
            ):
                raise RuntimeError("机器人尚未使能或尚未达到可接入的空闲状态")
            # Consume before submission. An exception cannot make this plan
            # executable again, even if transport admission is uncertain.
            del self.plans[plan_id]
            receipt = client.execute(sequence.message())
            record = dict(
                plan_id=plan_id,
                id=receipt.id,
                status="running",
                terminal=False,
                stop_confirmed=False,
                error="",
                request=review,
                action_status=None,
                action_code=None,
                completed=[],
            )
            run = dict(
                record=record,
                receipt=receipt,
                terminal=False,
                deadline=time.monotonic() + 1.5,
                instance=state["instance_id"],
                server_instance=observer.server_instance,
            )
            self.runs[plan_id] = run
            while len(self.runs) > 128:
                self.runs.popitem(last=False)
            worker = threading.Thread(target=self._monitor, args=(run,), daemon=True)
            run["worker"] = worker
            worker.start()
            return copy.deepcopy(record)

    def get(self, plan_id, *, pulse=False, cancel=False):
        with self.lock:
            run = self.runs.get(plan_id)
            if run is None:
                raise ValueError("尚无该预检对应的执行记录；不能据此自动重发")
            if cancel and not run["terminal"]:
                run["receipt"].cancel()
                run["record"]["status"] = "stopping"
            if pulse and not self.closed and not run["terminal"]:
                # A late browser heartbeat cannot revive an expired producer.
                if time.monotonic() < run["deadline"] and not run["receipt"].cancel_requested:
                    run["deadline"] = time.monotonic() + 1.5
            return copy.deepcopy(run["record"])

    def cancel_active(self):
        with self.lock:
            for run in self.runs.values():
                if not run["terminal"]:
                    run["receipt"].cancel()
                    run["record"]["status"] = "stopping"

    def _monitor(self, run):
        receipt = run["receipt"]
        began = time.monotonic()
        result = None
        while True:
            with self.lock:
                if not receipt.cancel_requested and (
                    self.closed
                    or time.monotonic() >= run["deadline"]
                    or time.monotonic() - began >= 190
                ):
                    receipt.cancel()
                    run["record"].update(
                        status="stopping", error="页面失联、网关退出或执行超时；已请求取消原动作"
                    )
            try:
                result = result or receipt.wait(0.1)
                if result.status not in (4, 5, 6):
                    result = None
                    raise RuntimeError("原动作终态未知；保留 UUID，禁止重发")
                code = result.result.response.error_code.val
                with self.lock:
                    run["record"].update(action_status=result.status, action_code=code)
                with self.robot.scoped() as observer:
                    observer.server_instance = run["server_instance"]
                    evidence = observer.motion(receipt.id)
                    # The action result can overtake the periodic state topic.
                    # Read the pinned controller after its terminal receipt;
                    # a fresh but older subscription frame is insufficient.
                    state = observer.query_state()
                    if state["instance_id"] != run["instance"]:
                        raise RuntimeError("机器人实例已改变，不能用新实例确认原动作")
                graph = state["ros2_control"]
                held = (
                    evidence.get("stop_confirmed") is True
                    and state["connected"]
                    and not (
                        state.get("motion")
                        or state["stop_unconfirmed"]
                        or any(graph[k] for k in ("armed", "claimed", "stopping"))
                    )
                )
                success = result.status == 4 and code == 1 and evidence["status"] == "succeeded"
                records = evidence["completed"]
                error = "" if success else receipt.failure_reason(result)
                if success and (len(records) != 1 or not records[0].get("endpoint_observed")):
                    success = False
                    error = "标准动作成功但缺少单段实际到位证据"
                if not held:
                    success = False
                    error = (
                        error + "；" if error else ""
                    ) + "原动作已结束，但保持与控制权释放尚未确认"
                with self.lock:
                    run["record"].update(
                        status="succeeded"
                        if success
                        else ("cancelled" if result.status == 5 and held else "aborted"),
                        terminal=True,
                        stop_confirmed=held,
                        error=error,
                        completed=records,
                        action_status=result.status,
                        action_code=code,
                    )
                    run["terminal"] = True
                return
            except TimeoutError:
                continue
            except (RuntimeError, ValueError, OSError) as exc:
                with self.lock:
                    rejected = receipt.handle is not None and not receipt.handle.accepted
                    failed = result is not None and result.status in (5, 6)
                    detail = str(exc)
                    if failed:
                        detail = receipt.failure_reason(result) + "；停止/实测查询：" + detail
                    run["record"].update(
                        status="rejected" if rejected else ("aborted" if failed else "unknown"),
                        error=detail,
                        terminal=rejected or failed,
                    )
                    run["terminal"] = rejected or failed
                if rejected or failed:
                    return
                # Keep observing the original UUID; no new goal or motion RPC.
                if self.closed:
                    return
                time.sleep(0.1)

    def close(self):
        with self.lock:
            self.closed = True
        self.cancel_active()
        for run in list(self.runs.values()):
            run["worker"].join(3)
        if self.client is not None:
            self.client.close()
