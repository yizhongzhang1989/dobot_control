"""Native single-axis MoveJog operation, scoped to one button press."""

import time

from . import admission, jog as native, point


class JogControl:
    def _jog(self, jog):
        if not self.jog_allowed or not isinstance(jog, dict):
            raise RuntimeError("本实例未开启原生点动")
        if set(jog) == {"finish"}:
            key = jog["finish"]
            if not isinstance(key, str) or not key:
                raise ValueError("无效的点动编号")
            stream = self.jog_session
            if stream and stream["id"] == key and not stream["ending"]:
                stream.update(ending=True, end_time=time.monotonic())
                admission.update_jog(self.transport, stream, stream["values"], release=True)
            return dict(accepted=True, streaming=stream is not None)
        if set(jog) != {"id", "axis", "start", "begin", "stamp_ms"}:
            raise ValueError("点动请求格式错误")
        name, axis = jog["id"], jog["axis"]
        stamp = jog["stamp_ms"]
        now = time.monotonic()
        if (
            not isinstance(name, str)
            or not 1 <= len(name) <= 64
            or type(stamp) is not int
            or not 0 <= (age := time.time() - stamp / 1000) < native.TIMEOUT
        ):
            raise ValueError("无效或迟到的点动输入")
        state = self._ready()
        if (
            jog["start"] != list(point.identity(state))
            or state["frames"]["tcp"]["active"] != "flange"
            or not (self.armed or state.get("attach_pending"))
            or state["feedback_frozen"]
            or state["feedback_age"] >= 0.12
            or native.setup_issue(
                state, transition=bool(self.jog_session and self.jog_session.get("jog_axis"))
            )
            or self.parameters.values["motion.step_scale"] != 1.0
        ):
            raise RuntimeError("请核实点动起点、空闲状态、法兰及实时反馈")
        if self.jog_session is None:
            if jog["begin"] is not True or self.active:
                raise RuntimeError("点动已结束，请松开后再按")
            hold = state["wide_joint"]["held"]
            goal, *_ = native.review(axis, hold, self.workspace)
            if state.get("attach_pending"):
                self._arm(state)
            cancel = admission.cancel_generation()
            self.transport.select(None)
            self.transport.select(self.transport.position_controller)
            self._require()
            ticket = admission.begin_jog(self.transport, axis, hold, cancel)
            self._generation += 1
            self.jog_session = dict(
                kind="jog",
                id=name,
                jog_axis=axis,
                ticket=ticket,
                values=hold,
                goal=goal,
                cancel_epoch=cancel,
                stamp=stamp,
                ending=False,
                time=time.monotonic(),
            )
        else:
            stream = self.jog_session
            if (
                stream.get("jog_axis") != axis
                or stream.get("id") != name
                or jog["begin"] is not False
                or stream["ending"]
                or stamp <= stream["stamp"]
                or now - stream["time"] >= native.TIMEOUT
            ):
                raise RuntimeError("点动已过期或方向不匹配，请松开后再按")
            task = state.get("firmware_motion") or {}
            if task.get("id") == stream["ticket"] and task.get("stopping"):
                return dict(accepted=True, streaming=False, generation=self._generation)
            goal = stream["goal"]
            admission.update_jog(
                self.transport, stream, goal, valid_until=now + native.TIMEOUT - age
            )
            self._require()
            self.transport.position(goal)
            stream.update(values=goal, stamp=stamp, time=now)
        return dict(accepted=True, streaming=True, generation=self._generation)

    def _advance_jog(self, now, data):
        stream = self.jog_session
        task = data.get("firmware_motion") or {}
        if task.get("id") == stream["ticket"]:
            if task["status"] == "succeeded":
                self.jog_session = None
                self._generation += 1
                self._event(f"{task['jog_axis']} 点动已结束")
                return
            if task["status"] != "tracking":
                raise RuntimeError(task.get("error") or "点动异常结束")
        if not stream["ending"] and now - stream["time"] >= 0.2:
            # The independent driver expiry also closes on loss of this process.
            stream.update(ending=True, end_time=now)
        if stream["ending"]:
            if now - stream["end_time"] > 4:
                raise RuntimeError("点动停止未确认")
        elif now - stream["time"] >= 0.008:
            self.transport.position(stream["values"])
