"""Loopback HTTP / WebSocket adapter. All control and configuration terminate in ROS."""

import asyncio
import base64
import re
import time
from importlib.resources import files

from aiohttp import web
from robot_application_toolkit.control_transport import finite_json

from .tcp_gateway import TcpGateway


ROUTES = {
    "enable": "enable",
    "disable": "disable",
    "stop": "stop",
    "clear-fault": "clear_fault",
    "control/adopt-stop": "hold_reference",
    "movej": "movej",
    "wide-joint": "wide_joint",
    "movel": "movel",
    "movec": "movec",
    "settings": "configure_settings",
    "settings/save": "save_settings",
    "settings/restore": "restore_settings",
    "frames": "configure_frames",
    "preview": "preview_cartesian_path",
    "calibration/apply": "apply_calibration",
    **{
        "calibration/" + action: "start_calibration"
        for action in ("begin", "capture", "remove", "solve", "cancel", "save")
    },
    "trajectory": "trajectory",
    "jog": "native_jog",
}


def _packet_age(state):
    age = state.get("feedback_age")
    if age is None or not state.get("feedback_frozen"):
        return age
    # Only subtract the frozen interval already verified by the native reader.
    # Time in DDS, HTTP and the browser still counts against the transport limit.
    elapsed = (state.get("feedback_clock") or {}).get("freeze_ms", 0)
    return max(0.0, age - elapsed / 1000) if 0 < elapsed <= 500 else age


def _feedback(client):
    """During a controller switch, read a fresh snapshot from the pinned ROS service.

    A stale subscription is not evidence of failed hardware, nor permission to
    keep showing cached values. Only the state read can take this second path.
    """
    try:
        state = client.state()
    except RuntimeError:
        if not client.server_instance:
            raise
    else:
        if (
            not state.get("connected")
            or not client.server_instance
            or ((age := _packet_age(state)) is not None and 0 <= age < 0.14)
        ):
            return state
    current = client.query_state()
    if current.get("connected") and ((age := _packet_age(current)) is None or not 0 <= age < 0.2):
        raise RuntimeError("Live controller feedback is stale")
    return current


def create_app(robot, *, allow_motion=False):
    app = web.Application(client_max_size=262144)
    resources = files("dobot_control")
    verified_instance = None
    tcp = TcpGateway(robot, _feedback)

    def information(client):
        nonlocal verified_instance
        info = client.info()
        info["state_stream"] = "/ws/state"
        info["joint_preview"] = "/api/joint-preview"
        info["flange_preview"] = "/api/flange-preview"
        info["dashboard_tcp_transport"] = "moveit_sequence"
        if info.get("model") != "Dobot M1 Pro" or info.get("control_framework") != "ros2_control":
            raise RuntimeError("Expected M1 Pro ros2_control application")
        info["dashboard_writable"] = not info["read_only"] and (
            info["backend"] == "sim" or (info["backend"] == "hardware" and allow_motion)
        )
        if info["dashboard_writable"]:
            if verified_instance is not None and client.server_instance != verified_instance:
                raise RuntimeError("Controller instance changed; reconnect the dashboard")
            verified_instance = client.server_instance
        return info

    def mutate(operation, payload):
        if not isinstance(payload, dict):
            raise ValueError("Expected a JSON object")
        finite_json(payload)
        with robot.scoped() as client:
            client.server_instance = verified_instance or robot.server_instance
            # A stop must not wait behind a slow enable or require a fresh
            # sample. Pin it to a previously verified writable service only.
            if operation in ("stop", "disable") and verified_instance:
                if payload:
                    raise ValueError("停止和失能不接受运动参数")
                tcp.cancel_active()
                return client.stop() if operation == "stop" else client.disable()
            if operation == "native_jog" and verified_instance and set(payload) == {"finish_drag"}:
                return client._rpc("movej", {"jog": {"finish": payload["finish_drag"]}})
            info = information(client)
            if not info["dashboard_writable"]:
                raise PermissionError("Dashboard is read-only")
            if operation != "stop" and info["instance_id"] != _feedback(client)["instance_id"]:
                raise RuntimeError("ROS state and control instance differ")
            if operation == "clear_fault":
                if "clear_fault" not in info["capabilities"] or info["backend"] != "hardware":
                    raise PermissionError("当前控制器不支持清除故障")
                if set(payload) != {"review", "confirmed"} or payload["confirmed"] is not True:
                    raise ValueError("需要核对故障并确认现场已静止")
                return client.clear_fault(**payload)
            if operation == "enable":
                confirmed = payload.pop("workspace_confirmed", False)
                if info["backend"] == "hardware" and confirmed is not True:
                    raise PermissionError("Confirm the workspace before enabling hardware")
            if operation == "native_jog":
                if "native_jog" not in info["capabilities"] or set(payload) != {"jog"}:
                    raise PermissionError("未开启原生点动")
                return client._rpc("movej", payload)
            if operation == "wide_joint":
                if "wide_joint" not in info["capabilities"] or info["backend"] != "hardware":
                    raise PermissionError("This instance has no wide travel authorization")
                return client._rpc("movej", {"wide": payload})
            if operation in ("movel", "movec"):
                if operation != "movel" or set(payload) != {"point_id"}:
                    raise ValueError("TCP 运动统一使用标准序列预检及原预检编号执行")
                return tcp.execute(payload["point_id"], info, client)
            if operation == "movej" and "point_id" in payload:
                if "point_motion" not in info["capabilities"] or set(payload) != {"point_id"}:
                    raise PermissionError("需要生效的路径预检")
                return client._rpc(operation, payload)
            if operation == "hold_reference":
                if "adopt_verified_stop" not in info["capabilities"] or set(payload) != {
                    "candidate",
                    "confirmed",
                }:
                    raise PermissionError("Verified stop adoption unavailable")
                return client._rpc("hold_reference", dict(action="adopt_verified_stop", **payload))
            if operation in ("save_settings", "start_calibration", "apply_calibration"):
                return client._rpc(operation, payload)
            if operation in ("configure_settings", "configure_frames", "restore_settings"):
                if type(payload.get("revision")) is not int:
                    raise ValueError("Current configuration revision is required")
            return getattr(client, operation)(**payload)

    async def resource(request):
        if request.path == "/robot/model.urdf":
            return web.Response(
                body=resources.joinpath("assets/model/m1pro.urdf").read_bytes(),
                content_type="application/xml",
            )
        if "mesh" in request.match_info:
            name = request.match_info["mesh"]
            if name not in {"base_link.STL", "Link1.STL", "Link2.STL", "Link3.STL", "Link4.STL"}:
                raise web.HTTPNotFound()
            return web.Response(
                body=resources.joinpath("assets/model/meshes", name).read_bytes(),
                content_type="model/stl",
                headers={"Cache-Control": "no-cache"},
            )
        filename = request.match_info["filename"]
        if not re.fullmatch(r"[a-zA-Z0-9._-]+\.(?:js|txt|css)", filename):
            raise web.HTTPNotFound()
        path = resources.joinpath("web_assets", filename)
        if not path.is_file():
            raise web.HTTPNotFound()
        media = {"css": "text/css", "js": "application/javascript", "txt": "text/plain"}[
            filename.split(".")[-1]
        ]
        return web.Response(
            body=path.read_bytes(), content_type=media, headers={"Cache-Control": "no-cache"}
        )

    def read_operation(name, key=None):
        if name == "state":
            return _feedback(robot)
        if name == "info":
            return information(robot)
        if name == "diagnostics":
            state = _feedback(robot)
            return dict(
                state=state,
                info=information(robot),
                settings=robot.settings(),
                frames=robot.frames(),
                controllers=state.get("controllers", {}),
                events=state.get("events", []),
            )
        if name == "calibration":
            return robot._rpc("calibration")
        if name == "motion":
            return robot.motion(key)
        return getattr(robot, name)()

    async def download(request):
        job_id, name = request.match_info["job_id"], request.match_info["file"]
        if not re.fullmatch("[a-f0-9]{32}", job_id) or name not in ("report.json", "samples.csv"):
            raise web.HTTPNotFound()
        try:
            result = await asyncio.to_thread(
                robot._rpc, "calibration_file", dict(job_id=job_id, name=name)
            )
            if result["name"] != name:
                raise ValueError("Wrong calibration artifact")
            return web.Response(
                body=base64.b64decode(result["base64"], validate=True),
                content_type="text/csv" if name.endswith(".csv") else "application/json",
                headers={
                    "Content-Disposition": 'attachment; filename="' + name + '"',
                    "Cache-Control": "no-store",
                },
            )
        except (KeyError, RuntimeError, OSError, ValueError) as exc:
            return web.json_response({"detail": str(exc)}, status=409)

    async def index(request):
        return web.Response(
            text=files("dobot_control").joinpath("dashboard.html").read_text(),
            content_type="text/html",
            headers={"Cache-Control": "no-store"},
        )

    def check_origin(request):
        port = request.transport.get_extra_info("sockname")[1]
        valid = {f"127.0.0.1:{port}", f"localhost:{port}"}
        if request.host not in valid or request.headers.get("Origin") not in (
            None,
            "http://" + request.host,
        ):
            raise web.HTTPForbidden(text="loopback origin required")

    async def read(request):
        name = request.match_info["name"]
        try:
            data = await asyncio.to_thread(read_operation, name, request.match_info.get("id"))
            if name == "state":
                data["web_sent_ms"] = time.time() * 1000
            return web.json_response(data, headers={"Cache-Control": "no-store"})
        except (ValueError, RuntimeError, OSError) as exc:
            return web.json_response({"detail": str(exc)}, status=409)

    async def inspect_preview(request):
        check_origin(request)
        if request.content_type != "application/json":
            raise web.HTTPUnsupportedMediaType()
        try:
            payload = await request.json()
            if request.path == "/api/point-preview":
                if not isinstance(payload, dict):
                    raise ValueError("需要目标和速度")
                finite_json(payload)
                if "pose" in payload:
                    with robot.scoped() as client:
                        client.server_instance = verified_instance or robot.server_instance
                        info = await asyncio.to_thread(information, client)
                        result = await asyncio.to_thread(tcp.preview, payload, info, client)
                    return web.json_response(result, headers={"Cache-Control": "no-store"})
                result = await asyncio.to_thread(
                    robot._rpc, "preview_cartesian_path", {"point_target": payload}
                )
                return web.json_response(result, headers={"Cache-Control": "no-store"})
            flange = request.path == "/api/flange-preview"
            key = "xyzr_si" if flange else "waypoints"
            if not isinstance(payload, dict) or set(payload) != {key}:
                raise ValueError(f"Expected only {key}")
            finite_json(payload)

            data = await asyncio.to_thread(robot._rpc, "preview_cartesian_path", payload)
            return web.json_response(data, headers={"Cache-Control": "no-store"})
        except (TypeError, ValueError, OverflowError, RuntimeError, OSError) as exc:
            return web.json_response({"detail": str(exc)}, status=409)

    async def tcp_session(request):
        check_origin(request)
        try:
            operation = request.match_info.get("operation")
            if operation:
                if request.content_type != "application/json":
                    raise web.HTTPUnsupportedMediaType()
                if await request.json() != {}:
                    raise ValueError("动作查询、心跳和取消不接受新运动目标")
            result = await asyncio.to_thread(
                tcp.get,
                request.match_info["plan_id"],
                pulse=operation == "heartbeat",
                cancel=operation == "cancel",
            )
            return web.json_response(result, headers={"Cache-Control": "no-store"})
        except (ValueError, RuntimeError, OSError) as exc:
            return web.json_response({"detail": str(exc)}, status=409)

    async def close_tcp(_):
        await asyncio.to_thread(tcp.close)

    app.on_cleanup.append(close_tcp)

    async def write(request):
        check_origin(request)
        operation = ROUTES.get(request.match_info["path"])
        if not operation:
            raise web.HTTPNotFound()
        if request.content_type != "application/json":
            raise web.HTTPUnsupportedMediaType()
        try:
            payload = await request.json() if request.can_read_body else {}
            if operation == "start_calibration":
                if not isinstance(payload, dict) or "action" in payload:
                    raise ValueError("The URL selects the calibration action")
                payload["action"] = request.match_info["path"].split("/")[-1]
            result = await asyncio.to_thread(mutate, operation, payload)
            return web.json_response(result)
        except PermissionError as exc:
            return web.json_response({"detail": str(exc)}, status=403)
        except (TypeError, ValueError, OverflowError) as exc:
            return web.json_response({"detail": str(exc)}, status=422)
        except (RuntimeError, OSError) as exc:
            return web.json_response({"detail": str(exc)}, status=409)

    async def states(request):
        check_origin(request)
        # This loopback state channel does not need deflate. In-flight async
        # compression can otherwise outlive cancellation on a closing socket.
        ws = web.WebSocketResponse(heartbeat=10, compress=False)
        await ws.prepare(request)

        async def publish():
            try:
                last = None
                while not ws.closed:
                    s = await asyncio.to_thread(_feedback, robot)
                    stamp = (s.get("instance_id"), s.get("timestamp"))
                    if stamp != last:
                        last = stamp
                        s["web_sent_ms"] = time.time() * 1000
                        await ws.send_json(s)
                    await asyncio.sleep(0.012)
            except (RuntimeError, OSError):
                # Never keep publishing a cached last good sample.
                await ws.close(code=1011, message=b"state unavailable")

        sender = asyncio.create_task(publish())
        try:
            async for _ in ws:
                await ws.close(code=1008, message=b"state is output only")
        finally:
            sender.cancel()
            await asyncio.gather(sender, return_exceptions=True)
        return ws

    app.router.add_get("/", index)
    app.router.add_get("/web_assets/{filename}", resource)
    app.router.add_get("/robot/model.urdf", resource)
    app.router.add_get("/robot/meshes/{mesh}", resource)
    app.router.add_get("/api/calibration/{job_id}/files/{file}", download)
    app.router.add_get("/api/{name:info|frames|state|settings|calibration|diagnostics}", read)
    app.router.add_get("/api/{name:motion}s/{id}", read)
    app.router.add_post("/api/joint-preview", inspect_preview)
    app.router.add_post("/api/point-preview", inspect_preview)
    app.router.add_post("/api/flange-preview", inspect_preview)
    app.router.add_get("/api/tcp-sequences/{plan_id}", tcp_session)
    app.router.add_post("/api/tcp-sequences/{plan_id}/{operation:heartbeat|cancel}", tcp_session)
    app.router.add_post("/api/{path:.*}", write)
    app.router.add_get("/ws/state", states)
    return app


def run(robot, port, *, allow_motion=False):
    if not 1 <= port <= 65535:
        raise ValueError("dashboard_port must be in 1..65535")
    web.run_app(
        create_app(robot, allow_motion=allow_motion),
        host="127.0.0.1",
        port=port,
        access_log=None,
        shutdown_timeout=1.0,
    )


def main():
    """Independent ROS client. Its exit does not own the control service."""
    import argparse
    from rclpy.utilities import remove_ros_args
    from .client import M1RosClient

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", choices=["127.0.0.1"], default="127.0.0.1")
    parser.add_argument("--namespace", default="/dobot")
    parser.add_argument("--allow-motion", action="store_true")
    parser.add_argument("--port", type=int, default=8096)
    args = parser.parse_args(remove_ros_args()[1:])
    namespace = "/" + args.namespace.strip("/")
    with M1RosClient(
        namespace, node_name="dashboard", node_namespace=namespace, timeout=5.0
    ) as client:
        run(client, args.port, allow_motion=args.allow_motion)


if __name__ == "__main__":
    main()
