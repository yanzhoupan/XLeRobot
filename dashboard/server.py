#!/usr/bin/env python3
"""XLeRobot bring-up dashboard.

A small, single-process web console for the real robot: three camera streams,
per-joint position / range, manual joint moves, base control, E-stop and a log.
It talks to the two servo boards through the installed `lerobot_robot_xlerobot`
plugin, or to a built-in simulator with ``--demo``.

The Calibration tab is served by :mod:`calibration` over the same ``/ws``
socket (``cal.*`` commands, 2 Hz ``cal.motors`` pushes) and by the ``/static``
mount.  ``--cal-sim`` (or ``--demo``) connects a synthetic board A so the tab
works without hardware; ``cal.export`` then writes a ``*.sim.json`` file and
leaves the real LeRobot calibration untouched.

Run it with the LeRobot environment:

    ~/miniforge3/envs/xlerobot/bin/python dashboard/server.py --demo
    ~/miniforge3/envs/xlerobot/bin/python dashboard/server.py --cal-sim --port 8092
    ~/miniforge3/envs/xlerobot/bin/python dashboard/server.py \
        --port1 /dev/cu.usbmodemAAA --port2 /dev/cu.usbmodemBBB --auto-connect

Then open http://127.0.0.1:8090
"""

from __future__ import annotations

import argparse
import asyncio
import fcntl
import ipaddress
import json
import os
import socket
import subprocess
from contextlib import asynccontextmanager
import sys
import threading
import time
from pathlib import Path
from urllib.parse import urlparse

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE / ".pydeps"))   # fastapi/uvicorn live here
sys.path.insert(0, str(HERE))

import uvicorn  # noqa: E402
from fastapi import FastAPI, Request, WebSocket, WebSocketDisconnect  # noqa: E402
from fastapi.responses import FileResponse, JSONResponse, Response, StreamingResponse  # noqa: E402
from fastapi.staticfiles import StaticFiles  # noqa: E402

import scene as scene_mod  # noqa: E402

from backend import (
    camera_inventory,
    builtin_camera_indices,  # noqa: E402
    CONTROL_HZ, CameraManager, DemoBackend, RealBackend,
    calibration_candidates, list_serial_ports, resolve_calibration, scan_cameras,
)
from calibration import CalibrationService  # noqa: E402

STATIC_DIR = HERE / "static"
INDEX = STATIC_DIR / "index.html"
CAL_PUSH_HZ = 2.0


def _local_origin_hosts() -> frozenset[str]:
    """This machine's own names, for same-origin WebSocket checks.

    The dashboard is meant to be opened from the robot's LAN address
    (http://xlerobot.local:8090), not only from loopback, so the allow-list
    has to cover the host name as well as the loopback aliases.
    """
    hosts = {"127.0.0.1", "localhost", "::1", ""}
    try:
        name = socket.gethostname().lower()
    except Exception:
        return frozenset(hosts)
    if name:
        hosts.add(name)
        hosts.add(f"{name}.local")
    try:
        fqdn = socket.getfqdn().lower()
        if fqdn:
            hosts.add(fqdn)
    except Exception:
        pass
    try:
        for ip in socket.gethostbyname_ex(name)[2]:
            hosts.add(ip.lower())
    except Exception:
        pass
    return frozenset(hosts)


_WS_ORIGIN_HOSTS = _local_origin_hosts()


def _is_local_host(host: str) -> bool:
    """Loopback, this machine's names, private/LAN literals, and *.local."""
    if not host:
        return True
    if host in _WS_ORIGIN_HOSTS:
        return True
    if host.endswith(".local"):
        # Reserved for mDNS; no public site can hold a name in this suffix.
        return True
    try:
        ip = ipaddress.ip_address(host)
    except ValueError:
        return False
    return ip.is_loopback or ip.is_private or ip.is_link_local


def _ws_origin_allowed(origin: str | None) -> bool:
    """Only pages served from this machine's own addresses may use /ws (P2-4).

    Browsers always send an ``Origin`` header for WebSockets; non-browser
    clients (python websockets, curl) send none.  A cross-site WebSocket
    attempt carries the *attacker's* origin, which is neither a private
    address nor a ``.local`` name, so it is still rejected here.
    """
    if not origin:
        return True
    try:
        host = (urlparse(str(origin)).hostname or "").lower()
    except ValueError:
        return False
    return _is_local_host(host)


def auto_serial_ports() -> tuple[str, str] | None:
    """自动找出两块舵机板。

    优先用 udev 稳定符号链接（按序列号绑定，插哪个口都对）；没有链接时，
    只有当检测到正好两个串口才敢猜，否则宁可让用户手填，避免把底盘指令
    发到手臂总线上。
    """
    a, b = Path("/dev/xlerobot_a"), Path("/dev/xlerobot_b")
    if a.exists() and b.exists():
        return str(a), str(b)
    ports = sorted(p["device"] for p in list_serial_ports())
    if len(ports) == 2:
        return ports[0], ports[1]
    return None


def parse_cameras(spec: str) -> dict[str, int | str]:
    # Verified on 2026-11-30 with all three USB cameras on separate buses:
    # #2 = Logitech C920 (head), #0/#1 = the two Sunplus wrist cameras.
    # Index order changes when cameras are replugged/rebooted -- re-check with
    # the "扫描相机" button and the HEAD/LEFT/RIGHT index boxes if a feed is wrong.
    out = {"head": 2, "left": 0, "right": 1}
    for part in spec.split(","):
        part = part.strip()
        if not part:
            continue
        name, _, value = part.partition("=")
        key, val = name.strip(), value.strip()
        if key not in out or not val:
            continue
        # 纯数字 = OpenCV 索引；其余 = 设备路径（/dev/v4l/by-path/...）
        out[key] = int(val) if val.isdigit() else val
    return out


class Service:
    """Owns the backend, the cameras, the calibration service and the loops."""

    def __init__(self, demo: bool, cameras: dict[str, int],
                 port1: str | None, port2: str | None, robot_id: str,
                 cal_sim: bool = False) -> None:
        self.demo = demo
        self.backend = DemoBackend() if demo else RealBackend()
        self.cameras = CameraManager(config=cameras, demo=demo)
        self.cal = CalibrationService(sim=cal_sim, robot_id=robot_id)
        self.port1 = port1
        self.port2 = port2
        self.robot_id = robot_id
        self.clients: set[WebSocket] = set()
        # per-connection serialized sender (written/read on the event loop only)
        self._senders: dict[WebSocket, object] = {}
        self.loop: asyncio.AbstractEventLoop | None = None
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._last_state = 0.0
        # 控制循环节拍统计：抖动是动作不平滑的主因，先量化再修。
        self._loop_prev = 0.0
        self._loop_n = 0
        self._loop_sum = 0.0
        self._loop_sumsq = 0.0
        self._loop_worst = 0.0
        self._last_cal_push = 0.0

    # -- lifecycle -------------------------------------------------------
    def start(self) -> None:
        self.cameras.start()
        if self.cal.sim:
            # --cal-sim / --demo: make board A usable immediately so the
            # Calibration tab works without clicking "connect" first.
            try:
                result = self.cal.connect(board="A")
                self.backend.log(f"calibration SIM: {result.get('message', 'connected')}")
            except Exception as exc:  # noqa: BLE001 - never block startup
                self.backend.log(f"calibration SIM connect failed: {exc}", "error")
        self._thread = threading.Thread(target=self._run_loop, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        self.cameras.stop()
        try:
            self.cal.close()
        except Exception:
            pass
        try:
            self.backend.disconnect()
        except Exception:
            pass

    # -- async plumbing --------------------------------------------------
    def emit(self, payload: dict) -> None:
        if self.loop is None:
            return
        asyncio.run_coroutine_threadsafe(self._broadcast(payload), self.loop)

    async def _broadcast(self, payload: dict) -> None:
        if not self.clients:
            return
        dead = []
        for client in list(self.clients):
            sender = self._senders.get(client)
            try:
                if sender is None:
                    await client.send_text(json.dumps(payload))
                else:
                    await sender(payload)   # serialized with command replies
            except Exception:
                dead.append(client)
        for client in dead:
            self.clients.discard(client)

    def loop_stats(self) -> dict:
        """控制循环的节拍统计：抖动是动作不平滑的主因。"""
        n = self._loop_n
        if not n:
            return {"n": 0}
        mean = self._loop_sum / n
        var = max(0.0, self._loop_sumsq / n - mean * mean)
        return {"n": n,
                "mean_ms": round(mean * 1000, 2),
                "std_ms": round(var ** 0.5 * 1000, 2),
                "worst_ms": round(self._loop_worst * 1000, 2),
                "target_ms": round(1000.0 / CONTROL_HZ, 2)}

    def broadcast_state(self) -> None:
        payload = self.backend.state()
        loop = self.loop_stats()
        payload.update({"type": "state", "cameras": self.cameras.status(),
                        "camera_map": dict(self.cameras.config), "loop": loop})
        self.emit(payload)

    # -- control loop ----------------------------------------------------
    def _run_loop(self) -> None:
        period = 1.0 / CONTROL_HZ
        while not self._stop.is_set():
            started = time.monotonic()
            try:
                self.backend.refresh()
                self.backend.tick()
            except Exception as exc:  # never let the loop die
                self.backend.error = f"loop: {type(exc).__name__}: {exc}"
            messages = self.backend.drain_messages()
            for message in messages:
                self.emit({"type": "log", **message})
            now = time.monotonic()
            if now - self._last_state >= 0.10:
                self._last_state = now
                self.broadcast_state()
            # Calibration tab: 2 Hz motor snapshot while a board is connected.
            # poll() reads the bus (or a synthetic board) and skips itself while
            # a slow jog / goto holds the calibration lock.
            if now - self._last_cal_push >= 1.0 / CAL_PUSH_HZ:
                self._last_cal_push = now
                if self.cal.connected:
                    try:
                        self.cal.poll()
                        self.emit(self.cal.motors_payload())
                    except Exception as exc:  # noqa: BLE001 - keep the loop alive
                        self.backend.error = f"cal poll: {type(exc).__name__}: {exc}"
            cycle_end = time.monotonic()
            if self._loop_prev:
                dt = cycle_end - self._loop_prev
                self._loop_n += 1
                self._loop_sum += dt
                self._loop_sumsq += dt * dt
                if dt > self._loop_worst:
                    self._loop_worst = dt
            self._loop_prev = cycle_end
            # 滚动窗口：每 900 个样本（约 30 秒）清零，统计只反映最近的行为
            if self._loop_n >= 900:
                self._loop_n = 0
                self._loop_sum = 0.0
                self._loop_sumsq = 0.0
                self._loop_worst = 0.0

            elapsed = cycle_end - started
            self._stop.wait(max(0.0, period - elapsed))

    # -- commands --------------------------------------------------------
    @staticmethod
    def _arm_result(data: dict, result: dict) -> dict:
        payload = {"type": "arm.result", "id": data.get("id"), **result}
        if data.get("side"):
            payload["side"] = data["side"]
        if not result.get("ok"):
            payload.pop("applied", None)
        return payload

    def _handle_arm(self, data: dict, kind: str) -> dict:
        """Handle one arm.* command; always answer with arm.result + id."""
        # 每条指令自带 side：需要时先切臂，再执行。这样指令本身是自描述的，
        # 不依赖界面先切一个全局开关（顺序错就动错手）。
        side = str(data.get("side") or "").strip().lower()
        if side in ("left", "right") and side != self.backend.arm_side:
            switched = self.backend.set_arm_side(side)
            if not switched.get("ok"):
                return self._arm_result(data, switched)
        if kind == "arm.stop":
            return self._arm_result(data, self.backend.arm_stop())
        try:
            speed_frac = data.get("speed_frac")
            if kind == "arm.move":
                frame = data.get("frame", "base")
                if frame != "base":
                    raise ValueError(f"仅支持 frame=base（收到 {frame!r}）")
                delta = data.get("delta")
                if not isinstance(delta, dict):
                    raise ValueError("delta 必须是 {x,y,z}（单位：米）")
                result = self.backend.move_delta(
                    delta.get("x", 0.0), delta.get("y", 0.0), delta.get("z", 0.0),
                    speed_frac=speed_frac)
            elif kind == "arm.goto":
                frame = data.get("frame", "base")
                if frame != "base":
                    raise ValueError(f"仅支持 frame=base（收到 {frame!r}）")
                target = data.get("target")
                if not isinstance(target, dict):
                    raise ValueError("target 必须是 {x,y,z}（单位：米）")
                for axis in ("x", "y", "z"):
                    if axis not in target:
                        raise ValueError(f"target 缺少 {axis}")
                result = self.backend.move_to_xyz(
                    target["x"], target["y"], target["z"],
                    speed_frac=speed_frac)
            elif kind == "arm.joints":
                targets = data.get("targets")
                if not isinstance(targets, dict):
                    raise ValueError("targets 必须是 {joint: pct} 字典")
                result = self.backend.move_arm_joints(targets, speed_frac=speed_frac)
            elif kind == "arm.gripper":
                if "width_mm" not in data:
                    raise ValueError("缺少 width_mm")
                result = self.backend.set_gripper_width_mm(
                    float(data["width_mm"]), speed_frac=speed_frac)
            elif kind == "arm.roll":
                if "delta_deg" not in data:
                    raise ValueError("缺少 delta_deg")
                result = self.backend.rotate_roll(
                    float(data["delta_deg"]), speed_frac=speed_frac)
            elif kind == "arm.reset":
                result = self.backend.arm_reset()
            else:  # pragma: no cover - guarded by handle()
                raise ValueError(f"未知 arm 指令 {kind!r}")
        except Exception as exc:  # noqa: BLE001 - always answer as arm.result
            result = {"ok": False, "message": f"参数/执行错误: {exc}"}
        payload = self._arm_result(data, result)
        if result.get("ok"):
            payload["arm"] = self.backend.arm_state()
        return payload

    async def handle(self, data: dict) -> list[dict]:
        """Apply one client command; returns extra messages to the sender."""
        kind = data.get("type")
        out: list[dict] = []
        try:
            if kind == "connect":
                if self.demo:
                    out.append({"type": "connect_result", "ok": True,
                                "message": "demo mode"})
                else:
                    port1 = (data.get("port1") or self.port1 or "").strip()
                    port2 = (data.get("port2") or self.port2 or "").strip()
                    known = [p["device"] for p in list_serial_ports()]
                    auto_note = ""
                    if not port1 or not port2:
                        auto = auto_serial_ports()
                        if auto is None:
                            raise RuntimeError(
                                "自动识别不到两块舵机板：A=左臂+头（8 舵机），"
                                "B=右臂+轮（9 舵机）。请在连接面板填写；当前检测到: "
                                f"{known or '无'}")
                        port1, port2 = auto
                        self.port1, self.port2 = port1, port2
                        auto_note = f"（自动识别：A={port1}  B={port2}）"
                    missing = [p for p in (port1, port2)
                               if p not in known and not Path(p).exists()]
                    if missing:
                        raise RuntimeError(
                            f"串口不存在或已掉线: {missing}；当前检测到: {known or '无'}")
                    if self.backend.connected:
                        # 重复点"连接"不该报错：启动时已经自动连上，这里是幂等的
                        out.append({"type": "connect_result", "ok": True,
                                    "message": "已经连接，无需重复操作"})
                    else:
                        await asyncio.to_thread(self.backend.connect, port1, port2,
                                                data.get("robot_id") or self.robot_id)
                        out.append({"type": "connect_result", "ok": True,
                                    "message": "connected" + auto_note})
                self.broadcast_state()
            elif kind == "disconnect":
                await asyncio.to_thread(self.backend.disconnect)
                self.broadcast_state()
            elif kind == "scene.load":
                result = self.backend.load_scene(str(data.get("name") or ""))
                out.append({"type": "log", "level": "info" if result.get("ok") else "error",
                            "msg": (f"场景「{result['name']}」：桌面 "
                                    f"{result['z_table'] * 100:.1f} cm"
                                    if result.get("ok")
                                    else str(result.get("message", "加载失败")))})
                self.broadcast_state()
            elif kind == "set_speed":
                result = self.backend.set_max_joint_rate(data.get("frac"))
                out.append({"type": "log", **(
                    {"level": "info", "msg": f"关节限速 {result['max_joint_frac_per_s'] * 100:.1f}%/s"}
                    if result.get("ok") else
                    {"level": "error", "msg": result.get("message", "设置失败")})})
            elif kind == "set_table_height":
                result = self.backend.set_table_height(data.get("value"))
                if result.get("ok"):
                    msg = {"level": "info",
                           "msg": ("桌面高度约束已关闭" if result.get("table_height_m") is None
                                   else f"桌面高度 {result['table_height_m'] * 100:.1f} cm，"
                                        f"末端最低 {result['min_ee_z'] * 100:.1f} cm")}
                else:
                    msg = {"level": "error", "msg": result.get("message", "设置失败")}
                out.append({"type": "log", **msg})
                self.broadcast_state()
            elif kind == "poweroff":
                # 需要 /etc/polkit-1/rules.d/49-xlerobot-poweroff.rules 授权
                # （只允许 andrew 用户执行 power-off 这一个动作）。
                # 先回一条消息，再延迟 1 秒关机，否则客户端收不到提示。
                out.append({"type": "log", "level": "warn",
                            "msg": "正在关机：等绿灯熄灭后再关闭 C300 电源"})

                def _poweroff() -> None:
                    try:
                        proc = subprocess.run(["systemctl", "poweroff"],
                                              capture_output=True, text=True, timeout=25)
                        if proc.returncode != 0:
                            detail = (proc.stderr or proc.stdout or "").strip()
                            self.emit({"type": "log", "level": "error",
                                       "msg": f"关机失败（rc={proc.returncode}）：{detail}"
                                              " —— 检查 polkit 规则是否已安装"})
                    except Exception as exc:  # noqa: BLE001 - 报给界面比静默好
                        self.emit({"type": "log", "level": "error",
                                   "msg": f"关机异常：{exc}"})

                threading.Timer(1.0, _poweroff).start()
            elif kind == "joint":
                result = self.backend.set_joint_pct(data["name"], float(data["pct"]))
                if not result.get("ok"):
                    out.append({"type": "log", "level": "error", "msg": result["message"]})
            elif kind == "nudge":
                result = self.backend.nudge(data["name"], float(data.get("delta", 1.0)))
                if not result.get("ok"):
                    out.append({"type": "log", "level": "error", "msg": result["message"]})
            elif kind == "all_mid":
                self.backend.all_mid()
            elif kind == "home":
                out.append({"type": "home.result", **self.backend.home_pose()})
            elif kind == "record_home":
                out.append({"type": "record_home.result",
                            **self.backend.record_home_pose()})
            elif kind in ("arm.move", "arm.goto", "arm.joints", "arm.gripper", "arm.roll",
                          "arm.stop", "arm.reset"):
                out.append(self._handle_arm(data, kind))
            elif kind == "base":
                self.backend.set_base(float(data.get("x", 0.0)),
                                      float(data.get("y", 0.0)),
                                      float(data.get("theta", 0.0)))
            elif kind == "base_button":
                self.backend.base_button(data.get("direction", "stop"))
            elif kind == "base_stop":
                self.backend.stop_base()
            elif kind == "estop":
                try:
                    self.backend.emergency_stop()
                finally:
                    # P1: E-STOP must also stop an in-flight cal.jog/goto/verify.
                    # Safe no-op when the calibration board is not connected.
                    out.append(await asyncio.to_thread(self.cal.abort))
            elif kind == "clear_estop":
                self.backend.clear_estop()
            elif kind == "release":
                await asyncio.to_thread(self.backend.release_torque)
                self.broadcast_state()
            elif kind == "enable":
                await asyncio.to_thread(self.backend.enable_torque)
                self.broadcast_state()
            elif kind == "cameras":
                # values are device names ("HD Pro Webcam C920"), not indices
                await asyncio.to_thread(self.cameras.reconfigure,
                                        {k: str(v or "") for k, v in data.get("map", {}).items()})
                out.append({"type": "cameras_result", "ok": True, "cameras": self.cameras.status()})
            elif kind == "scan_cameras":
                inv = await asyncio.to_thread(camera_inventory, 0.0)
                out.append({"type": "camera_scan",
                            "cameras": [{"name": c["name"], "index": c["index"],
                                         "builtin": bool(c.get("builtin"))} for c in inv]})
            elif kind == "ping":
                out.append({"type": "pong", "ts": time.time()})
            elif isinstance(kind, str) and kind.startswith("cal."):
                # Calibration commands run in a worker thread: a goto can take
                # seconds, the event loop must keep serving the 2 Hz push.
                messages = await asyncio.to_thread(self.cal.handle, data)
                for message in messages:
                    if message.get("type") == "cal.state":
                        self.emit(message)      # broadcast to every client
                    else:
                        out.append(message)
            else:
                out.append({"type": "error", "message": f"unknown command {kind}"})
        except Exception as exc:
            message = f"{kind}: {type(exc).__name__}: {exc}"
            self.backend.log(message, "error")
            out.append({"type": "error", "message": message})
        return out


_PLACEHOLDERS: dict[str, bytes] = {}


def placeholder_frame(name: str) -> bytes:
    """A readable 640x480 JPEG for a camera that is not connected yet."""
    if name not in _PLACEHOLDERS:
        import cv2
        import numpy as np
        image = np.full((480, 640, 3), 22, dtype=np.uint8)
        cv2.rectangle(image, (0, 0), (639, 479), (48, 58, 68), 3)
        cv2.putText(image, f"{name.upper()} CAMERA", (36, 90),
                    cv2.FONT_HERSHEY_SIMPLEX, 1.3, (160, 178, 194), 3)
        cv2.putText(image, "not connected / no frame", (36, 140),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (110, 128, 144), 2)
        cv2.putText(image, time.strftime("%H:%M:%S"), (36, 444),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (110, 128, 144), 2)
        ok, buffer = cv2.imencode(".jpg", image, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
        _PLACEHOLDERS[name] = buffer.tobytes() if ok else b""
    return _PLACEHOLDERS[name]


def create_app(service: Service) -> FastAPI:
    @asynccontextmanager
    async def lifespan(_app: FastAPI):
        service.loop = asyncio.get_running_loop()
        service.start()
        if getattr(service, "auto_connect", False):
            try:
                await asyncio.to_thread(service.backend.connect,
                                        service.port1, service.port2, service.robot_id)
                service.backend.log("auto-connected at startup")
                service.broadcast_state()
            except Exception as exc:
                service.backend.log(f"auto-connect failed: {exc}", "error")
        yield
        await asyncio.to_thread(service.stop)

    app = FastAPI(title="XLeRobot Dashboard", lifespan=lifespan)
    app.state.service = service
    # Front-end modules for the calibration tab (robot3d.js, calibration.js,
    # calibration.css, robot3d/ assets).  Mounts only under /static, so /,
    # /camera/* and /api/* keep working exactly as before.
    app.mount("/static", StaticFiles(directory=STATIC_DIR), name="static")

    @app.get("/")
    async def index():
        return FileResponse(INDEX)

    @app.get("/api/health")
    async def health():
        return {"ok": True, "demo": service.demo, "connected": service.backend.connected,
                "cal_sim": service.cal.sim, "cal_connected": service.cal.connected,
                "cal_board": service.cal.board}

    @app.get("/api/ports")
    async def ports():
        return {"ports": list_serial_ports()}

    @app.get("/api/scenes")
    async def scenes():
        return {"scenes": service.backend.list_scenes(),
                "current": service.backend.state()["arm"].get("scene")}

    @app.get("/api/scenes/{name}")
    async def scene_get(name: str):
        try:
            path = scene_mod.scene_path(name)
            if not path.is_file():
                return JSONResponse({"ok": False, "message": f"场景不存在：{name}"}, status_code=404)
            data = json.loads(path.read_text(encoding="utf-8"))
            info = scene_mod.load_scene(name)
            return JSONResponse({"ok": True, **info, "data": data})
        except ValueError as exc:
            return JSONResponse({"ok": False, "message": str(exc)}, status_code=400)

    @app.post("/api/scenes/{name}")
    async def scene_put(name: str, request: Request):
        try:
            payload = await request.json()
            if not isinstance(payload, dict):
                raise ValueError("body 必须是 JSON 对象")
            info = scene_mod.save_scene(name, payload)
            load_res = service.backend.load_scene(name)
            service.broadcast_state()
            return JSONResponse({"ok": True, "scene": info, "loaded": load_res})
        except Exception as exc:  # noqa: BLE001
            return JSONResponse({"ok": False, "message": str(exc)}, status_code=400)

    @app.get("/api/state")
    async def state():
        payload = service.backend.state()
        payload["cameras"] = service.cameras.status()
        payload["loop"] = service.loop_stats()
        payload["steps"] = service.backend.step_stats()
        payload["camera_map"] = dict(service.cameras.config)
        return JSONResponse(payload)

    @app.get("/api/preflight")
    async def preflight(robot_id: str = "my_xlerobot"):
        override = getattr(service.backend, "calibration_dir", None)
        calibration, source = resolve_calibration(robot_id, override)
        candidates = calibration_candidates(robot_id)
        plugin_ok, plugin_error = True, None
        try:
            import importlib
            importlib.import_module("lerobot_robot_xlerobot")
        except Exception as exc:  # noqa: BLE001
            plugin_ok, plugin_error = False, f"{type(exc).__name__}: {exc}"
        return {
            "demo": service.demo,
            "ports": list_serial_ports(),
            "calibration_file": str(calibration),
            "calibration_source": source,
            "calibration_exists": calibration.is_file(),
            "repo_path": str(candidates["repo"]),
            "repo_exists": candidates["repo"].is_file(),
            "cache_path": str(candidates["cache"]),
            "cache_exists": candidates["cache"].is_file(),
            "plugin_ok": plugin_ok,
            "plugin_error": plugin_error,
        }

    @app.post("/api/ports/identify")
    async def ports_identify():
        """Probe each USB serial port and label it as board A (8) or B (9)."""
        def probe():
            tools = str(HERE.parent / "tools")
            if tools not in sys.path:
                sys.path.insert(0, tools)
            from xlbus import Bus
            out = []
            for port in list_serial_ports():
                rec = dict(port)
                rec.update(board=None, ids=[], error=None)
                try:
                    bus = Bus(port["device"])
                    try:
                        ids = sorted(int(i) for i in bus.scan())
                    finally:
                        bus.close()
                    rec["ids"] = ids
                    if len(ids) == 8:
                        rec["board"] = "A"
                    elif len(ids) == 9:
                        rec["board"] = "B"
                    elif ids:
                        rec["board"] = "unknown"
                except Exception as exc:  # noqa: BLE001 - a busy port is expected
                    rec["error"] = f"{type(exc).__name__}: {exc}"
                out.append(rec)
            return out
        return {"ports": await asyncio.to_thread(probe)}

    @app.get("/api/cameras/debug")
    async def cameras_debug():
        cam = service.cameras
        with cam.lock:
            return {
                "auto_mode": cam.auto_mode,
                "config": dict(cam.config),
                "status": cam.status(),
                "detected": list(cam.detected),
                "active_index": dict(cam._active_index),
                "active_uid": dict(cam._active_uid),
                "inventory": camera_inventory(max_age=0.0),
                "builtin": sorted(builtin_camera_indices(0.0)),
            }

    @app.post("/api/cameras/scan")
    async def cameras_scan():
        # Names + indices of every camera, built-in ones included so the UI can
        # grey them out; the capture path refuses built-in devices anyway.
        inv = await asyncio.to_thread(camera_inventory, 0.0)
        return {"cameras": [{"name": c["name"], "index": c["index"],
                             "builtin": bool(c.get("builtin"))} for c in inv]}

    @app.websocket("/ws")
    async def websocket(ws: WebSocket):
        origin = ws.headers.get("origin")
        if not _ws_origin_allowed(origin):
            print(f"[ws] rejected non-local Origin {origin!r}", flush=True)
            await ws.close(code=1008)
            return
        await ws.accept()
        service.clients.add(ws)
        send_lock = asyncio.Lock()

        async def send(payload: dict) -> None:
            async with send_lock:
                await ws.send_text(json.dumps(payload))

        service._senders[ws] = send
        pending: set[asyncio.Task] = set()

        async def dispatch(data: dict) -> None:
            """Run one (slow) command without blocking the receive loop."""
            try:
                for message in await service.handle(data):
                    await send(message)
            except Exception as exc:  # noqa: BLE001 - connection stays alive
                try:
                    await send({"type": "error",
                                "message": f"dispatch: {type(exc).__name__}: {exc}"})
                except Exception:
                    pass

        try:
            await send({
                "type": "hello",
                "demo": service.demo,
                "ports": list_serial_ports(),
                "cameras": service.cameras.status(),
                "defaults": {
                    "port1": service.port1 or "",
                    "port2": service.port2 or "",
                    "robot_id": service.robot_id,
                    "camera_map": service.cameras.config,
                },
                "state": service.backend.state(),
                "cal": service.cal.state(),
            })
            while True:
                raw = await ws.receive_text()
                try:
                    data = json.loads(raw)
                except json.JSONDecodeError:
                    continue
                kind = data.get("type") if isinstance(data, dict) else None
                # cal.* ramps and the E-STOP run as tasks so that a `cal.abort`
                # or `estop` can be processed while a 12 s goto is in flight.
                if isinstance(kind, str) and (kind.startswith("cal.") or kind == "estop"):
                    task = asyncio.create_task(dispatch(data))
                    pending.add(task)
                    task.add_done_callback(pending.discard)
                    continue
                for message in await service.handle(data):
                    await send(message)
        except WebSocketDisconnect:
            pass
        finally:
            for task in list(pending):
                task.cancel()
            service.clients.discard(ws)
            service._senders.pop(ws, None)

    @app.get("/camera/{name}/snapshot")
    async def camera_snapshot(name: str):
        """单帧 JPEG。

        MJPEG(<img src=/camera/x>) 在 iOS Safari 上会静默停住，只能刷新页面恢复。
        手机端改用这个接口按帧拉取、画到 canvas，断线自动重连。
        """
        frame = service.cameras.frame(name)
        if frame is None:
            frame = placeholder_frame(name)
        return Response(content=frame, media_type="image/jpeg",
                        headers={"Cache-Control": "no-store, max-age=0"})

    @app.get("/camera/{name}")
    async def camera_stream(name: str):
        async def frames():
            while True:
                frame = service.cameras.frame(name)
                live = frame is not None
                if not live:
                    frame = placeholder_frame(name)
                yield (b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " +
                       str(len(frame)).encode() + b"\r\n\r\n" + frame + b"\r\n")
                await asyncio.sleep(1.0 / 20.0 if live else 1.0 / 4.0)
        return StreamingResponse(frames(), media_type="multipart/x-mixed-replace; boundary=frame")

    return app


_LOCK_FH = None


def acquire_instance_lock() -> bool:
    """Only one dashboard per checkout, so two processes cannot fight over /dev/cu.*."""
    global _LOCK_FH
    path = HERE / ".dashboard.lock"
    fh = open(path, "a+")
    try:
        fcntl.flock(fh, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        fh.seek(0)
        other = fh.read().strip() or "unknown"
        print(f"dashboard already running (pid {other}); refusing to start a second instance")
        print("stop the existing process first: pkill -f 'server.py --port 8090'")
        fh.close()
        return False
    fh.seek(0)
    fh.truncate()
    fh.write(str(os.getpid()))
    fh.flush()
    _LOCK_FH = fh
    return True


def main(argv: list[str] | None = None) -> int:
    if not acquire_instance_lock():
        return 1

    parser = argparse.ArgumentParser(description="XLeRobot bring-up dashboard")
    parser.add_argument("--host", default="127.0.0.1",
                        help="bind address; use 0.0.0.0 to reach it from another device")
    parser.add_argument("--port", type=int, default=8090)
    parser.add_argument("--demo", action="store_true", help="no hardware; simulated robot + cameras")
    parser.add_argument("--cal-sim", action="store_true",
                        help="synthetic servo board A for the Calibration tab (no serial port); "
                             "implied by --demo")
    parser.add_argument("--port1", default=None, help="serial port of board A (left arm + head)")
    parser.add_argument("--port2", default=None, help="serial port of board B (right arm + wheels)")
    parser.add_argument("--robot-id", default="my_xlerobot")
    parser.add_argument("--cameras", default=None,
                        help="camera name -> OpenCV index, e.g. head=2,left=0,right=1; "
                             "default auto-detects external cameras and never uses the "
                             "Mac built-in camera")
    parser.add_argument("--auto-connect", action="store_true",
                        help="connect the robot at startup if --port1/--port2 are given")
    parser.add_argument("--calibration-dir", default=None,
                        help="directory containing <robot_id>.json; default is repo "
                             "calibration/lerobot first, then LeRobot's cache")
    args = parser.parse_args(argv)

    demo = args.demo
    cal_sim = bool(args.cal_sim or demo)
    port1, port2 = args.port1, args.port2
    if not demo and (not port1 or not port2):
        auto = auto_serial_ports()
        if auto:
            port1, port2 = auto
            print(f"auto-detected serial ports: A={port1}  B={port2}")
        else:
            print("no --port1/--port2 and no --demo; starting idle. "
                  "Use the Connect panel or pass --port1/--port2.")
    cameras = parse_cameras(args.cameras) if args.cameras else None
    service = Service(demo=demo, cameras=cameras,
                      port1=port1, port2=port2, robot_id=args.robot_id,
                      cal_sim=cal_sim)
    if args.calibration_dir and not demo:
        service.backend.calibration_dir = Path(args.calibration_dir).expanduser()

    service.auto_connect = bool(args.auto_connect and not demo and port1 and port2)
    app = create_app(service)

    mode = "DEMO" if demo else ("real robot" if service.auto_connect else "idle")
    if cal_sim and not demo:
        mode += " + CAL-SIM"
    print(f"\n  XLeRobot dashboard: http://{args.host}:{args.port}   ({mode})\n")
    # timeout_graceful_shutdown：/camera/<name> 是无限 MJPEG 流，浏览器不主动断开时
    # uvicorn 的优雅关闭会一直等这些连接，导致 systemctl restart 卡到 90 s 超时才被杀。
    # 给 3 秒上限，让 SIGTERM 能在几秒内真正退出。
    uvicorn.run(app, host=args.host, port=args.port, log_level="warning",
                timeout_graceful_shutdown=3)
    return 0


if __name__ == "__main__":
    sys.exit(main())
