#!/usr/bin/env python3
"""XLeRobot unified Robot Skills client & CLI (Mac / VLM brain -> Pi 5 dashboard).

Design
------
* Talks exclusively to the running ``xlerobot-dashboard`` HTTP + WebSocket API
  on the Raspberry Pi (default ``http://10.0.0.218:8090``).  Never opens any
  serial port directly, so every motion inherits the Pi's 30 Hz slew limits,
  hardware torque limits, swept-path self-collision checks, load-jump collision
  stop, table-height floor, E-STOP, and live 3D view.
* Pure Python standard library (zero third-party deps) so it works under both
  system ``/usr/bin/python3`` and the conda ``xlerobot`` environment.
* Every skill is a clean method on :class:`RobotSkills` returning JSON-friendly
  dicts, so the exact same layer can be invoked directly by an interactive agent
  (Antigravity) OR wrapped as tool declarations for the Gemini API.

Examples
--------
    python tools/robot_skills.py state
    python tools/robot_skills.py snap --out /tmp/xl_snaps
    python tools/robot_skills.py work --side left
    python tools/robot_skills.py move --side left --dx 0.04 --dy 0 --dz 0
    python tools/robot_skills.py goto --side left --x 0.30 --y 0.18 --z 0.56
    python tools/robot_skills.py gripper --side left --mm 55
    python tools/robot_skills.py home
    python tools/robot_skills.py scene list
    python tools/robot_skills.py cal-point --out /tmp/cal --index 1 --side left
    python tools/robot_skills.py scene fit desk_main --from-dir /tmp/cal --pixels 180,340 460,340 430,190 210,190
    python tools/robot_skills.py hover-pixel --scene desk_main --u 320 --v 260 --height-cm 8 --dry-run
"""

from __future__ import annotations

import argparse
import base64
import hashlib
import json
import math
import os
import secrets
import signal
import socket
import struct
import sys
import time
import urllib.error
import urllib.parse
import urllib.request
import xml.etree.ElementTree as ET
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

REPO = Path(__file__).resolve().parents[1]
SCENES_DIR = REPO / "calibration" / "scenes"
URDF_PATH = REPO / "dashboard" / "static" / "robot3d" / "xlerobot.urdf"
DEFAULT_URL = os.environ.get("XLEROBOT_URL", "http://10.0.0.218:8090")

# Safe work-pose joint percentages (same as dashboard UI "工作姿态" button)
WORK_POSE_JOINTS = {
    "shoulder_pan": 50.0,
    "shoulder_lift": 25.0,
    "elbow_flex": 80.0,
    "wrist_flex": 70.0,
}

# Verified drop poses above the front white basket (clear of water bottle on right
# and basket rim on left; gripper sits ~11 cm above the basket opening).
BASKET_DROP_POSES: dict[tuple[str, str], dict[str, float]] = {
    ("left", "left"): {
        "shoulder_pan": 55.0,
        "shoulder_lift": 22.0,
        "elbow_flex": 86.0,
        "wrist_flex": 88.0,
    },
    ("left", "center"): {
        "shoulder_pan": 62.0,
        "shoulder_lift": 24.0,
        "elbow_flex": 82.0,
        "wrist_flex": 88.0,
    },
    ("right", "right"): {
        "shoulder_pan": 45.0,
        "shoulder_lift": 22.0,
        "elbow_flex": 86.0,
        "wrist_flex": 88.0,
    },
}

# Default staged joint speeds (fraction of calibrated travel per second)
DEFAULT_TRANSIT_SPEED = 0.16   # 16%/s smooth empty/carry transit (min-jerk)
DEFAULT_APPROACH_SPEED = 0.07  # 7%/s slow tabletop approach & descent
DEFAULT_LIFT_SPEED = 0.12      # 12%/s steady object lift
DEFAULT_GRIPPER_SPEED = 0.42   # 42%/s gripper open/close (hardware Torque_Limit=30%)

MAX_BASE_SPEED_MPS = 0.15
MAX_BASE_ROT_DEG_S = 30.0
MAX_BASE_DURATION_S = 2.0


# ---------------------------------------------------------------------------
# Pure-stdlib minimal RFC 6455 WebSocket client
# ---------------------------------------------------------------------------
class _SimpleWS:
    """Minimal synchronous WebSocket client for LAN ws://dashboard/ws."""

    def __init__(self, url: str, timeout: float = 10.0):
        parsed = urllib.parse.urlparse(url)
        if parsed.scheme not in ("ws", "http"):
            raise ValueError(f"Unsupported scheme: {parsed.scheme}")
        host = parsed.hostname or "127.0.0.1"
        port = parsed.port or 80
        path = parsed.path or "/ws"
        if parsed.query:
            path = f"{path}?{parsed.query}"

        self.sock = socket.create_connection((host, port), timeout=timeout)
        self.sock.settimeout(timeout)
        key = base64.b64encode(secrets.token_bytes(16)).decode("ascii")
        req = (
            f"GET {path} HTTP/1.1\r\n"
            f"Host: {host}:{port}\r\n"
            f"Upgrade: websocket\r\n"
            f"Connection: Upgrade\r\n"
            f"Sec-WebSocket-Key: {key}\r\n"
            f"Sec-WebSocket-Version: 13\r\n\r\n"
        )
        self.sock.sendall(req.encode("ascii"))
        buf = b""
        while b"\r\n\r\n" not in buf:
            chunk = self.sock.recv(4096)
            if not chunk:
                raise ConnectionError("WebSocket handshake closed early")
            buf += chunk
        header, rest = buf.split(b"\r\n\r\n", 1)
        status_line = header.split(b"\r\n", 1)[0].decode("latin1")
        if " 101 " not in status_line:
            raise ConnectionError(f"WebSocket upgrade rejected: {status_line}")
        expected = base64.b64encode(
            hashlib.sha1((key + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11").encode("ascii")).digest()
        ).decode("ascii")
        if expected.encode("ascii") not in header:
            raise ConnectionError("WebSocket accept key mismatch")
        self._buf = bytearray(rest)

    def _read_exact(self, n: int) -> bytes:
        while len(self._buf) < n:
            chunk = self.sock.recv(max(4096, n - len(self._buf)))
            if not chunk:
                raise ConnectionError("WebSocket closed")
            self._buf.extend(chunk)
        out = bytes(self._buf[:n])
        del self._buf[:n]
        return out

    def send_json(self, payload: dict[str, Any]) -> None:
        raw = json.dumps(payload).encode("utf-8")
        mask = secrets.token_bytes(4)
        header = bytearray([0x81])  # FIN + text frame
        length = len(raw)
        if length < 126:
            header.append(0x80 | length)
        elif length < 65536:
            header.append(0x80 | 126)
            header.extend(struct.pack("!H", length))
        else:
            header.append(0x80 | 127)
            header.extend(struct.pack("!Q", length))
        header.extend(mask)
        masked = bytes(b ^ mask[i & 3] for i, b in enumerate(raw))
        self.sock.sendall(bytes(header) + masked)

    def recv_json(self, timeout: float = 5.0) -> dict[str, Any]:
        self.sock.settimeout(timeout)
        while True:
            b1, b2 = self._read_exact(2)
            opcode = b1 & 0x0F
            masked = bool(b2 & 0x80)
            length = b2 & 0x7F
            if length == 126:
                length = struct.unpack("!H", self._read_exact(2))[0]
            elif length == 127:
                length = struct.unpack("!Q", self._read_exact(8))[0]
            mask_key = self._read_exact(4) if masked else b""
            data = self._read_exact(length)
            if masked:
                data = bytes(b ^ mask_key[i & 3] for i, b in enumerate(data))
            if opcode == 0x8:  # close
                raise ConnectionError("WebSocket closed by server")
            if opcode == 0x9:  # ping -> pong
                self._send_pong(data)
                continue
            if opcode == 0x1:  # text
                return json.loads(data.decode("utf-8"))

    def _send_pong(self, payload: bytes) -> None:
        mask = secrets.token_bytes(4)
        header = bytearray([0x8A, 0x80 | len(payload)])
        header.extend(mask)
        masked = bytes(b ^ mask[i & 3] for i, b in enumerate(payload))
        self.sock.sendall(bytes(header) + masked)

    def close(self) -> None:
        try:
            self.sock.close()
        except Exception:
            pass


# ---------------------------------------------------------------------------
# Pure-Python Hartley-normalized 2D Homography (pixel <-> table XY)
# ---------------------------------------------------------------------------
def _solve_linear(matrix: list[list[float]], rhs: list[float]) -> list[float]:
    """Gauss-Jordan elimination with partial pivoting (pure stdlib)."""
    n = len(rhs)
    aug = [list(row) + [rhs[i]] for i, row in enumerate(matrix)]
    for col in range(n):
        pivot = max(range(col, n), key=lambda r: abs(aug[r][col]))
        if abs(aug[pivot][col]) < 1e-12:
            raise ValueError("奇异矩阵：请确认标定点不重合且无任意三点共线")
        aug[col], aug[pivot] = aug[pivot], aug[col]
        piv = aug[col][col]
        for k in range(col, n + 1):
            aug[col][k] /= piv
        for row in range(n):
            if row == col:
                continue
            factor = aug[row][col]
            for k in range(col, n + 1):
                aug[row][k] -= factor * aug[col][k]
    return [aug[i][n] for i in range(n)]


def _mat3_mul(a: list[list[float]], b: list[list[float]]) -> list[list[float]]:
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def _mat3_inv(m: list[list[float]]) -> list[list[float]]:
    a, b, c = m[0]
    d, e, f = m[1]
    g, h, i = m[2]
    det = a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g)
    if abs(det) < 1e-14:
        raise ValueError("单应矩阵不可逆")
    inv_det = 1.0 / det
    return [
        [(e * i - f * h) * inv_det, (c * h - b * i) * inv_det, (b * f - c * e) * inv_det],
        [(f * g - d * i) * inv_det, (a * i - c * g) * inv_det, (c * d - a * f) * inv_det],
        [(d * h - e * g) * inv_det, (b * g - a * h) * inv_det, (a * e - b * d) * inv_det],
    ]


def _normalize_2d(pts: list[tuple[float, float]]) -> tuple[list[tuple[float, float]], list[list[float]]]:
    n = len(pts)
    cx = sum(p[0] for p in pts) / n
    cy = sum(p[1] for p in pts) / n
    mean_d = sum(math.hypot(p[0] - cx, p[1] - cy) for p in pts) / n
    if mean_d <= 1e-12:
        raise ValueError("标定点重合")
    s = math.sqrt(2.0) / mean_d
    T = [[s, 0.0, -s * cx], [0.0, s, -s * cy], [0.0, 0.0, 1.0]]
    norm = [((p[0] - cx) * s, (p[1] - cy) * s) for p in pts]
    return norm, T


def fit_homography(
    pixels: list[tuple[float, float]],
    world_xy: list[tuple[float, float]],
) -> tuple[list[list[float]], list[float]]:
    """Fit 3x3 homography H mapping pixel (u, v) -> base-frame table (x, y).

    Returns ``(H, errors_m)`` where ``errors_m[i]`` is Euclidean reprojection
    error in metres at point ``i``.
    """
    if len(pixels) < 4 or len(pixels) != len(world_xy):
        raise ValueError("至少需要 4 组数量一致的 (pixel, world_xy) 标定点")
    p_norm, Tp = _normalize_2d(pixels)
    w_norm, Tw = _normalize_2d(world_xy)

    # Normal equations A^T A h = A^T b (with h_22 = 1)
    ata = [[0.0] * 8 for _ in range(8)]
    atb = [0.0] * 8
    for (u, v), (x, y) in zip(p_norm, w_norm):
        rows = [
            ([u, v, 1.0, 0.0, 0.0, 0.0, -u * x, -v * x], x),
            ([0.0, 0.0, 0.0, u, v, 1.0, -u * y, -v * y], y),
        ]
        for r, rhs in rows:
            for i in range(8):
                atb[i] += r[i] * rhs
                for j in range(8):
                    ata[i][j] += r[i] * r[j]
    h = _solve_linear(ata, atb)
    Hn = [[h[0], h[1], h[2]], [h[3], h[4], h[5]], [h[6], h[7], 1.0]]
    H = _mat3_mul(_mat3_inv(Tw), _mat3_mul(Hn, Tp))
    if abs(H[2][2]) > 1e-12:
        scale = H[2][2]
        H = [[v / scale for v in row] for row in H]

    errors = []
    for (u, v), (wx, wy) in zip(pixels, world_xy):
        px, py = apply_homography(H, u, v)
        errors.append(math.hypot(px - wx, py - wy))
    return H, errors


def apply_homography(H: list[list[float]], u: float, v: float) -> tuple[float, float]:
    w = H[2][0] * u + H[2][1] * v + H[2][2]
    if abs(w) < 1e-12:
        raise ValueError("像素坐标投影到无穷远")
    x = (H[0][0] * u + H[0][1] * v + H[0][2]) / w
    y = (H[1][0] * u + H[1][1] * v + H[1][2]) / w
    return float(x), float(y)


# ---------------------------------------------------------------------------
# Exact URDF FK / 5-DOF DLS IK (verified to 0.85 cm across tabletop points)
# ---------------------------------------------------------------------------
_URDF_CACHE: dict[str, dict[str, Any]] | None = None
_GRIPPER_TIP_LOCAL = (0.0, -0.095, 0.0)     # Fixed_Jaw -> closed yellow tip (m)
_MOVING_JAW_TIP_LOCAL = (0.0, -0.080, 0.0)  # Moving_Jaw -> moving finger tip (m)


def _mat4_mul(a: list[list[float]], b: list[list[float]]) -> list[list[float]]:
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def _rot4_axis(axis: tuple[float, float, float], ang: float) -> list[list[float]]:
    x, y, z = axis
    n = math.sqrt(x * x + y * y + z * z) or 1.0
    x, y, z = x / n, y / n, z / n
    c, s = math.cos(ang), math.sin(ang)
    t = 1.0 - c
    return [
        [t * x * x + c, t * x * y - s * z, t * x * z + s * y, 0.0],
        [t * x * y + s * z, t * y * y + c, t * y * z - s * x, 0.0],
        [t * x * z - s * y, t * y * z + s * x, t * z * z + c, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]


def _tf4(xyz: list[float], rpy: list[float]) -> list[list[float]]:
    r, p, y = rpy
    m = _mat4_mul(
        _mat4_mul(_rot4_axis((0.0, 0.0, 1.0), y), _rot4_axis((0.0, 1.0, 0.0), p)),
        _rot4_axis((1.0, 0.0, 0.0), r),
    )
    m[0][3], m[1][3], m[2][3] = xyz
    return m


def _load_urdf_joints() -> dict[str, dict[str, Any]]:
    global _URDF_CACHE
    if _URDF_CACHE is not None:
        return _URDF_CACHE
    root = ET.parse(URDF_PATH).getroot()
    out: dict[str, dict[str, Any]] = {}
    for j in root.findall("joint"):
        name = j.get("name") or ""
        org = j.find("origin")
        ax = j.find("axis")
        lim = j.find("limit")
        out[name] = {
            "type": j.get("type") or "fixed",
            "xyz": [float(v) for v in org.get("xyz").split()] if org is not None else [0.0, 0.0, 0.0],
            "rpy": [float(v) for v in org.get("rpy").split()] if org is not None else [0.0, 0.0, 0.0],
            "axis": tuple(float(v) for v in ax.get("xyz").split()) if ax is not None else (1.0, 0.0, 0.0),
            "lo": float(lim.get("lower")) if lim is not None else -math.pi,
            "hi": float(lim.get("upper")) if lim is not None else math.pi,
        }
    _URDF_CACHE = out
    return out


_ARM_CHAINS = {
    "left": [
        ("fixed_Base", None, 0.0, False),
        ("Rotation_L", "shoulder_pan", 90.0, False),
        ("Pitch_L", "shoulder_lift", 0.0, True),
        ("Elbow_L", "elbow_flex", 0.0, False),
        ("Wrist_Pitch_L", "wrist_flex", 0.0, False),
        ("Wrist_Roll_L", "wrist_roll", 0.0, False),
    ],
    "right": [
        ("fixed_Base_2", None, 0.0, False),
        ("Rotation_R", "shoulder_pan", -90.0, False),
        ("Pitch_R", "shoulder_lift", 0.0, True),
        ("Elbow_R", "elbow_flex", 0.0, False),
        ("Wrist_Pitch_R", "wrist_flex", 0.0, False),
        ("Wrist_Roll_R", "wrist_roll", 0.0, False),
    ],
}
_URDF_IK_KEYS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex")


def _urdf_fixed_jaw_tf(pcts: dict[str, float], side: str = "left") -> list[list[float]]:
    """4x4 transform from URDF chassis frame to Fixed_Jaw frame."""
    joints = _load_urdf_joints()
    T = [[1.0 if i == j else 0.0 for j in range(4)] for i in range(4)]
    for jname, key, deg_off, inv in _ARM_CHAINS[side]:
        j = joints[jname]
        T = _mat4_mul(T, _tf4(j["xyz"], j["rpy"]))
        if key is not None:
            pct = max(0.0, min(100.0, float(pcts.get(key, 50.0))))
            a = j["lo"] + (pct / 100.0) * (j["hi"] - j["lo"])
            if inv:
                a = (j["lo"] + j["hi"]) - a
            a += math.radians(deg_off)
            T = _mat4_mul(T, _rot4_axis(j["axis"], a))
    return T


def _tf_point_to_base(T: list[list[float]], local: tuple[float, float, float]) -> tuple[float, float, float]:
    lx, ly, lz = local
    ux = T[0][0] * lx + T[0][1] * ly + T[0][2] * lz + T[0][3]
    uy = T[1][0] * lx + T[1][1] * ly + T[1][2] * lz + T[1][3]
    uz = T[2][0] * lx + T[2][1] * ly + T[2][2] * lz + T[2][3]
    # URDF chassis (-x fwd, -y left, +z up) -> base (+x fwd, +y left, +z up)
    return (-ux, -uy, uz)


def urdf_tip_pose(pcts: dict[str, float], side: str = "left") -> dict[str, Any]:
    """Exact URDF Fixed_Jaw tip, Moving_Jaw tip, jaw axis, and downward pitch."""
    T = _urdf_fixed_jaw_tf(pcts, side=side)
    fixed_tip = _tf_point_to_base(T, _GRIPPER_TIP_LOCAL)
    # Local (0, -1, 0) in Fixed_Jaw points toward the tip; in base frame (-ux, -uy, +uz)
    # this equals (+T[0][1], +T[1][1], -T[2][1]).
    jaw_dir = (T[0][1], T[1][1], -T[2][1])
    sx = 0.1206
    sy = 0.1952 if side == "left" else -0.1952
    rx, ry = fixed_tip[0] - sx, fixed_tip[1] - sy
    rn = math.hypot(rx, ry) or 1.0
    jaw_rad = jaw_dir[0] * (rx / rn) + jaw_dir[1] * (ry / rn)
    pitch_deg = math.degrees(math.atan2(jaw_dir[2], jaw_rad))

    # Moving jaw tip (optional if gripper pct is provided)
    joints = _load_urdf_joints()
    jaw_name = "Jaw_L" if side == "left" else "Jaw_R"
    jj = joints[jaw_name]
    g_pct = max(0.0, min(100.0, float(pcts.get("gripper", 0.0))))
    ga = jj["lo"] + (g_pct / 100.0) * (jj["hi"] - jj["lo"])
    Tm = _mat4_mul(_mat4_mul(T, _tf4(jj["xyz"], jj["rpy"])), _rot4_axis(jj["axis"], ga))
    moving_tip = _tf_point_to_base(Tm, _MOVING_JAW_TIP_LOCAL)
    mid_tip = tuple(0.5 * (a + b) for a, b in zip(fixed_tip, moving_tip))

    return {
        "tip_xyz": fixed_tip,
        "moving_tip_xyz": moving_tip,
        "mid_xyz": mid_tip,
        "jaw_dir": jaw_dir,
        "pitch_deg": pitch_deg,
    }


def urdf_tip_fk(pcts: dict[str, float], side: str = "left") -> tuple[float, float, float]:
    """Exact gripper-tip (x, y, z) in base frame (+x fwd, +y left, +z up)."""
    T = _urdf_fixed_jaw_tf(pcts, side=side)
    return _tf_point_to_base(T, _GRIPPER_TIP_LOCAL)


def urdf_tip_ik(
    target_xyz: tuple[float, float, float],
    seed_pcts: dict[str, float],
    *,
    side: str = "left",
    pitch_deg: float | None = None,
    wrist_roll_deg: float | None = None,
    pitch_weight: float = 0.08,
    tol_m: float = 0.005,
) -> dict[str, Any]:
    """5-DOF multi-seed damped least-squares IK on exact URDF chain (pure stdlib).

    Solves 3D tip position ``(x, y, z)`` plus optional gripper pitch angle
    ``pitch_deg`` (0° = horizontal forward, -90° = straight vertical down) and
    optional ``wrist_roll_deg`` (0° = level 50%).  When ``pitch_deg`` is
    requested, solves the 4x4 system ``[x, y, z, pitch]`` across the 4 planar +
    pan joints, automatically falling back to softer pitch weighting if the
    exact pitch hits a joint limit near the workspace boundary.
    """
    tx, ty, tz = float(target_xyz[0]), float(target_xyz[1]), float(target_xyz[2])
    base_seed = {
        "shoulder_pan": float(seed_pcts.get("shoulder_pan", 50.0)),
        "shoulder_lift": float(seed_pcts.get("shoulder_lift", 50.0)),
        "elbow_flex": float(seed_pcts.get("elbow_flex", 50.0)),
        "wrist_flex": float(seed_pcts.get("wrist_flex", 50.0)),
        "wrist_roll": float(seed_pcts.get("wrist_roll", 50.0)),
    }
    if wrist_roll_deg is not None:
        base_seed["wrist_roll"] = max(2.0, min(98.0, 50.0 + float(wrist_roll_deg) / 360.0 * 100.0))

    # Aim pan seed directly toward target XY from shoulder pivot
    sy = 0.1952 if side == "left" else -0.1952
    sx = 0.1206
    rx_t, ry_t = tx - sx, ty - sy
    rn_t = math.hypot(rx_t, ry_t) or 1.0
    ux_rad, uy_rad = rx_t / rn_t, ry_t / rn_t
    pan_rad = math.atan2(ry_t, max(0.01, rx_t))
    pan_guess = max(5.0, min(95.0, 50.0 - math.degrees(pan_rad) / 236.0 * 100.0))

    def _eval(q: dict[str, float]) -> tuple[float, float, float, float]:
        T = _urdf_fixed_jaw_tf(q, side=side)
        px, py, pz = _tf_point_to_base(T, _GRIPPER_TIP_LOCAL)
        # Pitch in target sagittal plane: smooth and singularity-free through -90°
        jaw_rad = T[0][1] * ux_rad + T[1][1] * uy_rad
        jaw_z = -T[2][1]
        prad = math.atan2(jaw_z, jaw_rad)
        return px, py, pz, prad

    seeds = [dict(base_seed)]
    if pitch_deg is not None and pitch_deg <= -45.0:
        # Top-down grasp seeds (elbow-up, wrist flexed downward)
        seeds.extend([
            {**base_seed, "shoulder_pan": pan_guess, "shoulder_lift": 50.0, "elbow_flex": 60.0, "wrist_flex": 90.0},
            {**base_seed, "shoulder_pan": pan_guess, "shoulder_lift": 65.0, "elbow_flex": 45.0, "wrist_flex": 88.0},
            {**base_seed, "shoulder_pan": pan_guess, "shoulder_lift": 35.0, "elbow_flex": 78.0, "wrist_flex": 92.0},
            {**base_seed, "shoulder_pan": pan_guess, "shoulder_lift": 80.0, "elbow_flex": 25.0, "wrist_flex": 85.0},
        ])
    else:
        seeds.extend([
            {**base_seed, "shoulder_pan": pan_guess, "shoulder_lift": 70.0, "elbow_flex": 40.0, "wrist_flex": 65.0},
            {**base_seed, "shoulder_pan": pan_guess, "shoulder_lift": 55.0, "elbow_flex": 65.0, "wrist_flex": 55.0},
            {**base_seed, "shoulder_pan": pan_guess, "shoulder_lift": 85.0, "elbow_flex": 20.0, "wrist_flex": 70.0},
            {**base_seed, "shoulder_pan": pan_guess, "shoulder_lift": 45.0, "elbow_flex": 50.0, "wrist_flex": 75.0},
        ])

    target_pitch_rad = math.radians(float(pitch_deg)) if pitch_deg is not None else None
    eps = 0.25  # finite-diff step in pct

    def _run_dls(pw: float) -> tuple[float, float, dict[str, float], tuple[float, float, float], float]:
        use_pitch = target_pitch_rad is not None and pw > 0.0
        nrows = 4 if use_pitch else 3
        best_cost = float("inf")
        best_pos_err = float("inf")
        best_pitch_err = 0.0
        best_q = dict(base_seed)
        px0, py0, pz0, pr0 = _eval(base_seed)
        best_xyz = (px0, py0, pz0)
        best_pitch = pr0

        for seed in seeds:
            q = dict(seed)
            # J entries are in m/pct (~2e-3), so J*J^T diagonal is ~1e-5.
            # Using lam=1e-6 gives fast Newton convergence without over-damping.
            lam = 1e-6
            for _ in range(45):
                px, py, pz, prad = _eval(q)
                ex, ey, ez = tx - px, ty - py, tz - pz
                pos_err = math.sqrt(ex * ex + ey * ey + ez * ez)
                if use_pitch:
                    ep = math.atan2(math.sin(target_pitch_rad - prad),
                                    math.cos(target_pitch_rad - prad))
                    cost = math.sqrt(pos_err * pos_err + (pw * ep) ** 2)
                else:
                    ep = 0.0
                    cost = pos_err
                if cost < best_cost:
                    best_cost = cost
                    best_pos_err = pos_err
                    best_pitch_err = abs(ep)
                    best_q = dict(q)
                    best_xyz = (px, py, pz)
                    best_pitch = prad
                if pos_err < tol_m * 0.4 and (not use_pitch or abs(ep) < math.radians(1.0)):
                    break

                J = [[0.0] * 4 for _ in range(nrows)]
                for c, k in enumerate(_URDF_IK_KEYS):
                    old = q[k]
                    step = eps if old + eps <= 100.0 else -eps
                    q[k] = old + step
                    nx, ny, nz, npr = _eval(q)
                    q[k] = old
                    J[0][c] = (nx - px) / step
                    J[1][c] = (ny - py) / step
                    J[2][c] = (nz - pz) / step
                    if use_pitch:
                        dp = math.atan2(math.sin(npr - prad), math.cos(npr - prad))
                        J[3][c] = pw * dp / step
                rhs = [ex, ey, ez, pw * ep] if use_pitch else [ex, ey, ez]
                jjt = [
                    [sum(J[r][c] * J[k][c] for c in range(4)) + (lam if r == k else 0.0)
                     for k in range(nrows)]
                    for r in range(nrows)
                ]
                try:
                    y = _solve_linear(jjt, rhs)
                except ValueError:
                    lam = min(1e-2, lam * 10.0)
                    continue
                dq = [sum(J[r][c] * y[r] for r in range(nrows)) for c in range(4)]
                max_step = max(abs(d) for d in dq)
                if max_step > 12.0:
                    scale = 12.0 / max_step
                    dq = [d * scale for d in dq]
                q_try = {
                    **q,
                    **{k: max(2.0, min(98.0, q[k] + dq[c])) for c, k in enumerate(_URDF_IK_KEYS)},
                }
                nx, ny, nz, npr = _eval(q_try)
                n_pos = math.sqrt((tx - nx) ** 2 + (ty - ny) ** 2 + (tz - nz) ** 2)
                if use_pitch:
                    n_ep = math.atan2(math.sin(target_pitch_rad - npr),
                                      math.cos(target_pitch_rad - npr))
                    n_cost = math.sqrt(n_pos * n_pos + (pw * n_ep) ** 2)
                else:
                    n_cost = n_pos
                if n_cost < cost:
                    q = q_try
                    lam = max(1e-7, lam * 0.5)
                else:
                    lam = min(1e-2, lam * 5.0)
            if best_pos_err <= tol_m and (not use_pitch or best_pitch_err <= math.radians(2.0)):
                break
        return best_pos_err, best_pitch_err, best_q, best_xyz, best_pitch

    pos_err, pitch_err_rad, best_q, best_xyz, best_pitch_rad = _run_dls(
        pitch_weight if target_pitch_rad is not None else 0.0
    )
    # Hierarchical fallback: if requested pitch is mechanically unreachable at the
    # outer reach edge, relax pitch weight so 3D tip position still hits <5 mm
    # while preserving the steepest achievable downward pitch.
    if target_pitch_rad is not None and pos_err > 0.008:
        for relaxed_pw in (pitch_weight * 0.2, 0.005):
            p2, pe2, q2, xyz2, pr2 = _run_dls(relaxed_pw)
            if p2 < pos_err:
                pos_err, pitch_err_rad, best_q, best_xyz, best_pitch_rad = p2, pe2, q2, xyz2, pr2
            if pos_err <= 0.006:
                break

    target_out = {k: round(best_q[k], 2) for k in _URDF_IK_KEYS}
    if wrist_roll_deg is not None:
        target_out["wrist_roll"] = round(best_q["wrist_roll"], 2)
    return {
        "ok": pos_err <= 0.015,
        "target_pct": target_out,
        "actual_xyz": [round(v, 4) for v in best_xyz],
        "actual_pitch_deg": round(math.degrees(best_pitch_rad), 1),
        "pitch_err_deg": round(math.degrees(pitch_err_rad), 1) if target_pitch_rad is not None else 0.0,
        "ee_err_m": round(pos_err, 4),
    }


# ---------------------------------------------------------------------------
# Optional grid overlay on head snapshot for VLM pixel precision
# ---------------------------------------------------------------------------
def _draw_grid_overlay(src_jpg: Path, dst_jpg: Path) -> bool:
    """Draw a 100px coordinate grid on a copy of src_jpg if cv2 or PIL exists."""
    try:
        import cv2  # type: ignore
        img = cv2.imread(str(src_jpg))
        if img is None:
            return False
        h, w = img.shape[:2]
        for x in range(80, w, 80):
            cv2.line(img, (x, 0), (x, h), (0, 255, 255), 1)
            cv2.putText(img, str(x), (x + 2, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 2)
            cv2.putText(img, str(x), (x + 2, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1)
        for y in range(80, h, 80):
            cv2.line(img, (0, y), (w, y), (0, 255, 255), 1)
            cv2.putText(img, str(y), (4, y - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 2)
            cv2.putText(img, str(y), (4, y - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1)
        cv2.imwrite(str(dst_jpg), img)
        return True
    except Exception:
        pass
    try:
        from PIL import Image, ImageDraw  # type: ignore
        im = Image.open(src_jpg).convert("RGB")
        draw = ImageDraw.Draw(im)
        w, h = im.size
        for x in range(80, w, 80):
            draw.line([(x, 0), (x, h)], fill=(255, 255, 0), width=1)
            draw.text((x + 3, 4), str(x), fill=(255, 255, 0))
        for y in range(80, h, 80):
            draw.line([(0, y), (w, y)], fill=(255, 255, 0), width=1)
            draw.text((4, y + 3), str(y), fill=(255, 255, 0))
        im.save(dst_jpg, quality=92)
        return True
    except Exception:
        return False


# ---------------------------------------------------------------------------
# RobotSkills high-level API (reusable by Antigravity & Gemini API)
# ---------------------------------------------------------------------------
class RobotSkills:
    def __init__(self, base_url: str = DEFAULT_URL, timeout: float = 10.0):
        self.base_url = base_url.rstrip("/")
        self.timeout = timeout
        parsed = urllib.parse.urlparse(self.base_url)
        ws_scheme = "wss" if parsed.scheme == "https" else "ws"
        self.ws_url = f"{ws_scheme}://{parsed.netloc}/ws"
        self._ws: _SimpleWS | None = None

    def close(self) -> None:
        if self._ws is not None:
            self._ws.close()
            self._ws = None

    def _get_ws(self, timeout: float | None = None) -> _SimpleWS:
        if self._ws is None:
            ws = _SimpleWS(self.ws_url, timeout=timeout or self.timeout)
            # Consume initial hello once per persistent connection
            ws.recv_json(timeout=timeout or self.timeout)
            self._ws = ws
        return self._ws

    # -- HTTP helpers --------------------------------------------------------
    def _http_get_json(self, path: str) -> dict[str, Any]:
        req = urllib.request.Request(f"{self.base_url}{path}", method="GET")
        with urllib.request.urlopen(req, timeout=self.timeout) as resp:
            return json.loads(resp.read().decode("utf-8"))

    def _http_post_json(self, path: str, payload: dict[str, Any]) -> dict[str, Any]:
        body = json.dumps(payload).encode("utf-8")
        req = urllib.request.Request(
            f"{self.base_url}{path}",
            data=body,
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        try:
            with urllib.request.urlopen(req, timeout=self.timeout) as resp:
                return json.loads(resp.read().decode("utf-8"))
        except urllib.error.HTTPError as exc:
            detail = exc.read().decode("utf-8", errors="replace")
            try:
                return json.loads(detail)
            except Exception:
                return {"ok": False, "status": exc.code, "message": detail}

    def _http_get_bytes(self, path: str) -> bytes:
        with urllib.request.urlopen(f"{self.base_url}{path}", timeout=self.timeout) as resp:
            return resp.read()

    # -- WS helpers ----------------------------------------------------------
    def _ws_command(
        self,
        payload: dict[str, Any],
        *,
        expect_type: str | None = None,
        cmd_id: str | None = None,
        timeout: float = 10.0,
    ) -> dict[str, Any]:
        last_exc: Exception | None = None
        for attempt in range(2):
            try:
                ws = self._get_ws(timeout=timeout)
                ws.send_json(payload)
                if expect_type is None:
                    return {"ok": True, "sent": payload.get("type")}
                deadline = time.monotonic() + timeout
                while time.monotonic() < deadline:
                    msg = ws.recv_json(timeout=max(0.2, deadline - time.monotonic()))
                    mtype = msg.get("type")
                    if mtype == "error":
                        return {"ok": False, "message": msg.get("message", "ws error")}
                    if mtype == expect_type and (cmd_id is None or msg.get("id") == cmd_id):
                        return msg
                return {"ok": False, "message": f"等待 {expect_type} 超时"}
            except Exception as exc:
                last_exc = exc
                self.close()
                if attempt == 1:
                    raise
        raise last_exc or ConnectionError("WebSocket command failed")

    def _wait_arm_idle(self, timeout: float = 25.0) -> dict[str, Any]:
        deadline = time.monotonic() + timeout
        last = {}
        while time.monotonic() < deadline:
            st = self.get_state()
            last = st
            arm = st.get("arm") or {}
            if st.get("estop") or st.get("arm_safety_stop"):
                return {
                    "ok": False,
                    "message": f"安全停止触发: estop={st.get('estop')} safety={st.get('arm_safety_stop')}",
                    "ee": arm.get("ee"),
                }
            if not arm.get("busy"):
                return {"ok": True, "ee": arm.get("ee"), "arm": arm}
            time.sleep(0.08)
        return {"ok": False, "message": "等待手臂到位超时", "ee": (last.get("arm") or {}).get("ee")}

    def _wait_joints_settled(
        self, targets: dict[str, float], tol_pct: float = 2.0, timeout: float = 15.0
    ) -> dict[str, Any]:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            st = self.get_state()
            if st.get("estop") or st.get("arm_safety_stop"):
                return {"ok": False, "message": f"安全停止触发: {st.get('arm_safety_stop') or 'estop'}"}
            by_name = {j["name"]: j for j in st.get("joints") or []}
            diffs = {
                name: round(abs(by_name[name]["pct"] - tgt), 2)
                for name, tgt in targets.items()
                if name in by_name
            }
            if diffs and all(d <= tol_pct for d in diffs.values()):
                return {"ok": True, "diffs_pct": diffs}
            time.sleep(0.15)
        return {"ok": False, "message": "关节等待到位超时", "targets": targets}

    # -- Read-only skills ----------------------------------------------------
    def get_state(self) -> dict[str, Any]:
        return self._http_get_json("/api/state")

    def summary(self) -> dict[str, Any]:
        st = self.get_state()
        joints = st.get("joints") or []
        max_load = max((j.get("load") or 0 for j in joints), default=0)
        max_temp = max((j.get("temp") or 0 for j in joints), default=0)
        return {
            "mode": st.get("mode"),
            "connected": st.get("connected"),
            "torque": st.get("torque"),
            "estop": st.get("estop"),
            "arm_safety_stop": st.get("arm_safety_stop"),
            "arm": st.get("arm"),
            "cameras": {
                k: {"status": v.get("status"), "fps": v.get("fps")}
                for k, v in (st.get("cameras") or {}).items()
            },
            "max_load": max_load,
            "max_temp_c": max_temp,
            "joints_pct": {j["name"]: j["pct"] for j in joints},
        }

    def snap(
        self,
        out_dir: str | Path,
        cameras: tuple[str, ...] = ("head", "left", "right"),
        *,
        grid: bool = False,
        prefix: str = "cam",
    ) -> dict[str, Any]:
        out = Path(out_dir)
        out.mkdir(parents=True, exist_ok=True)
        saved: dict[str, str] = {}
        for name in cameras:
            data = self._http_get_bytes(f"/camera/{name}/snapshot")
            path = out / f"{prefix}_{name}.jpg"
            path.write_bytes(data)
            saved[name] = str(path)
            if grid and name == "head":
                grid_path = out / f"{prefix}_head_grid.jpg"
                if _draw_grid_overlay(path, grid_path):
                    saved["head_grid"] = str(grid_path)
        return {"ok": True, "files": saved}

    # -- Safety & lifecycle skills -------------------------------------------
    def estop(self) -> dict[str, Any]:
        return self._ws_command({"type": "estop"})

    def clear_estop(self) -> dict[str, Any]:
        return self._ws_command({"type": "clear_estop"})

    def arm_stop(self, side: str = "left") -> dict[str, Any]:
        cid = f"stop-{secrets.token_hex(3)}"
        return self._ws_command(
            {"type": "arm.stop", "id": cid, "side": side},
            expect_type="arm.result",
            cmd_id=cid,
        )

    def base_stop(self) -> dict[str, Any]:
        return self._ws_command({"type": "base_stop"})

    def release_torque(self) -> dict[str, Any]:
        return self._ws_command({"type": "release"})

    def enable_torque(self) -> dict[str, Any]:
        return self._ws_command({"type": "enable"})

    def set_speed(self, frac: float) -> dict[str, Any]:
        return self._ws_command({"type": "set_speed", "frac": float(frac)})

    # -- Arm & head motion skills --------------------------------------------
    def move_arm_joints(
        self,
        targets: dict[str, float],
        *,
        side: str = "left",
        speed_frac: float | None = None,
        wait: bool = True,
    ) -> dict[str, Any]:
        """Synchronized minimum-jerk arm trajectory via System 0 ``arm.joints``.

        All specified joints start and finish together with zero start/end
        velocity and acceleration.  Optional ``speed_frac`` overrides the peak
        rate for this move only (e.g. 0.13 transit, 0.05 contact).
        """
        cid = f"jt-{secrets.token_hex(3)}"
        payload: dict[str, Any] = {
            "type": "arm.joints",
            "id": cid,
            "side": side,
            "targets": {str(k): float(v) for k, v in targets.items()},
        }
        if speed_frac is not None:
            payload["speed_frac"] = float(speed_frac)
        res = self._ws_command(payload, expect_type="arm.result", cmd_id=cid)
        if not res.get("ok") or not wait:
            return res
        est = float(res.get("duration_s") or 10.0)
        idle = self._wait_arm_idle(timeout=max(25.0, est + 10.0))
        res["final_ee"] = idle.get("ee")
        if not idle.get("ok"):
            res["ok"] = False
            res["message"] = idle.get("message", res.get("message"))
        return res

    def home(self, *, side: str = "left", speed_frac: float | None = DEFAULT_TRANSIT_SPEED,
             wait: bool = True) -> dict[str, Any]:
        """Return to calibrated home_pose.json.

        When ``speed_frac`` is set, first smoothly folds the active arm via
        System 0 minimum-jerk ``arm.joints`` (~4 s) and then invokes ``home``
        to ensure all 14 joints settle on the exact calibrated home pose.
        """
        if speed_frac is not None:
            home_file = REPO / "calibration" / "home_pose.json"
            if home_file.is_file():
                try:
                    home_joints = json.loads(home_file.read_text(encoding="utf-8")).get("joints") or {}
                    prefix = f"{side}_arm_"
                    arm_home = {
                        k[len(prefix):]: float(v)
                        for k, v in home_joints.items()
                        if k.startswith(prefix)
                    }
                    if arm_home:
                        fold = self.move_arm_joints(
                            arm_home, side=side, speed_frac=speed_frac, wait=True
                        )
                        if not fold.get("ok"):
                            return fold
                        # If all remaining joints are already at home, skip extra slow wait
                        st_chk = self.get_state()
                        by_name = {j["name"]: j["pct"] for j in st_chk.get("joints") or []}
                        if all(abs(by_name.get(k, v) - float(v)) <= 3.0 for k, v in home_joints.items()):
                            return {"ok": True, "fast_home": True, "duration_s": fold.get("duration_s")}
                except Exception:
                    pass
        res = self._ws_command({"type": "home"}, expect_type="home.result")
        if not res.get("ok") or not wait:
            return res
        # Wait until joints converge near target_pct
        time.sleep(0.25)
        st = self.get_state()
        targets = {j["name"]: j["target_pct"] for j in st.get("joints") or []}
        settled = self._wait_joints_settled(targets, tol_pct=2.5, timeout=35.0)
        return {"ok": settled["ok"], "home": res, "settled": settled}

    def set_joints_pct(
        self,
        targets: dict[str, float],
        *,
        speed_frac: float | None = None,
        wait: bool = True,
    ) -> dict[str, Any]:
        """Smoothly move specified joints (full names) to target pcts.

        If all joints belong to one arm (left_arm_* or right_arm_*), routes
        through System 0 minimum-jerk ``arm.joints`` for synchronized arrival
        and optional staged ``speed_frac``.
        """
        clean = {str(k): max(0.0, min(100.0, float(v))) for k, v in targets.items()}
        if clean and all(k.startswith("left_arm_") for k in clean):
            return self.move_arm_joints(clean, side="left", speed_frac=speed_frac, wait=wait)
        if clean and all(k.startswith("right_arm_") for k in clean):
            return self.move_arm_joints(clean, side="right", speed_frac=speed_frac, wait=wait)
        ws = _SimpleWS(self.ws_url, timeout=self.timeout)
        try:
            ws.recv_json(timeout=self.timeout)
            for name, pct in clean.items():
                ws.send_json({"type": "joint", "name": name, "pct": pct})
        finally:
            ws.close()
        if not wait:
            return {"ok": True, "targets": clean}
        settled = self._wait_joints_settled(clean, tol_pct=2.5, timeout=35.0)
        return {"ok": settled["ok"], "targets": clean, "settled": settled}

    def work_pose(
        self,
        side: str = "left",
        *,
        speed_frac: float | None = DEFAULT_TRANSIT_SPEED,
        wait: bool = True,
    ) -> dict[str, Any]:
        res = self.move_arm_joints(dict(WORK_POSE_JOINTS), side=side, speed_frac=speed_frac, wait=wait)
        st = self.get_state()
        res["side"] = side
        res["ee"] = (st.get("arm") or {}).get("ee")
        return res

    def set_head(self, pan_pct: float | None = None, tilt_pct: float | None = None, *, wait: bool = True) -> dict[str, Any]:
        targets: dict[str, float] = {}
        if pan_pct is not None:
            targets["head_motor_1"] = max(0.0, min(100.0, float(pan_pct)))
        if tilt_pct is not None:
            targets["head_motor_2"] = max(0.0, min(100.0, float(tilt_pct)))
        if not targets:
            return {"ok": False, "message": "至少指定 pan 或 tilt"}
        ws = _SimpleWS(self.ws_url, timeout=self.timeout)
        try:
            ws.recv_json(timeout=self.timeout)
            for name, pct in targets.items():
                ws.send_json({"type": "joint", "name": name, "pct": pct})
        finally:
            ws.close()
        if not wait:
            return {"ok": True, "targets": targets}
        return self._wait_joints_settled(targets, tol_pct=2.5, timeout=10.0)

    def move_delta(
        self, dx: float, dy: float, dz: float, *, side: str = "left", wait: bool = True
    ) -> dict[str, Any]:
        cid = f"mv-{secrets.token_hex(3)}"
        res = self._ws_command(
            {
                "type": "arm.move",
                "id": cid,
                "side": side,
                "frame": "base",
                "delta": {"x": float(dx), "y": float(dy), "z": float(dz)},
            },
            expect_type="arm.result",
            cmd_id=cid,
        )
        if not res.get("ok") or not wait:
            return res
        idle = self._wait_arm_idle()
        res["final_ee"] = idle.get("ee")
        if not idle.get("ok"):
            res["ok"] = False
            res["message"] = idle.get("message", res.get("message"))
        return res

    def _arm_pcts_from_state(self, st: dict[str, Any], side: str = "left") -> dict[str, float]:
        prefix = f"{side}_arm_"
        return {
            j["name"][len(prefix):]: float(j["pct"])
            for j in st.get("joints") or []
            if j["name"].startswith(prefix)
        }

    def goto_xyz(
        self,
        x: float,
        y: float,
        z: float,
        *,
        side: str = "left",
        pitch_deg: float | None = None,
        wrist_roll_deg: float | None = None,
        speed_frac: float | None = None,
        wait: bool = True,
    ) -> dict[str, Any]:
        """Move gripper tip to exact URDF base-frame (x, y, z[, pitch]) via System 0."""
        st = self.get_state()
        if not st.get("connected") or not st.get("torque") or st.get("estop"):
            return {
                "ok": False,
                "message": f"机器人未就绪: connected={st.get('connected')} torque={st.get('torque')} estop={st.get('estop')}",
            }
        arm = st.get("arm") or {}
        z_table = arm.get("table_height_m")
        clearance = arm.get("table_clearance_m", 0.02)
        # Allow closer vertical grasp descent down to +0.8 cm when explicitly hovering/grasping,
        # while still blocking any table crash.
        min_z = (float(z_table) + 0.008) if z_table is not None else None
        if min_z is not None and float(z) < min_z - 1e-4:
            return {
                "ok": False,
                "message": (
                    f"会低于桌面安全下限：目标 z={float(z) * 100:.1f} cm < "
                    f"{min_z * 100:.1f} cm（桌面 {float(z_table) * 100:.1f} + 0.8 cm，已拒绝）"
                ),
            }
        cur_pcts = self._arm_pcts_from_state(st, side=side)
        cur_xyz = urdf_tip_fk(cur_pcts, side=side)
        ik = urdf_tip_ik(
            (float(x), float(y), float(z)),
            cur_pcts,
            side=side,
            pitch_deg=pitch_deg,
            wrist_roll_deg=wrist_roll_deg,
        )
        if not ik["ok"]:
            return {
                "ok": False,
                "message": f"目标点不可达：URDF IK 误差 {ik['ee_err_m'] * 100:.1f} cm",
                "current_xyz": [round(v, 4) for v in cur_xyz],
                "ik": ik,
            }
        mv = self.move_arm_joints(ik["target_pct"], side=side, speed_frac=speed_frac, wait=wait)
        res: dict[str, Any] = {
            "ok": bool(mv.get("ok")),
            "side": side,
            "target": {"x": round(float(x), 4), "y": round(float(y), 4), "z": round(float(z), 4)},
            "planned_xyz": ik["actual_xyz"],
            "planned_pitch_deg": ik["actual_pitch_deg"],
            "ee_err_m": ik["ee_err_m"],
            "target_pct": ik["target_pct"],
            "duration_s": mv.get("duration_s"),
            "speed_frac": mv.get("speed_frac"),
            "message": mv.get("message"),
        }
        if not wait or not mv.get("ok"):
            return res
        st2 = self.get_state()
        end_pose = urdf_tip_pose(self._arm_pcts_from_state(st2, side=side), side=side)
        res["final_xyz"] = [round(v, 4) for v in end_pose["tip_xyz"]]
        res["final_pitch_deg"] = round(end_pose["pitch_deg"], 1)
        return res

    def set_gripper(
        self,
        width_mm: float,
        *,
        side: str = "left",
        speed_frac: float | None = DEFAULT_GRIPPER_SPEED,
        wait: bool = True,
    ) -> dict[str, Any]:
        cid = f"gr-{secrets.token_hex(3)}"
        payload: dict[str, Any] = {
            "type": "arm.gripper",
            "id": cid,
            "side": side,
            "width_mm": float(width_mm),
        }
        if speed_frac is not None:
            payload["speed_frac"] = float(speed_frac)
        res = self._ws_command(payload, expect_type="arm.result", cmd_id=cid)
        if not res.get("ok") or not wait:
            return res
        idle = self._wait_arm_idle()
        if not idle.get("ok"):
            res["ok"] = False
            res["message"] = idle.get("message", res.get("message"))
        return res

    def rotate_roll(self, delta_deg: float, *, side: str = "left", wait: bool = True) -> dict[str, Any]:
        cid = f"rl-{secrets.token_hex(3)}"
        res = self._ws_command(
            {"type": "arm.roll", "id": cid, "side": side, "delta_deg": float(delta_deg)},
            expect_type="arm.result",
            cmd_id=cid,
        )
        if not res.get("ok") or not wait:
            return res
        idle = self._wait_arm_idle()
        if not idle.get("ok"):
            res["ok"] = False
            res["message"] = idle.get("message", res.get("message"))
        return res

    def move_base(self, vx: float, vy: float, vtheta_deg: float, duration_s: float) -> dict[str, Any]:
        if duration_s <= 0 or duration_s > MAX_BASE_DURATION_S:
            return {"ok": False, "message": f"底盘单次运动时长需在 0–{MAX_BASE_DURATION_S} s 内"}
        vx = max(-MAX_BASE_SPEED_MPS, min(MAX_BASE_SPEED_MPS, float(vx)))
        vy = max(-MAX_BASE_SPEED_MPS, min(MAX_BASE_SPEED_MPS, float(vy)))
        vtheta = max(-MAX_BASE_ROT_DEG_S, min(MAX_BASE_ROT_DEG_S, float(vtheta_deg)))
        ws = _SimpleWS(self.ws_url, timeout=self.timeout)
        try:
            ws.recv_json(timeout=self.timeout)
            deadline = time.monotonic() + duration_s
            while time.monotonic() < deadline:
                ws.send_json({"type": "base", "x": vx, "y": vy, "theta": vtheta})
                time.sleep(min(0.15, max(0.0, deadline - time.monotonic())))
        finally:
            try:
                ws.send_json({"type": "base_stop"})
            except Exception:
                pass
            ws.close()
        return {"ok": True, "vx": vx, "vy": vy, "vtheta_deg": vtheta, "duration_s": duration_s}

    # -- Scene & pixel-to-table hand-eye skills ------------------------------
    def list_scenes(self) -> dict[str, Any]:
        return self._http_get_json("/api/scenes")

    def get_scene(self, name: str) -> dict[str, Any]:
        # Prefer Pi scene; fall back to local repo calibration/scenes/<name>.json
        try:
            res = self._http_get_json(f"/api/scenes/{urllib.parse.quote(name)}")
            if res.get("ok") and isinstance(res.get("data"), dict):
                return res["data"]
        except Exception:
            pass
        local = SCENES_DIR / f"{name}.json"
        if local.is_file():
            return json.loads(local.read_text(encoding="utf-8"))
        raise FileNotFoundError(f"找不到场景 {name!r}（Pi 与本地 {local} 均不存在）")

    def save_and_load_scene(self, name: str, payload: dict[str, Any]) -> dict[str, Any]:
        SCENES_DIR.mkdir(parents=True, exist_ok=True)
        local = SCENES_DIR / f"{name}.json"
        local.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        pi_res = self._http_post_json(f"/api/scenes/{urllib.parse.quote(name)}", payload)
        return {"ok": bool(pi_res.get("ok")), "local_path": str(local), "pi": pi_res}

    def load_scene(self, name: str) -> dict[str, Any]:
        self._ws_command({"type": "scene.load", "name": name})
        time.sleep(0.2)
        return {"ok": True, "arm": (self.get_state().get("arm") or {})}

    def pixel_to_table(self, scene_name: str, u: float, v: float) -> dict[str, Any]:
        data = self.get_scene(scene_name)
        H = data.get("H")
        z_table = data.get("z_table")
        if H is None or z_table is None:
            raise ValueError(f"场景 {scene_name!r} 缺少 H 或 z_table")
        x, y = apply_homography(H, float(u), float(v))
        return {"ok": True, "scene": scene_name, "pixel": [u, v],
                "x": round(x, 4), "y": round(y, 4), "z_table": round(float(z_table), 4)}

    def record_cal_point(self, out_dir: str | Path, index: int, *, side: str = "left") -> dict[str, Any]:
        """Record one hand-eye calibration point: live EE (base frame) + head snapshot."""
        st = self.get_state()
        # Ensure we read EE for the requested side
        arm = st.get("arm") or {}
        if arm.get("side") != side:
            # Switch side via a zero-op stop on that side, or compute from current state
            self.arm_stop(side=side)
            time.sleep(0.15)
            st = self.get_state()
            arm = st.get("arm") or {}
        ee = arm.get("ee")
        if not ee:
            return {"ok": False, "message": "无法读取末端坐标 ee"}
        out = Path(out_dir)
        out.mkdir(parents=True, exist_ok=True)
        snaps = self.snap(out, cameras=("head",), grid=True, prefix=f"cal_{index}")
        prefix_arm = f"{side}_arm_"
        rec = {
            "index": index,
            "side": side,
            "ee": ee,
            "arm_joints_pct": {
                j["name"][len(prefix_arm):]: j["pct"]
                for j in st.get("joints") or []
                if j["name"].startswith(prefix_arm)
            },
            "head_joints": {
                j["name"]: j["pct"]
                for j in st.get("joints") or []
                if j["name"].startswith("head_")
            },
            "image": snaps["files"]["head"],
            "grid_image": snaps["files"].get("head_grid"),
            "ts": datetime.now(timezone.utc).isoformat(),
        }
        rec_path = out / f"cal_{index}.json"
        rec_path.write_text(json.dumps(rec, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        return {"ok": True, "record": rec, "path": str(rec_path)}

    def hover_pixel(
        self,
        scene_name: str,
        u: float,
        v: float,
        *,
        height_cm: float = 10.0,
        pitch_deg: float | None = -80.0,
        side: str = "left",
        speed_frac: float = DEFAULT_TRANSIT_SPEED,
        dry_run: bool = False,
    ) -> dict[str, Any]:
        pt = self.pixel_to_table(scene_name, u, v)
        target_z = pt["z_table"] + height_cm / 100.0
        plan = {
            "x": pt["x"],
            "y": pt["y"],
            "z": round(target_z, 4),
            "pitch_deg": pitch_deg,
            "scene": scene_name,
            "side": side,
        }
        if dry_run:
            ik = urdf_tip_ik((plan["x"], plan["y"], plan["z"]), WORK_POSE_JOINTS,
                             side=side, pitch_deg=pitch_deg)
            return {"ok": ik["ok"], "dry_run": True, "plan": plan, "ik": ik}
        res = self.goto_xyz(
            plan["x"], plan["y"], plan["z"],
            side=side, pitch_deg=pitch_deg, speed_frac=speed_frac, wait=True,
        )
        res["plan"] = plan
        return res

    def _check_gripper_holding(
        self, side: str, cmd_mm: float
    ) -> dict[str, Any]:
        """Zero-latency proprioceptive grasp/hold check via Pi joint telemetry.

        With 30% hardware Torque_Limit, pinching an object stalls the jaw wider
        than ``cmd_mm`` (stall_gap >= 3.0 mm) and/or sustains load >= 40.
        """
        st = self.get_state()
        grip_joint = next(
            (j for j in (st.get("joints") or []) if j["name"] == f"{side}_arm_gripper"),
            {},
        )
        actual_mm = float((st.get("arm") or {}).get("gripper_mm") or 0.0)
        grip_load = float(grip_joint.get("load") or 0.0)
        stall_gap_mm = round(actual_mm - float(cmd_mm), 1)
        holding = (stall_gap_mm >= 3.0) or (grip_load >= 40.0)
        return {
            "holding": holding,
            "cmd_mm": float(cmd_mm),
            "actual_mm": round(actual_mm, 1),
            "stall_gap_mm": stall_gap_mm,
            "grip_load": grip_load,
        }

    def pick_at_pixel(
        self,
        scene_name: str,
        u: float,
        v: float,
        *,
        side: str = "left",
        grip_mm: float = 14.0,
        open_mm: float = 68.0,
        hover_cm: float = 10.0,
        grasp_cm: float = 0.9,
        pitch_deg: float = -90.0,
        transit_speed: float = DEFAULT_TRANSIT_SPEED,
        approach_speed: float = DEFAULT_APPROACH_SPEED,
        lift_speed: float = DEFAULT_LIFT_SPEED,
        gripper_speed: float = DEFAULT_GRIPPER_SPEED,
        verify_grasp: bool = True,
        max_retries: int = 2,
        retry_step_cm: float = 0.6,
        dry_run: bool = False,
    ) -> dict[str, Any]:
        """System 1 atomic top-down pick at head-camera pixel ``(u, v)``.

        Pre-solves branch-consistent 5-DoF URDF IK for hover & grasp before
        moving, then executes with closed-loop proprioceptive verification and
        automatic adaptive retries:
          1. Transit to hover above ``(u, v)`` while opening gripper (fast)
          2. Vertical downward straddle descent to ``grasp_cm`` (slow)
          3. Pinch close to ``grip_mm`` (torque-limited at 30%)
          4. Proprioceptive grasp check (stall width / load); if empty air,
             automatically re-opens slightly above and retries deeper/tighter
             up to ``max_retries`` times (never retries on safety faults)
          5. Lift to ``hover_cm`` + post-lift retention check so slipped
             objects trigger a retry instead of carrying empty air
        """
        t_start = time.monotonic()
        pt = self.pixel_to_table(scene_name, u, v)
        z_table = float(pt["z_table"])
        grasp_cm_safe = max(0.3, float(grasp_cm))
        hover_cm_safe = max(grasp_cm_safe + 4.0, float(hover_cm))
        z_hover = round(z_table + hover_cm_safe / 100.0, 4)
        z_grasp = round(z_table + grasp_cm_safe / 100.0, 4)

        # Read live seed when not dry-running; fall back to WORK_POSE_JOINTS offline
        seed = dict(WORK_POSE_JOINTS)
        gripper_max_mm = 70.0
        if not dry_run:
            st = self.get_state()
            if not st.get("connected") or not st.get("torque") or st.get("estop"):
                return {
                    "ok": False,
                    "message": (f"机器人未就绪: connected={st.get('connected')} "
                                f"torque={st.get('torque')} estop={st.get('estop')}"),
                }
            seed = self._arm_pcts_from_state(st, side=side) or seed
            gripper_max_mm = float((st.get("arm") or {}).get("gripper_max_mm") or 70.0)

        # Pre-solve both hover and nominal grasp IK before issuing any motor command
        ik_hover = urdf_tip_ik((pt["x"], pt["y"], z_hover), seed, side=side, pitch_deg=pitch_deg)
        if not ik_hover["ok"]:
            return {
                "ok": False,
                "stage": "plan_hover",
                "message": f"悬停点不可达：URDF IK 误差 {ik_hover['ee_err_m'] * 100:.1f} cm",
                "point": pt,
                "ik_hover": ik_hover,
            }
        ik_grasp = urdf_tip_ik(
            (pt["x"], pt["y"], z_grasp),
            ik_hover["target_pct"],
            side=side,
            pitch_deg=pitch_deg,
        )
        if not ik_grasp["ok"]:
            return {
                "ok": False,
                "stage": "plan_grasp",
                "message": f"抓取点不可达：URDF IK 误差 {ik_grasp['ee_err_m'] * 100:.1f} cm",
                "point": pt,
                "ik_hover": ik_hover,
                "ik_grasp": ik_grasp,
            }

        open_pct = round(max(0.0, min(100.0, float(open_mm) / gripper_max_mm * 100.0)), 1)
        grasp_pose_check = urdf_tip_pose(
            {**ik_grasp["target_pct"], "gripper": open_pct}, side=side
        )
        plan = {
            "scene": scene_name,
            "side": side,
            "pixel": [float(u), float(v)],
            "table_xy": [pt["x"], pt["y"]],
            "z_table": z_table,
            "max_retries": max(0, int(max_retries)),
            "hover": {
                "xyz": [pt["x"], pt["y"], z_hover],
                "actual_xyz": ik_hover["actual_xyz"],
                "pitch_deg": ik_hover["actual_pitch_deg"],
                "ee_err_m": ik_hover["ee_err_m"],
                "joints": {**ik_hover["target_pct"], "gripper": open_pct},
            },
            "grasp": {
                "xyz": [pt["x"], pt["y"], z_grasp],
                "actual_xyz": ik_grasp["actual_xyz"],
                "pitch_deg": ik_grasp["actual_pitch_deg"],
                "ee_err_m": ik_grasp["ee_err_m"],
                "moving_jaw_z": round(grasp_pose_check["moving_tip_xyz"][2], 4),
                "joints": ik_grasp["target_pct"],
                "grip_mm": float(grip_mm),
            },
            "speeds": {
                "transit": transit_speed,
                "approach": approach_speed,
                "lift": lift_speed,
                "gripper": gripper_speed,
            },
        }
        if dry_run:
            return {"ok": True, "dry_run": True, "plan": plan}

        trace: list[dict[str, Any]] = []
        # Phase 1: Transit to hover + open gripper simultaneously
        r1 = self.move_arm_joints(
            plan["hover"]["joints"], side=side, speed_frac=transit_speed, wait=True
        )
        trace.append({"step": "hover_and_open", "ok": r1.get("ok"),
                      "duration_s": r1.get("duration_s"), "message": r1.get("message")})
        if not r1.get("ok"):
            return {"ok": False, "failed_step": "hover_and_open", "plan": plan, "trace": trace}

        total_attempts = 1 + max(0, int(max_retries))
        last_check: dict[str, Any] = {}
        for attempt in range(1, total_attempts + 1):
            # Adaptive adjustment on retries: descend slightly deeper (clamped safely)
            # and close slightly tighter so thin/shifted objects are still pinched.
            if attempt == 1:
                cur_grasp_cm = grasp_cm_safe
                cur_grip_mm = float(grip_mm)
                cur_ik = ik_grasp
            else:
                cur_grasp_cm = max(-0.8, grasp_cm_safe - (attempt - 1) * float(retry_step_cm))
                cur_grip_mm = max(6.0, float(grip_mm) - (attempt - 1) * 2.5)
                z_try = round(z_table + cur_grasp_cm / 100.0, 4)
                cur_ik = urdf_tip_ik(
                    (pt["x"], pt["y"], z_try),
                    ik_hover["target_pct"],
                    side=side,
                    pitch_deg=pitch_deg,
                )
                if not cur_ik["ok"]:
                    trace.append({
                        "step": f"retry_{attempt}_plan",
                        "ok": False,
                        "message": f"重试深度 {cur_grasp_cm:.1f} cm 不可达，停止重试",
                    })
                    break
                # Re-open at hover before next descent attempt
                r_reopen = self.move_arm_joints(
                    plan["hover"]["joints"], side=side, speed_frac=lift_speed, wait=True
                )
                trace.append({
                    "step": f"retry_{attempt}_reopen",
                    "ok": r_reopen.get("ok"),
                    "grasp_cm": round(cur_grasp_cm, 2),
                    "grip_mm": round(cur_grip_mm, 1),
                    "duration_s": r_reopen.get("duration_s"),
                })
                if not r_reopen.get("ok"):
                    return {"ok": False, "failed_step": f"retry_{attempt}_reopen",
                            "attempts": attempt, "plan": plan, "trace": trace}

            # Phase 2: Slow vertical descent to grasp height
            r2 = self.move_arm_joints(
                cur_ik["target_pct"], side=side, speed_frac=approach_speed, wait=True
            )
            trace.append({
                "step": "descend" if attempt == 1 else f"retry_{attempt}_descend",
                "ok": r2.get("ok"),
                "attempt": attempt,
                "grasp_cm": round(cur_grasp_cm, 2),
                "duration_s": r2.get("duration_s"),
                "message": r2.get("message"),
            })
            if not r2.get("ok"):
                return {"ok": False, "failed_step": "descend", "attempts": attempt,
                        "plan": plan, "trace": trace}

            # Phase 3: Pinch close gripper (hardware torque limit 30% prevents crush)
            r3 = self.set_gripper(
                cur_grip_mm, side=side, speed_frac=min(gripper_speed, 0.38), wait=True
            )
            trace.append({
                "step": "grasp" if attempt == 1 else f"retry_{attempt}_grasp",
                "ok": r3.get("ok"),
                "attempt": attempt,
                "message": r3.get("message"),
            })
            if not r3.get("ok"):
                return {"ok": False, "failed_step": "grasp", "attempts": attempt,
                        "plan": plan, "trace": trace}

            # Phase 4: Proprioceptive grasp check right after pinch
            last_check = self._check_gripper_holding(side, cur_grip_mm)
            grasp_verified = bool(last_check["holding"])
            trace.append({
                "step": "verify_grasp" if attempt == 1 else f"retry_{attempt}_verify_grasp",
                "ok": grasp_verified if verify_grasp else True,
                "attempt": attempt,
                "grasp_verified": grasp_verified,
                **{k: v for k, v in last_check.items() if k != "holding"},
            })
            if verify_grasp and not grasp_verified:
                continue  # Try next deeper/tighter attempt

            # Phase 5: Lift smoothly back to hover height
            r4 = self.move_arm_joints(
                ik_hover["target_pct"], side=side, speed_frac=lift_speed, wait=True
            )
            trace.append({
                "step": "lift" if attempt == 1 else f"retry_{attempt}_lift",
                "ok": r4.get("ok"),
                "attempt": attempt,
                "duration_s": r4.get("duration_s"),
                "message": r4.get("message"),
            })
            if not r4.get("ok"):
                return {"ok": False, "failed_step": "lift", "attempts": attempt,
                        "plan": plan, "trace": trace}

            # Phase 6: Post-lift retention check (catch slips during lift!)
            hold_check = self._check_gripper_holding(side, cur_grip_mm)
            hold_verified = bool(hold_check["holding"])
            trace.append({
                "step": "verify_hold" if attempt == 1 else f"retry_{attempt}_verify_hold",
                "ok": hold_verified if verify_grasp else True,
                "attempt": attempt,
                "hold_verified": hold_verified,
                **{k: v for k, v in hold_check.items() if k != "holding"},
            })
            if verify_grasp and not hold_verified:
                last_check = hold_check
                continue  # Object slipped during lift -> retry!

            return {
                "ok": True,
                "grasp_verified": grasp_verified and hold_verified,
                "attempts": attempt,
                "elapsed_s": round(time.monotonic() - t_start, 2),
                "plan": plan,
                "trace": trace,
            }

        # All attempts exhausted without verified grasp: retreat safely to hover
        self.move_arm_joints(
            plan["hover"]["joints"], side=side, speed_frac=lift_speed, wait=True
        )
        return {
            "ok": False,
            "failed_step": "verify_grasp",
            "grasp_verified": False,
            "attempts": total_attempts,
            "message": (
                f"连续 {total_attempts} 次尝试均未检测到夹住物体"
                f"（最后一次 目标 {last_check.get('cmd_mm')}mm / 实测 {last_check.get('actual_mm')}mm，"
                f"负载 {last_check.get('grip_load')}），已抬起中止，未继续投篮"
            ),
            "elapsed_s": round(time.monotonic() - t_start, 2),
            "plan": plan,
            "trace": trace,
        }

    def place_in_basket(
        self,
        *,
        side: str = "left",
        slot: str = "left",
        open_mm: float = 68.0,
        transit_speed: float = DEFAULT_TRANSIT_SPEED,
        gripper_speed: float = DEFAULT_GRIPPER_SPEED,
        return_home: bool = True,
        dry_run: bool = False,
    ) -> dict[str, Any]:
        """System 1 atomic place: carry to front basket, release, optionally fold home."""
        t_start = time.monotonic()
        drop_joints = BASKET_DROP_POSES.get((side, slot)) or BASKET_DROP_POSES.get((side, side))
        if drop_joints is None:
            return {"ok": False, "message": f"未定义篮子投放位姿: side={side}, slot={slot}"}
        drop_pose = urdf_tip_pose(drop_joints, side=side)
        plan = {
            "side": side,
            "slot": slot,
            "drop_joints": dict(drop_joints),
            "drop_tip_xyz": [round(v, 4) for v in drop_pose["tip_xyz"]],
            "open_mm": float(open_mm),
            "return_home": bool(return_home),
            "transit_speed": transit_speed,
        }
        if dry_run:
            return {"ok": True, "dry_run": True, "plan": plan}

        trace: list[dict[str, Any]] = []
        r1 = self.move_arm_joints(drop_joints, side=side, speed_frac=transit_speed, wait=True)
        trace.append({"step": "carry_to_basket", "ok": r1.get("ok"),
                      "duration_s": r1.get("duration_s"), "message": r1.get("message")})
        if not r1.get("ok"):
            return {"ok": False, "failed_step": "carry_to_basket", "plan": plan, "trace": trace}

        r2 = self.set_gripper(open_mm, side=side, speed_frac=gripper_speed, wait=True)
        trace.append({"step": "release", "ok": r2.get("ok"), "message": r2.get("message")})
        if not r2.get("ok"):
            return {"ok": False, "failed_step": "release", "plan": plan, "trace": trace}

        if return_home:
            r3 = self.home(side=side, speed_frac=transit_speed, wait=True)
            trace.append({"step": "home", "ok": r3.get("ok"), "message": r3.get("message")})
            if not r3.get("ok"):
                return {"ok": False, "failed_step": "home", "plan": plan, "trace": trace}

        return {
            "ok": True,
            "elapsed_s": round(time.monotonic() - t_start, 2),
            "plan": plan,
            "trace": trace,
        }

    def pick_to_basket(
        self,
        scene_name: str,
        u: float,
        v: float,
        *,
        side: str = "left",
        slot: str = "left",
        grip_mm: float = 14.0,
        open_mm: float = 68.0,
        hover_cm: float = 10.0,
        grasp_cm: float = 0.9,
        pitch_deg: float = -90.0,
        transit_speed: float = DEFAULT_TRANSIT_SPEED,
        approach_speed: float = DEFAULT_APPROACH_SPEED,
        verify_grasp: bool = True,
        max_retries: int = 2,
        return_home: bool = True,
        dry_run: bool = False,
    ) -> dict[str, Any]:
        """End-to-end System 1 atomic pick-from-table + verify/retry + place-in-basket."""
        t_start = time.monotonic()
        pick_res = self.pick_at_pixel(
            scene_name, u, v,
            side=side,
            grip_mm=grip_mm,
            open_mm=open_mm,
            hover_cm=hover_cm,
            grasp_cm=grasp_cm,
            pitch_deg=pitch_deg,
            transit_speed=transit_speed,
            approach_speed=approach_speed,
            verify_grasp=verify_grasp,
            max_retries=max_retries,
            dry_run=dry_run,
        )
        if not pick_res.get("ok"):
            return {"ok": False, "phase": "pick", "pick": pick_res}
        place_res = self.place_in_basket(
            side=side,
            slot=slot,
            open_mm=open_mm,
            transit_speed=transit_speed,
            return_home=return_home,
            dry_run=dry_run,
        )
        return {
            "ok": bool(place_res.get("ok")),
            "dry_run": dry_run,
            "elapsed_s": round(time.monotonic() - t_start, 2),
            "pick": pick_res,
            "place": place_res,
        }

    def push_pixels(
        self,
        scene_name: str,
        u1: float,
        v1: float,
        u2: float,
        v2: float,
        *,
        push_height_cm: float = 3.0,
        hover_height_cm: float = 9.0,
        pitch_deg: float = -75.0,
        side: str = "left",
        transit_speed: float = DEFAULT_TRANSIT_SPEED,
        push_speed: float = DEFAULT_APPROACH_SPEED,
        dry_run: bool = False,
    ) -> dict[str, Any]:
        p1 = self.pixel_to_table(scene_name, u1, v1)
        p2 = self.pixel_to_table(scene_name, u2, v2)
        z_hover = round(p1["z_table"] + hover_height_cm / 100.0, 4)
        z_push = round(p1["z_table"] + push_height_cm / 100.0, 4)
        waypoints = [
            ("hover_start", p1["x"], p1["y"], z_hover, transit_speed),
            ("descend", p1["x"], p1["y"], z_push, push_speed),
            ("push_end", p2["x"], p2["y"], z_push, push_speed),
            ("lift", p2["x"], p2["y"], z_hover, transit_speed),
        ]
        if dry_run:
            return {"ok": True, "dry_run": True, "waypoints": waypoints}
        trace = []
        for label, x, y, z, spd in waypoints:
            res = self.goto_xyz(x, y, z, side=side, pitch_deg=pitch_deg, speed_frac=spd, wait=True)
            trace.append({"step": label, "ok": res.get("ok"), "message": res.get("message"),
                          "xyz": res.get("final_xyz")})
            if not res.get("ok"):
                return {"ok": False, "failed_step": label, "trace": trace}
        return {"ok": True, "trace": trace}


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------
def _parse_xy_pair(text: str) -> tuple[float, float]:
    parts = text.split(",")
    if len(parts) != 2:
        raise argparse.ArgumentTypeError(f"期望 u,v 格式，收到 {text!r}")
    return float(parts[0]), float(parts[1])


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="XLeRobot Robot Skills CLI (Pi dashboard client)")
    parser.add_argument("--url", default=DEFAULT_URL, help=f"Dashboard URL (default: {DEFAULT_URL})")
    sub = parser.add_subparsers(dest="cmd", required=True)

    sub.add_parser("state", help="Print live robot summary")

    p_snap = sub.add_parser("snap", help="Capture head/left/right camera snapshots")
    p_snap.add_argument("--out", default="/tmp/xlerobot_snaps")
    p_snap.add_argument("--grid", action="store_true", help="Also write head_grid.jpg with pixel grid")
    p_snap.add_argument("--cameras", default="head,left,right")

    p_work = sub.add_parser("work", help="Unfold arm to safe work pose")
    p_work.add_argument("--side", choices=("left", "right"), default="left")

    sub.add_parser("home", help="Return all 14 joints to calibrated home_pose.json")

    p_mv = sub.add_parser("move", help="Relative base-frame delta move (metres, <= 0.10 m)")
    p_mv.add_argument("--side", choices=("left", "right"), default="left")
    p_mv.add_argument("--dx", type=float, default=0.0)
    p_mv.add_argument("--dy", type=float, default=0.0)
    p_mv.add_argument("--dz", type=float, default=0.0)

    p_gt = sub.add_parser("goto", help="Absolute base-frame move (metres, 5-DoF URDF IK)")
    p_gt.add_argument("--side", choices=("left", "right"), default="left")
    p_gt.add_argument("--x", type=float, required=True)
    p_gt.add_argument("--y", type=float, required=True)
    p_gt.add_argument("--z", type=float, required=True)
    p_gt.add_argument("--pitch", type=float, default=None, help="Optional gripper pitch deg (e.g. -80 = top-down)")
    p_gt.add_argument("--speed", type=float, default=None, help="Optional per-move speed_frac (e.g. 0.13)")

    p_gr = sub.add_parser("gripper", help="Set gripper width in mm (0..70)")
    p_gr.add_argument("--side", choices=("left", "right"), default="left")
    p_gr.add_argument("--mm", type=float, required=True)
    p_gr.add_argument("--speed", type=float, default=DEFAULT_GRIPPER_SPEED)

    p_rl = sub.add_parser("roll", help="Rotate wrist roll by delta degrees (-90..90)")
    p_rl.add_argument("--side", choices=("left", "right"), default="left")
    p_rl.add_argument("--deg", type=float, required=True)

    p_hd = sub.add_parser("head", help="Set head pan / tilt percentage (0..100)")
    p_hd.add_argument("--pan", type=float, default=None)
    p_hd.add_argument("--tilt", type=float, default=None)

    p_jt = sub.add_parser("joints", help="Smoothly move joints to pct targets (e.g. left_arm_wrist_flex=94)")
    p_jt.add_argument("pairs", nargs="+", help="name=pct pairs")
    p_jt.add_argument("--speed", type=float, default=None, help="Optional per-move speed_frac (0.01..0.18)")

    p_bs = sub.add_parser("base", help="Short bounded base move (auto base_stop)")
    p_bs.add_argument("--vx", type=float, default=0.0)
    p_bs.add_argument("--vy", type=float, default=0.0)
    p_bs.add_argument("--vtheta", type=float, default=0.0)
    p_bs.add_argument("--duration", type=float, required=True)

    sub.add_parser("release", help="Release torque (support arms first!)")
    sub.add_parser("enable", help="Enable torque")
    p_sp = sub.add_parser("speed", help="Set max joint speed fraction/s (0.01..0.30, e.g. 0.04 = 4%/s)")
    p_sp.add_argument("frac", type=float)
    sub.add_parser("estop", help="Trigger E-STOP")
    sub.add_parser("clear-estop", help="Clear E-STOP")

    p_cp = sub.add_parser("cal-point", help="Record 1 hand-eye calibration point (EE + head photo)")
    p_cp.add_argument("--out", required=True)
    p_cp.add_argument("--index", type=int, required=True)
    p_cp.add_argument("--side", choices=("left", "right"), default="left")

    p_sc = sub.add_parser("scene", help="Scene & homography management")
    sc_sub = p_sc.add_subparsers(dest="scene_cmd", required=True)
    sc_sub.add_parser("list")
    p_sc_load = sc_sub.add_parser("load")
    p_sc_load.add_argument("name")
    p_sc_show = sc_sub.add_parser("show")
    p_sc_show.add_argument("name")
    p_sc_fit = sc_sub.add_parser("fit", help="Fit homography from recorded cal-points + pixels")
    p_sc_fit.add_argument("name")
    p_sc_fit.add_argument("--from-dir", required=True, help="Directory with cal_1.json .. cal_N.json")
    p_sc_fit.add_argument("--pixels", nargs="+", type=_parse_xy_pair, required=True,
                          help="Matching pixel u,v list in index order (1..N)")
    p_sc_fit.add_argument("--z-offset-cm", type=float, default=0.0,
                          help="Optional offset added to mean EE z (cm)")

    p_p2t = sub.add_parser("pixel-to-table", help="Project pixel (u,v) -> base (x,y,z_table)")
    p_p2t.add_argument("--scene", required=True)
    p_p2t.add_argument("--u", type=float, required=True)
    p_p2t.add_argument("--v", type=float, required=True)

    p_hv = sub.add_parser("hover-pixel", help="Hover arm above pixel (u,v)")
    p_hv.add_argument("--scene", required=True)
    p_hv.add_argument("--u", type=float, required=True)
    p_hv.add_argument("--v", type=float, required=True)
    p_hv.add_argument("--height-cm", type=float, default=10.0)
    p_hv.add_argument("--pitch", type=float, default=-80.0)
    p_hv.add_argument("--side", choices=("left", "right"), default="left")
    p_hv.add_argument("--speed", type=float, default=DEFAULT_TRANSIT_SPEED)
    p_hv.add_argument("--dry-run", action="store_true")

    p_pk = sub.add_parser("pick-pixel", help="System 1 atomic top-down pick at pixel (u,v)")
    p_pk.add_argument("--scene", required=True)
    p_pk.add_argument("--u", type=float, required=True)
    p_pk.add_argument("--v", type=float, required=True)
    p_pk.add_argument("--side", choices=("left", "right"), default="left")
    p_pk.add_argument("--grip-mm", type=float, default=14.0)
    p_pk.add_argument("--open-mm", type=float, default=68.0)
    p_pk.add_argument("--hover-cm", type=float, default=10.0)
    p_pk.add_argument("--grasp-cm", type=float, default=0.9)
    p_pk.add_argument("--pitch", type=float, default=-90.0)
    p_pk.add_argument("--transit-speed", type=float, default=DEFAULT_TRANSIT_SPEED)
    p_pk.add_argument("--approach-speed", type=float, default=DEFAULT_APPROACH_SPEED)
    p_pk.add_argument("--max-retries", type=int, default=2, help="Auto adaptive grasp retries on air miss (default 2)")
    p_pk.add_argument("--no-verify", action="store_true", help="Skip proprioceptive grasp check")
    p_pk.add_argument("--dry-run", action="store_true")

    p_pl = sub.add_parser("place-basket", help="System 1 atomic drop into front basket (+ home)")
    p_pl.add_argument("--side", choices=("left", "right"), default="left")
    p_pl.add_argument("--slot", choices=("left", "center", "right"), default="left")
    p_pl.add_argument("--open-mm", type=float, default=68.0)
    p_pl.add_argument("--transit-speed", type=float, default=DEFAULT_TRANSIT_SPEED)
    p_pl.add_argument("--no-home", action="store_true")
    p_pl.add_argument("--dry-run", action="store_true")

    p_p2b = sub.add_parser("pick-to-basket", help="End-to-end atomic pick at (u,v) -> verify -> basket -> home")
    p_p2b.add_argument("--scene", required=True)
    p_p2b.add_argument("--u", type=float, required=True)
    p_p2b.add_argument("--v", type=float, required=True)
    p_p2b.add_argument("--side", choices=("left", "right"), default="left")
    p_p2b.add_argument("--slot", choices=("left", "center", "right"), default="left")
    p_p2b.add_argument("--grip-mm", type=float, default=14.0)
    p_p2b.add_argument("--open-mm", type=float, default=68.0)
    p_p2b.add_argument("--hover-cm", type=float, default=10.0)
    p_p2b.add_argument("--grasp-cm", type=float, default=0.9)
    p_p2b.add_argument("--pitch", type=float, default=-90.0)
    p_p2b.add_argument("--transit-speed", type=float, default=DEFAULT_TRANSIT_SPEED)
    p_p2b.add_argument("--approach-speed", type=float, default=DEFAULT_APPROACH_SPEED)
    p_p2b.add_argument("--max-retries", type=int, default=2, help="Auto adaptive grasp retries on air miss (default 2)")
    p_p2b.add_argument("--no-verify", action="store_true")
    p_p2b.add_argument("--no-home", action="store_true")
    p_p2b.add_argument("--dry-run", action="store_true")

    p_ps = sub.add_parser("push-pixels", help="Push from pixel (u1,v1) to (u2,v2)")
    p_ps.add_argument("--scene", required=True)
    p_ps.add_argument("--u1", type=float, required=True)
    p_ps.add_argument("--v1", type=float, required=True)
    p_ps.add_argument("--u2", type=float, required=True)
    p_ps.add_argument("--v2", type=float, required=True)
    p_ps.add_argument("--push-height-cm", type=float, default=3.0)
    p_ps.add_argument("--hover-height-cm", type=float, default=9.0)
    p_ps.add_argument("--side", choices=("left", "right"), default="left")
    p_ps.add_argument("--dry-run", action="store_true")

    args = parser.parse_args(argv)
    skills = RobotSkills(base_url=args.url)

    def _on_signal(signum, _frame):
        try:
            skills.arm_stop()
            skills.base_stop()
        except Exception:
            pass
        sys.exit(128 + signum)

    signal.signal(signal.SIGINT, _on_signal)
    signal.signal(signal.SIGTERM, _on_signal)

    if args.cmd == "state":
        res = skills.summary()
    elif args.cmd == "snap":
        cams = tuple(c.strip() for c in args.cameras.split(",") if c.strip())
        res = skills.snap(args.out, cameras=cams, grid=args.grid)
    elif args.cmd == "work":
        res = skills.work_pose(side=args.side)
    elif args.cmd == "home":
        res = skills.home()
    elif args.cmd == "move":
        res = skills.move_delta(args.dx, args.dy, args.dz, side=args.side)
    elif args.cmd == "goto":
        res = skills.goto_xyz(
            args.x, args.y, args.z, side=args.side, pitch_deg=args.pitch, speed_frac=args.speed
        )
    elif args.cmd == "gripper":
        res = skills.set_gripper(args.mm, side=args.side, speed_frac=args.speed)
    elif args.cmd == "roll":
        res = skills.rotate_roll(args.deg, side=args.side)
    elif args.cmd == "head":
        res = skills.set_head(args.pan, args.tilt)
    elif args.cmd == "joints":
        targets = {}
        for item in args.pairs:
            k, v = item.split("=", 1)
            targets[k.strip()] = float(v)
        res = skills.set_joints_pct(targets, speed_frac=args.speed)
    elif args.cmd == "base":
        res = skills.move_base(args.vx, args.vy, args.vtheta, args.duration)
    elif args.cmd == "release":
        res = skills.release_torque()
    elif args.cmd == "enable":
        res = skills.enable_torque()
    elif args.cmd == "speed":
        res = skills.set_speed(args.frac)
    elif args.cmd == "estop":
        res = skills.estop()
    elif args.cmd == "clear-estop":
        res = skills.clear_estop()
    elif args.cmd == "cal-point":
        res = skills.record_cal_point(args.out, args.index, side=args.side)
    elif args.cmd == "scene":
        if args.scene_cmd == "list":
            res = skills.list_scenes()
        elif args.scene_cmd == "load":
            res = skills.load_scene(args.name)
        elif args.scene_cmd == "show":
            res = skills.get_scene(args.name)
        elif args.scene_cmd == "fit":
            cal_dir = Path(args.from_dir)
            recs = []
            for idx in range(1, len(args.pixels) + 1):
                p = cal_dir / f"cal_{idx}.json"
                if not p.is_file():
                    raise FileNotFoundError(f"缺少标定点文件: {p}")
                recs.append(json.loads(p.read_text(encoding="utf-8")))
            world_xy = []
            z_vals = []
            for r in recs:
                if r.get("arm_joints_pct"):
                    tx, ty, tz = urdf_tip_fk(r["arm_joints_pct"], side=r.get("side", "left"))
                    world_xy.append((tx, ty))
                    z_vals.append(tz)
                else:
                    world_xy.append((r["ee"]["x"], r["ee"]["y"]))
                    z_vals.append(r["ee"]["z"])
            z_mean = sum(z_vals) / len(z_vals) + args.z_offset_cm / 100.0
            H, errs = fit_homography(args.pixels, world_xy)
            payload = {
                "frame": "base_urdf",
                "z_table": round(z_mean, 4),
                "H": H,
                "points": [
                    {
                        "index": r["index"],
                        "pixel": [float(u), float(v)],
                        "tip_xyz": [round(wx, 4), round(wy, 4), round(wz, 4)],
                        "reproj_err_mm": round(err * 1000.0, 2),
                    }
                    for r, (u, v), (wx, wy), wz, err in zip(recs, args.pixels, world_xy, z_vals, errs)
                ],
                "head_joints": recs[0].get("head_joints"),
                "created_at": datetime.now(timezone.utc).isoformat(),
            }
            saved = skills.save_and_load_scene(args.name, payload)
            res = {
                "ok": saved["ok"],
                "scene": args.name,
                "z_table_cm": round(z_mean * 100.0, 2),
                "reproj_err_mm": [round(e * 1000.0, 2) for e in errs],
                "max_err_mm": round(max(errs) * 1000.0, 2),
                "saved": saved,
            }
        else:
            res = {"ok": False, "message": f"unknown scene cmd: {args.scene_cmd}"}
    elif args.cmd == "pixel-to-table":
        res = skills.pixel_to_table(args.scene, args.u, args.v)
    elif args.cmd == "hover-pixel":
        res = skills.hover_pixel(
            args.scene, args.u, args.v,
            height_cm=args.height_cm, pitch_deg=args.pitch,
            side=args.side, speed_frac=args.speed, dry_run=args.dry_run,
        )
    elif args.cmd == "pick-pixel":
        res = skills.pick_at_pixel(
            args.scene, args.u, args.v,
            side=args.side, grip_mm=args.grip_mm, open_mm=args.open_mm,
            hover_cm=args.hover_cm, grasp_cm=args.grasp_cm, pitch_deg=args.pitch,
            transit_speed=args.transit_speed, approach_speed=args.approach_speed,
            verify_grasp=not args.no_verify, max_retries=args.max_retries, dry_run=args.dry_run,
        )
    elif args.cmd == "place-basket":
        res = skills.place_in_basket(
            side=args.side, slot=args.slot, open_mm=args.open_mm,
            transit_speed=args.transit_speed, return_home=not args.no_home,
            dry_run=args.dry_run,
        )
    elif args.cmd == "pick-to-basket":
        res = skills.pick_to_basket(
            args.scene, args.u, args.v,
            side=args.side, slot=args.slot, grip_mm=args.grip_mm, open_mm=args.open_mm,
            hover_cm=args.hover_cm, grasp_cm=args.grasp_cm, pitch_deg=args.pitch,
            transit_speed=args.transit_speed, approach_speed=args.approach_speed,
            verify_grasp=not args.no_verify, max_retries=args.max_retries,
            return_home=not args.no_home, dry_run=args.dry_run,
        )
    elif args.cmd == "push-pixels":
        res = skills.push_pixels(
            args.scene,
            args.u1,
            args.v1,
            args.u2,
            args.v2,
            push_height_cm=args.push_height_cm,
            hover_height_cm=args.hover_height_cm,
            side=args.side,
            dry_run=args.dry_run,
        )
    else:
        res = {"ok": False, "message": f"unknown cmd: {args.cmd}"}

    print(json.dumps(res, ensure_ascii=False, indent=2))
    return 0 if res.get("ok", True) else 1


if __name__ == "__main__":
    sys.exit(main())
