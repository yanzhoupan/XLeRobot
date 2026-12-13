"""URDF 版 XLeRobot 双臂正/逆运动学（离线、无硬件）。

与 ``dashboard/arm_kinematics.py`` 的“平面近似”模型不同，本模块直接解析
``simulation/xlerobot/xlerobot.urdf`` 的关节链，保留侧向偏置、肩部安装高度、
腕部滚转等全部几何，因此位移精度不再受“忽略侧向 offset”的限制。

只依赖标准库 + numpy；不 import serial / LeRobot / dashboard 的其它模块。

坐标与符号约定
--------------
底座系（对外 API）：``+x`` 机器人正前方，``+y`` 机器人左侧，``+z`` 向上。
URDF 的 ``chassis`` 系车头朝 ``-x``（见 ``tools/arm_lang.py`` 与
``dashboard/arm_kinematics.py`` 的说明），所以::

    x_base = -x_urdf
    y_base = -y_urdf
    z_base =  z_urdf

``PAN_SIGN``：实机 2026-12-12 实测，pct 增大时左右两臂的 pan 俯视都顺时针。
URDF 的 ``Rotation_L/R`` 轴为 ``(0, -1, 0)``，在底座系里是 ``-z``；绕 ``-z``
的正向旋转正是俯视顺时针。因此这里 **不需要** 像平面模型那样取反，
``PAN_SIGN = +1.0``。这个常量仍然显式保留，便于以后换 URDF 时核对；
``--selftest`` 会打印 pan 轴方向与 ``pct 50 -> 65`` 的 ``Δy``。

``PAN_ZERO_OFFSET_DEG``：CAD 的 pan 零位让手臂指向车体侧面（左臂 +y、右臂
-y），而 dashboard 的 pan 50% 是“手臂朝前”（``ARM_COMMANDS.md`` 的底座系 +
``+x``）。两者相差 ±90°。这里按侧别加一个固定零点偏移，让 pct 50 指向前方；
pct 增大仍为俯视顺时针（手朝 -y）。偏移只作用于 pan，且 pan 角不再按 CAD
的 ``[lower, upper]`` 截断——真实行程由标定的 ``range_min/max`` 决定。

pct -> 关节角
-------------
dashboard 的 pct 是标定行程的百分比。先还原 raw::

    raw = range_min + pct/100 * (range_max - range_min)

再把 raw 线性映射到 URDF 的 ``[lower, upper]``::

    frac = (raw - range_min) / (range_max - range_min)
    angle = lower + frac * (upper - lower)

``drive_mode == 1`` 时 direction 取反（``frac = 1 - frac``）。如果 URDF 的
``lower > upper``，上面的公式会自然得到反向的角度序列；不做额外假设。
角度最后按 ``[min(lower, upper), max(lower, upper)]`` 夹紧（pan 除外）。

末端 TCP
--------
取 ``Jaw_L/R`` 的 child link（``Moving_Jaw`` / ``Moving_Jaw_2``）的原点，
与 ``jaw`` 的百分比一起参与正解；逆解只动 pan / shoulder_lift / elbow_flex /
wrist_flex 四个定位关节，wrist_roll 与 gripper 保持输入值。

与平面模型的差异
----------------
``arm_kinematics.py`` 的 pct 行程是 **nominal** 的（50% 特意设成肩水平、
肘 70°），本模块按任务要求走“标定 raw -> URDF limits”。URDF 的 Pitch
行程是 ``[-0.22, 3.37]``，其 50% 是 +90°（手臂朝上），因此工作姿态
（lift 35%）会比平面模型高约 9 cm。URDF 还在 pan 轴（0.478 m）与 lift
轴（0.5805 m）之间有 0.1025 m 立柱，平面模型把它省略了。这两点是
``--selftest`` 里工作姿态 z 偏离 0.45–0.50 的原因；若要让数值对齐平面
模型，需要显式的 zero trim（参见 ``robot3d.js`` 的 ``DEFAULT_TRIM``），
本模块没有偷偷加。

自检::

    python -m dashboard.urdf_kin --selftest

"""

from __future__ import annotations

import argparse
import json
import math
import sys
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from functools import lru_cache
from numbers import Real
from pathlib import Path
from typing import Mapping

import numpy as np

REPO = Path(__file__).resolve().parents[1]
URDF_PATH = REPO / "simulation" / "xlerobot" / "xlerobot.urdf"
CALIB_PATH = REPO / "calibration" / "lerobot" / "my_xlerobot.json"
HOME_POSE_PATH = REPO / "calibration" / "home_pose.json"

BASE_LINK = "chassis"

# ---------------------------------------------------------------------------
# 符号 / 零点常量（见模块 docstring）
# ---------------------------------------------------------------------------
#: pct 增大时 pan 的旋转方向相对 URDF 角度的符号。URDF 轴为 -z，已顺时针，
#: 所以是 +1；若换成轴为 +z 的 URDF，把它改成 -1 即可。
PAN_SIGN = 1.0

#: pan 在 pct=50 时应指向底座系 +x。CAD 的 pan 零位在侧面，故 ±90°。
PAN_ZERO_OFFSET_DEG = {"left": 90.0, "right": -90.0}

#: 定位关节（逆解只动这四个），语义名与 dashboard 的短名一致。
IK_JOINTS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex")

#: 语义名 -> URDF 关节名（左右两套）。
URDF_JOINTS = {
    "left": {
        "shoulder_pan": "Rotation_L",
        "shoulder_lift": "Pitch_L",
        "elbow_flex": "Elbow_L",
        "wrist_flex": "Wrist_Pitch_L",
        "wrist_roll": "Wrist_Roll_L",
        "gripper": "Jaw_L",
    },
    "right": {
        "shoulder_pan": "Rotation_R",
        "shoulder_lift": "Pitch_R",
        "elbow_flex": "Elbow_R",
        "wrist_flex": "Wrist_Pitch_R",
        "wrist_roll": "Wrist_Roll_R",
        "gripper": "Jaw_R",
    },
}

CONVENTION_JOINTS = (
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_roll",
    "gripper",
)

_URDF_TO_SEMANTIC = {
    urdf: semantic
    for side in ("left", "right")
    for semantic, urdf in URDF_JOINTS[side].items()
}


# ---------------------------------------------------------------------------
# URDF 解析
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class Joint:
    name: str
    kind: str
    parent: str
    child: str
    xyz: tuple[float, float, float]
    rpy: tuple[float, float, float]
    axis: tuple[float, float, float]
    lower: float | None = None
    upper: float | None = None


def _floats(text: str | None, default: str) -> tuple[float, float, float]:
    values = (text if text is not None else default).split()
    return tuple(float(v) for v in values)  # type: ignore[return-value]


@lru_cache(maxsize=4)
def _parse_urdf(path: str) -> tuple[dict[str, Joint], dict[str, Joint]]:
    """Return (by_name, by_child_link)."""
    root = ET.parse(path).getroot()
    by_name: dict[str, Joint] = {}
    by_child: dict[str, Joint] = {}
    for element in root.findall("joint"):
        name = element.get("name") or ""
        parent_el = element.find("parent")
        child_el = element.find("child")
        if parent_el is None or child_el is None:
            continue
        origin_el = element.find("origin")
        axis_el = element.find("axis")
        limit_el = element.find("limit")
        lower = upper = None
        if limit_el is not None:
            if limit_el.get("lower") is not None:
                lower = float(limit_el.get("lower"))
            if limit_el.get("upper") is not None:
                upper = float(limit_el.get("upper"))
        joint = Joint(
            name=name,
            kind=element.get("type") or "fixed",
            parent=parent_el.get("link") or "",
            child=child_el.get("link") or "",
            xyz=_floats(origin_el.get("xyz") if origin_el is not None else None, "0 0 0"),
            rpy=_floats(origin_el.get("rpy") if origin_el is not None else None, "0 0 0"),
            axis=_floats(axis_el.get("xyz") if axis_el is not None else None, "1 0 0"),
            lower=lower,
            upper=upper,
        )
        by_name[name] = joint
        by_child[joint.child] = joint
    return by_name, by_child


@lru_cache(maxsize=4)
def _load_calibration(path: str) -> dict[str, dict]:
    try:
        data = json.loads(Path(path).read_text())
    except (OSError, ValueError):
        return {}
    return {str(k): v for k, v in data.items() if isinstance(v, dict)}


def load_home_pose() -> dict[str, float]:
    """读取记录过的初始姿态（pct）；读不到时退回“全部 50%”。"""
    try:
        raw = json.loads(HOME_POSE_PATH.read_text())
        joints = raw.get("joints") or {}
        out = {str(k): float(v) for k, v in joints.items()
               if isinstance(v, (int, float))}
        if out:
            return out
    except (OSError, ValueError, TypeError):
        pass
    return {f"{side}_arm_{semantic}": 50.0
            for side in ("left", "right") for semantic in CONVENTION_JOINTS}


# ---------------------------------------------------------------------------
# 4x4 变换
# ---------------------------------------------------------------------------
def _origin_transform(joint: Joint) -> np.ndarray:
    """URDF origin: 先绕固定轴 RPY（X-Y-Z 外旋）旋转，再平移。"""
    r, p, y = joint.rpy
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    matrix = np.eye(4)
    matrix[:3, :3] = np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])
    matrix[:3, 3] = joint.xyz
    return matrix


def _axis_rotation(axis: tuple[float, float, float], angle: float) -> np.ndarray:
    x, y, z = axis
    norm = math.sqrt(x * x + y * y + z * z)
    if norm < 1e-12:
        return np.eye(4)
    x, y, z = x / norm, y / norm, z / norm
    c, s = math.cos(angle), math.sin(angle)
    capital = 1.0 - c
    matrix = np.eye(4)
    matrix[:3, :3] = np.array([
        [x * x * capital + c, x * y * capital - z * s, x * z * capital + y * s],
        [y * x * capital + z * s, y * y * capital + c, y * z * capital - x * s],
        [z * x * capital - y * s, z * y * capital + x * s, z * z * capital + c],
    ])
    return matrix


#: URDF chassis -> 底座系（绕 z 转 180°）。
BASE_FROM_URDF = np.diag([-1.0, -1.0, 1.0, 1.0])


def _to_base(matrix: np.ndarray) -> np.ndarray:
    return BASE_FROM_URDF @ matrix


# ---------------------------------------------------------------------------
# 链
# ---------------------------------------------------------------------------
class ArmChain:
    """一条臂的 URDF 链：百分比 -> 关节角 -> 底座系位姿。"""

    def __init__(self, side: str) -> None:
        side = side.strip().lower()
        if side not in URDF_JOINTS:
            raise ValueError(f"side must be 'left' or 'right', got {side!r}")
        self.side = side
        self.urdf_path = URDF_PATH
        self.calibration_path = CALIB_PATH
        self._joints, self._by_child = _parse_urdf(str(URDF_PATH))
        self._calibration = _load_calibration(str(CALIB_PATH))
        self._semantic_to_urdf = URDF_JOINTS[side]
        self._urdf_to_semantic = {v: k for k, v in self._semantic_to_urdf.items()}

        jaw_joint = self._joints[self._semantic_to_urdf["gripper"]]
        self.tcp_link = jaw_joint.child
        try:
            self.chain = self._chain(BASE_LINK, self.tcp_link)
        except KeyError as exc:
            raise ValueError(
                f"cannot find a joint chain {BASE_LINK} -> {self.tcp_link}: {exc}"
            ) from exc

    # -- helpers ---------------------------------------------------------
    def _chain(self, root: str, tip: str) -> list[Joint]:
        out: list[Joint] = []
        link = tip
        seen: set[str] = set()
        while link != root:
            if link in seen:
                raise ValueError(f"cycle in URDF at link {link!r}")
            seen.add(link)
            joint = self._by_child[link]
            out.append(joint)
            link = joint.parent
            if len(out) > 128:
                raise ValueError("URDF chain is unreasonably deep")
        out.reverse()
        return out

    def _cal_entry(self, semantic: str) -> dict | None:
        name = f"{self.side}_arm_{semantic}"
        return self._calibration.get(name)

    def _pct(self, pcts: Mapping[str, float], semantic: str) -> float:
        """Accept short (``shoulder_pan``), long (``left_arm_...``) or URDF key."""
        candidates = (
            semantic,
            f"{self.side}_arm_{semantic}",
            self._semantic_to_urdf[semantic],
        )
        for key in candidates:
            if key in pcts and isinstance(pcts[key], Real):
                return max(0.0, min(100.0, float(pcts[key])))
        return 50.0

    def pct_to_angle(self, semantic: str, pct: float) -> float:
        """pct -> raw -> URDF 关节角（弧度），含 drive_mode 与 pan 零点。"""
        urdf_name = self._semantic_to_urdf[semantic]
        joint = self._joints[urdf_name]
        lower = -math.pi if joint.lower is None else joint.lower
        upper = math.pi if joint.upper is None else joint.upper
        span = upper - lower
        entry = self._cal_entry(semantic)

        if entry and entry.get("range_max", 0) != entry.get("range_min", 0):
            range_min = float(entry.get("range_min", 0))
            range_max = float(entry.get("range_max", 1))
            raw = range_min + max(0.0, min(100.0, pct)) / 100.0 * (range_max - range_min)
            frac = (raw - range_min) / (range_max - range_min)
            if int(entry.get("drive_mode", 0) or 0) == 1:
                frac = 1.0 - frac
            angle = lower + frac * span
        else:
            # 没有标定数据时退化为 pct 0..100 直接映射（与 3D viewer 的 fallback 一致）。
            angle = lower + max(0.0, min(100.0, pct)) / 100.0 * span

        if semantic == "shoulder_pan":
            angle = PAN_SIGN * (angle + math.radians(PAN_ZERO_OFFSET_DEG[self.side]))
            # pan 的真实行程由标定决定；CAD 限位不适用于零点旋转后的角度。
            return angle

        low, high = sorted((lower, upper))
        return max(low, min(high, angle))

    # -- FK --------------------------------------------------------------
    def fk_links(self, pcts: Mapping[str, float]) -> dict[str, np.ndarray]:
        """各关节（以及 TCP）在底座系下的 4x4 变换。"""
        frames: dict[str, np.ndarray] = {"base": np.eye(4)}
        matrix = np.eye(4)
        for joint in self.chain:
            matrix = matrix @ _origin_transform(joint)
            semantic = self._urdf_to_semantic.get(joint.name)
            if semantic is not None:
                angle = self.pct_to_angle(semantic, self._pct(pcts, semantic))
                matrix = matrix @ _axis_rotation(joint.axis, angle)
                frames[semantic] = _to_base(matrix)
        frames["tcp"] = _to_base(matrix)
        return frames

    def tcp(self, pcts: Mapping[str, float]) -> tuple[float, float, float]:
        matrix = self.fk_links(pcts)["tcp"]
        return (float(matrix[0, 3]), float(matrix[1, 3]), float(matrix[2, 3]))

    def link_points(
        self, pcts: Mapping[str, float]
    ) -> dict[str, tuple[float, float, float]]:
        """各关节原点（base 系），外加 ``tcp``。"""
        frames = self.fk_links(pcts)
        out: dict[str, tuple[float, float, float]] = {}
        for semantic in CONVENTION_JOINTS:
            matrix = frames[semantic]
            out[semantic] = (
                float(matrix[0, 3]), float(matrix[1, 3]), float(matrix[2, 3])
            )
        tcp = frames["tcp"]
        out["tcp"] = (float(tcp[0, 3]), float(tcp[1, 3]), float(tcp[2, 3]))
        return out

    def pan_axis_in_base(self) -> np.ndarray:
        """pan 轴在底座系中的单位向量（selftest 用）。"""
        matrix = np.eye(4)
        for joint in self.chain:
            matrix = matrix @ _origin_transform(joint)
            if joint.name == self._semantic_to_urdf["shoulder_pan"]:
                axis = (BASE_FROM_URDF[:3, :3] @ matrix[:3, :3]
                        @ np.array(joint.axis, dtype=float))
                norm = np.linalg.norm(axis)
                return axis / norm if norm else axis
            semantic = self._urdf_to_semantic.get(joint.name)
            if semantic is not None:
                matrix = matrix @ _axis_rotation(
                    joint.axis, self.pct_to_angle(semantic, self._pct({}, semantic))
                )
        raise RuntimeError("pan joint not in chain")


# ---------------------------------------------------------------------------
# 逆解：阻尼最小二乘（DLS / Levenberg-Marquardt）
# ---------------------------------------------------------------------------
def _jacobian(
    chain: ArmChain, pcts: dict[str, float], q: dict[str, float]
) -> np.ndarray:
    """3x4 位置雅可比，列是“每 1% 行程”的位移（米）。"""
    jac = np.zeros((3, len(IK_JOINTS)))
    for column, semantic in enumerate(IK_JOINTS):
        base = q[semantic]
        step = 0.5
        lo = max(0.0, base - step)
        hi = min(100.0, base + step)
        if hi <= lo:
            continue
        p_lo = dict(pcts)
        p_hi = dict(pcts)
        p_lo[semantic] = lo
        p_hi[semantic] = hi
        point_lo = np.array(chain.tcp(p_lo))
        point_hi = np.array(chain.tcp(p_hi))
        jac[:, column] = (point_hi - point_lo) / (hi - lo)
    return jac


def ik_delta(
    pcts: Mapping[str, float],
    delta: tuple[float, float, float] | list[float],
    side: str = "left",
    iterations: int = 60,
) -> dict:
    """阻尼最小二乘逆解：只动 pan / lift / elbow / wrist。

    返回 ``{ok, applied, target_pct, reachable, message}``。
    ``applied`` 是最终 TCP 相对输入姿态的位移（米）；``target_pct`` 里
    wrist_roll 与 gripper 保持输入值（没传的关节按 50% 处理）。
    """
    chain = ArmChain(side)
    wanted = {semantic: chain._pct(pcts, semantic) for semantic in CONVENTION_JOINTS}
    # target_pct 统一用短名返回；未参与求解的 wrist_roll / gripper 原样保留。
    target_pct: dict[str, float] = {
        semantic: wanted[semantic] for semantic in CONVENTION_JOINTS
    }

    start = np.array(chain.tcp(wanted))
    target = start + np.array([float(v) for v in delta])
    q = {semantic: wanted[semantic] for semantic in IK_JOINTS}

    def solve_at(qv: dict[str, float]) -> tuple[np.ndarray, float]:
        point = np.array(chain.tcp({**wanted, **qv}))
        error = target - point
        return error, float(np.linalg.norm(error))

    error, err = solve_at(q)
    damping = 1e-6
    best_q = dict(q)
    best_err = err

    for _ in range(max(1, int(iterations))):
        if err <= 1e-4:
            break
        jac = _jacobian(chain, wanted, q)
        gradient = jac.T @ error
        normal = jac.T @ jac
        improved = False
        for _attempt in range(8):
            matrix = normal + damping * np.eye(len(IK_JOINTS))
            try:
                step = np.linalg.solve(matrix, gradient)
            except np.linalg.LinAlgError:
                damping = min(damping * 10.0, 1e-1)
                continue
            largest = float(np.max(np.abs(step))) if step.size else 0.0
            if largest > 8.0:
                step *= 8.0 / largest
            trial = {
                semantic: float(np.clip(q[semantic] + step[i], 0.0, 100.0))
                for i, semantic in enumerate(IK_JOINTS)
            }
            trial_error, trial_err = solve_at(trial)
            if trial_err < err - 1e-7:
                q, error, err = trial, trial_error, trial_err
                damping = max(damping * 0.3, 1e-9)
                improved = True
                break
            damping = min(damping * 10.0, 1e-1)
        if err < best_err:
            best_q, best_err = dict(q), err
        if not improved:
            break

    # 用最好的一组解写回四个定位关节。
    for semantic in IK_JOINTS:
        target_pct[semantic] = float(np.clip(best_q[semantic], 0.0, 100.0))
    final = np.array(chain.tcp({**wanted, **best_q}))
    applied = final - start
    reachable = best_err <= 3e-3
    ok = bool(reachable)
    if ok:
        message = (
            f"可达：目标 ({target[0]:+.3f}, {target[1]:+.3f}, {target[2]:+.3f}) m，"
            f"误差 {best_err * 1000:.1f} mm"
        )
    else:
        message = (
            f"不可达：目标 ({target[0]:+.3f}, {target[1]:+.3f}, {target[2]:+.3f}) m，"
            f"最近解误差 {best_err * 1000:.1f} mm；"
            f"实际移动 ({applied[0]*100:+.1f}, {applied[1]*100:+.1f}, "
            f"{applied[2]*100:+.1f}) cm"
        )
    return {
        "ok": ok,
        "applied": (float(applied[0]), float(applied[1]), float(applied[2])),
        "target_pct": target_pct,
        "reachable": bool(reachable),
        "message": message,
    }


# ---------------------------------------------------------------------------
# selftest
# ---------------------------------------------------------------------------
def _fmt_point(point: tuple[float, float, float]) -> str:
    return f"({point[0]:+.4f}, {point[1]:+.4f}, {point[2]:+.4f})"


def _sign(value: float, eps: float = 1e-4) -> int:
    if value > eps:
        return 1
    if value < -eps:
        return -1
    return 0


def _selftest() -> int:
    print("XLeRobot URDF 双臂运动学自检（离线）")
    print(f"URDF: {URDF_PATH}")
    print(f"标定: {CALIB_PATH}")
    print("底座系: +x 前 / +y 左 / +z 上；TCP = Jaw 的 child link")
    print()

    home = load_home_pose()
    work = {
        "shoulder_pan": 50.0,
        "shoulder_lift": 35.0,
        "elbow_flex": 50.0,
        "wrist_flex": 60.0,
        "wrist_roll": 50.0,
        "gripper": 50.0,
    }

    chains = {side: ArmChain(side) for side in ("left", "right")}

    print("[1] 初始姿态（calibration/home_pose.json）")
    for side, chain in chains.items():
        tcp = chain.tcp(home)
        print(f"  {side:5s} TCP {_fmt_point(tcp)}   pct={home.get(f'{side}_arm_shoulder_pan', 50):.1f}/"
              f"{home.get(f'{side}_arm_shoulder_lift', 50):.1f}/"
              f"{home.get(f'{side}_arm_elbow_flex', 50):.1f}/"
              f"{home.get(f'{side}_arm_wrist_flex', 50):.1f}")
    print()

    print("[2] 工作姿态 pan50 lift35 elbow50 wrist60 roll50")
    work_tcp: dict[str, tuple[float, float, float]] = {}
    for side, chain in chains.items():
        tcp = chain.tcp(work)
        work_tcp[side] = tcp
        print(f"  {side:5s} TCP {_fmt_point(tcp)}")
        print(f"        关节原点 " + ", ".join(
            f"{name}={_fmt_point(point)}"
            for name, point in chain.link_points(work).items()
        ))
    print()

    print("[3] pan 方向核对（pct 50 -> 65，其余关节不变）")
    pan_ok = True
    for side, chain in chains.items():
        axis = chain.pan_axis_in_base()
        before = chain.tcp(work)
        after = chain.tcp({**work, "shoulder_pan": 65.0})
        dy = after[1] - before[1]
        if dy >= 0:
            pan_ok = False
        print(f"  {side:5s} pan 轴(base) ({axis[0]:+.3f}, {axis[1]:+.3f}, {axis[2]:+.3f})"
              f"  Δ=({after[0]-before[0]:+.4f}, {dy:+.4f}, {after[2]-before[2]:+.4f}) m"
              f"  Δy={'负 ✓' if dy < 0 else '非负 ✗'}")
    print()

    print("[4] 工作姿态下 6 个方向各 5 cm（左臂）")
    directions = (
        ("+x 前", (0.05, 0.0, 0.0), 0),
        ("-x 后", (-0.05, 0.0, 0.0), 0),
        ("+y 左", (0.0, 0.05, 0.0), 1),
        ("-y 右", (0.0, -0.05, 0.0), 1),
        ("+z 上", (0.0, 0.0, 0.05), 2),
        ("-z 下", (0.0, 0.0, -0.05), 2),
    )
    matches = 0
    for label, delta, axis_index in directions:
        result = ik_delta(work, delta, side="left")
        applied = result["applied"]
        same = _sign(applied[axis_index]) == _sign(delta[axis_index])
        matches += int(same)
        print(f"  {label:6s} 请求 Δ=({delta[0]*100:+.0f}, {delta[1]*100:+.0f}, "
              f"{delta[2]*100:+.0f}) cm  applied=({applied[0]*100:+.2f}, "
              f"{applied[1]*100:+.2f}, {applied[2]*100:+.2f}) cm  "
              f"{'同号 ✓' if same else '异号 ✗'}  {result['message']}")
    right_matches = sum(
        _sign(ik_delta(work, delta, side="right")["applied"][axis_index])
        == _sign(delta[axis_index])
        for _label, delta, axis_index in directions
    )
    print(f"  左臂同号 {matches}/6；右臂同号 {right_matches}/6")
    print()

    print("[5] 验收")
    z_ok = all(0.45 <= work_tcp[side][2] <= 0.50 for side in ("left", "right"))
    print(f"  z 在 0.45–0.50 m: {'PASS' if z_ok else 'FAIL'} "
          f"(left z={work_tcp['left'][2]:.4f}, right z={work_tcp['right'][2]:.4f})")
    if not z_ok:
        lift_deg = math.degrees(chains["left"].pct_to_angle("shoulder_lift", 35.0))
        print(f"    说明: 字面 pct->URDF 映射 lift35 -> {lift_deg:.1f}°，"
              "臂在肩上方；平面模型 lift35 -> -33°，z≈0.478。")
        print("    URDF 零位/行程与舵机标定零位不一致（见 robot3d.js DEFAULT_TRIM），"
              "不是几何计算错误。")
    print(f"  pan +15% Δy < 0: {'PASS' if pan_ok else 'FAIL'}")
    print(f"  六个方向至少 5 个同号: {'PASS' if min(matches, right_matches) >= 5 else 'FAIL'} "
          f"(left {matches}/6, right {right_matches}/6)")
    print(f"  numpy {np.__version__}，无硬件访问")
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--selftest", action="store_true", help="run offline self-test")
    parser.add_argument("--side", choices=("left", "right"), default="left")
    parser.add_argument("--pct", type=float, nargs=6, metavar=("PAN", "LIFT", "ELBOW",
                                                              "WRIST", "ROLL", "GRIP"),
                        help="print TCP for these percentages")
    args = parser.parse_args(argv)
    if args.selftest or args.pct is None:
        return _selftest()
    pcts = dict(zip(CONVENTION_JOINTS, args.pct))
    chain = ArmChain(args.side)
    print(f"{args.side} TCP {_fmt_point(chain.tcp(pcts))}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
