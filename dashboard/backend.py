"""Robot and camera backends for the XLeRobot bring-up dashboard.

Design goals
------------
* **Transparent numbers**: joints are shown as a percentage of their calibrated
  raw range, and the raw register value is shown too.  That matches what
  ``calibration/arm1.json`` / ``arm2.json`` describe and avoids unit confusion.
* **No hidden motion**: the dashboard owns a 30 Hz loop, applies a slew limit to
  every goal (`MAX_SLEW_FRAC` of a joint's range per tick), stops the base when
  commands stop arriving (watchdog) and holds the current pose on E-stop.
* **Demo mode** talks to exactly the same interface without hardware, so the UI
  and the control loop can be developed and tested before the robot is wired.

The real backend deliberately talks to the LeRobot xlerobot plugin's motor buses
with ``normalize=False``.  That keeps this tool independent of LeRobot's
normalisation conventions while still reusing the plugin for connecting,
calibration restore and operating-mode setup.
"""

from __future__ import annotations

import glob
import json
import math
import os
import sys
import threading
import time
import avf_capture

from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np

import collision
import scene as scene_mod
from arm_kinematics import (
    ARM_JOINTS,
    IK_JOINTS,
    ROLL_SIGN,
    forward_kinematics,
    gripper_pct_to_width,
    gripper_width_to_pct,
    inverse_kinematics,
    joint_pct,
    link_points,
    roll_deg_from_pct,
    roll_delta_to_pct,
)

REPO = Path(__file__).resolve().parents[1]
LEROBOT_CALIB_DIR = REPO / "calibration" / "lerobot"            # source of truth (git)
HOME_POSE_FILE = REPO / "calibration" / "home_pose.json"       # 由页面"记录为初始姿态"写入
LEROBOT_CACHE_DIR = (Path.home() / ".cache" / "huggingface" / "lerobot"
                     / "calibration" / "robots" / "xlerobot")    # LeRobot CLI default

MAX_SLEW_FRAC = 0.005     # of a joint's calibrated range, per control tick
                          # 0.005 @ CONTROL_HZ(30) = 15 %/s. 调试阶段用慢速：
                          # 全行程约 6.7 s 走完，撞到东西也有时间反应。
                          # 想要更慢就调小（0.0025 = 7.5 %/s）。
CONTROL_HZ = 30.0
BASE_WATCHDOG_S = 0.45
BASE_SPEED = 0.10         # m/s，调试默认值。0.15 在 WiFi 延迟下反应窗口太短，
                          # 新手操作容易来不及停；撞到东西的代价远高于走得慢。
ROT_SPEED = 20.0          # deg/s，比平移更容易让人失去方向感，一并降速

# -- arm command safety (ARM_COMMANDS.md section 5) -------------------------
ARM_PREFIX = "left_arm_"          # the v1 arm command surface targets the left arm

# 初始姿态：每个关节占其标定行程的百分比，由 calibration/initial_pose.json
# 的原始计数换算而来（夹爪闭合、双臂前伸、头部略偏）。
# 和"全部中位"的区别：中位是机械参考点（每个关节都 50% 行程），
# 初始姿态是功能位——做坏了回到这里重新开始，比中位更有意义。
HOME_POSE_PCT: dict[str, float] = {   # 出厂默认；calibration/home_pose.json 优先
    "left_arm_shoulder_pan": 50.0,
    "left_arm_shoulder_lift": 1.0,
    "left_arm_elbow_flex": 99.9,
    "left_arm_wrist_flex": 2.1,
    "left_arm_wrist_roll": 51.5,
    "left_arm_gripper": 0.6,
    "right_arm_shoulder_pan": 50.2,
    "right_arm_shoulder_lift": 0.3,
    "right_arm_elbow_flex": 99.9,
    "right_arm_wrist_flex": 0.0,
    "right_arm_wrist_roll": 48.4,
    "right_arm_gripper": 0.7,
    "head_motor_1": 48.2,
    "head_motor_2": 73.2,
}


def load_home_pose() -> dict[str, float]:
    """读取记录过的初始姿态；没有文件则退回 HOME_POSE_PCT 默认值。"""
    try:
        raw = json.loads(HOME_POSE_FILE.read_text())
        joints = raw.get("joints") or {}
        out = {str(k): float(v) for k, v in joints.items() if isinstance(v, (int, float))}
        if out:
            return out
    except (OSError, ValueError, TypeError):
        pass
    return dict(HOME_POSE_PCT)


def save_home_pose(joints: dict[str, float]) -> None:
    """把当前姿态写成 calibration/home_pose.json（跟着 git 走，不会丢）。"""
    payload = {
        "note": "由页面“记录为初始姿态”写入；回到初始姿态用的就是这里",
        "saved": time.strftime("%Y-%m-%d %H:%M:%S"),
        "joints": {k: round(float(v), 1) for k, v in joints.items()},
    }
    HOME_POSE_FILE.parent.mkdir(parents=True, exist_ok=True)
    HOME_POSE_FILE.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n")

ARM_MAX_DELTA_M = 0.10            # one command may move at most 10 cm
ARM_MAX_GOTO_DIST_M = 0.35        # single arm.goto absolute move (slew + swept collision guarded)
ARM_MAX_SPEED_MPS = 0.03          # end-effector speed cap, 3 cm/s
# 关节空间的硬上限（占行程比例/秒）。与 MAX_SLEW_FRAC*CONTROL_HZ 同口径，
# 保证不管是 trajectory 还是 slew 路径，关节都不会超过这个速度。
# 调试阶段默认 4%/s（约 8–10°/s），所有动作缓慢平稳。
ARM_MAX_JOINT_FRAC_PER_S = 0.04
# 夹爪的 pct→行程比和臂关节不同。力矩上限（30%）已提供硬件级防夹保护，
# 45%/s 可让 0–68mm 完整开合在 ~2.5–3s 内平滑完成（全局默认仍受 max_joint_frac_per_s 约束）。
JOINT_RATE_CAPS = {"gripper": 0.45}
ARM_MIN_COMMAND_SPEED_FRAC = 0.01
ARM_MAX_COMMAND_SPEED_FRAC = 0.18       # 单条轨迹指令的硬速度上限（18%/s，最小加加速度曲线）
GRIPPER_MAX_COMMAND_SPEED_FRAC = 0.45   # 夹爪单条指令的硬速度上限（45%/s，已由 30% 硬件力矩保护）
# 力矩上限（0–1000 = 0–100%）。这是**硬件级**保护：
# 舵机自己限制出力，主机采样多慢都不会漏，也不会因为软件 bug 失效。
# 实测 STS3215 的 Torque_Limit(48) 可直接读写、无需解锁 EEPROM，
# 但它是 SRAM，掉电恢复默认，所以每次上力矩都要重写。
#   夹爪 30%：夹得住，但夹不坏东西/不伤人
#   手臂 60%：托得住自重，撞到东西顶不进去
TORQUE_LIMITS = {"gripper": 300, "arm": 600}
LIMITS_FILE = REPO / "calibration" / "limits.json"
ARM_WATCHDOG_S = 20.0             # one command may not stay busy longer than this
ARM_ROLL_MAX_DEG = 90.0           # one roll command
ARM_LOAD_STOP = 400               # same raw threshold as calibration.py
# 运动中判"撞上了"的阈值。比 ARM_LOAD_STOP 低：正常加速的瞬态负载通常 <200，
# 400 已经顶了一会儿才会到，碰撞要更早停。
# 相邻两次采样（0.1s）之间负载的**跳变量**超过它，判为碰撞。
# 正常加减速的负载变化是几十量级，撞上是一次几百。
ARM_COLLISION_JUMP = 150
# 贴着机械限位持续受力（平稳，不是碰撞）的提醒阈值
ARM_LIMIT_LOAD = 150
ARM_TEMP_STOP_C = 50.0            # same threshold as calibration.py
ARM_TEMP_CONSECUTIVE = 2          # consecutive over-temp polls before latching stop (filters 1-frame bus glitches)
ARM_SETTLE_RAW = 1                # one raw tick counts as "at target"
ARM_SETTLE_GRACE_S = 0.8          # after the profile ends, tolerate tiny gravity droop for this long
GRIPPER_STALL_GRACE_S = 0.5       # pinched gripper stalled by 30% torque limit settles even faster
ARM_SETTLE_FRAC = 0.005           # ... and tolerate 0.5 % of travel as following error
ARM_HOME_EE = (0.29, 0.1952, 0.55)  # base frame; ~70 % reach, +-5 cm reachable
GRIPPER_MAX_MM = float(os.environ.get("XLEROBOT_GRIPPER_MAX_MM", "70"))


def _rate_for(global_frac: float, name: str) -> float:
    """该关节实际生效的速度上限（占行程比例/秒）。"""
    for key, cap in JOINT_RATE_CAPS.items():
        if key in name:
            return min(global_frac, cap)
    return global_frac


def _load_rate_limit() -> float:
    """从 limits.json 读回上次设定的限速；缺失或损坏则用默认值。"""
    try:
        data = json.loads(LIMITS_FILE.read_text(encoding="utf-8"))
        v = float(data["max_joint_frac_per_s"])
        if 0.005 <= v <= 0.30:
            return v
    except Exception:  # noqa: BLE001 - 读不到就用默认
        pass
    return ARM_MAX_JOINT_FRAC_PER_S


def _save_rate_limit(frac: float) -> None:
    try:
        LIMITS_FILE.parent.mkdir(parents=True, exist_ok=True)
        LIMITS_FILE.write_text(
            json.dumps({"max_joint_frac_per_s": frac}, ensure_ascii=False, indent=2),
            encoding="utf-8")
    except Exception:  # noqa: BLE001 - 存不下来不该影响运行
        pass


def pretty(name: str) -> str:
    if name == "head_motor_1":
        return "pan"
    if name == "head_motor_2":
        return "tilt"
    for prefix in ("left_arm_", "right_arm_", "base_"):
        if name.startswith(prefix):
            name = name[len(prefix):]
            break
    return name.replace("_", " ")


def clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


def calibration_candidates(robot_id: str) -> dict[str, Path]:
    """Where a LeRobot calibration file can live, most durable first."""
    name = f"{robot_id}.json"
    return {
        "repo": LEROBOT_CALIB_DIR / name,
        "cache": LEROBOT_CACHE_DIR / name,
    }


def resolve_calibration(robot_id: str, override: Path | None = None) -> tuple[Path, str]:
    """Return (file, source) for a robot id; repo wins over the disposable cache."""
    if override is not None:
        return Path(override).expanduser() / f"{robot_id}.json", "override"
    candidates = calibration_candidates(robot_id)
    for source in ("repo", "cache"):
        path = candidates[source]
        if path.is_file():
            return path, source
    return candidates["repo"], "missing"


@dataclass
class Joint:
    name: str
    group: str
    lo: int
    hi: int
    raw: int = 0
    target: int = 0
    goal: int = 0
    sent: int = -1     # 最后一次真正写进总线的 goal（-1 = 从未写过）
    goal_f: float = 0.0  # goal 的浮点累加值；只在写入时取整
    load: int = 0      # Present_Load 原始值（幅值在低 10 位，bit10 是方向）
    temp: int = 0      # Present_Temperature，摄氏度

    @property
    def pct(self) -> float:
        span = max(1, self.hi - self.lo)
        return 100.0 * clamp(self.raw - self.lo, 0, span) / span

    @property
    def target_pct(self) -> float:
        span = max(1, self.hi - self.lo)
        return 100.0 * clamp(self.target - self.lo, 0, span) / span

    def pct_to_raw(self, pct: float) -> int:
        return int(round(self.lo + clamp(pct, 0.0, 100.0) / 100.0 * (self.hi - self.lo)))

    def as_dict(self) -> dict[str, Any]:
        return {
            "name": self.name,
            "pretty": pretty(self.name),
            "group": self.group,
            "raw": int(self.raw),
            "pct": round(self.pct, 1),
            "target_pct": round(self.target_pct, 1),
            "lo": int(self.lo),
            "hi": int(self.hi),
            "load": int(self.load),
            "temp": int(self.temp),
        }


class BaseBackend:
    """Common state, command handling and slew-limited goal tracking."""

    mode = "base"

    def __init__(self) -> None:
        self.lock = threading.RLock()
        self.joints: dict[str, Joint] = {}
        self.groups: list[tuple[str, list[str]]] = []
        self.connected = False
        self.home_pose_pct: dict[str, float] = load_home_pose()
        self._tick_prev = 0.0
        self._tick_dt = 1.0 / CONTROL_HZ
        self._step_log: list[float] = []
        # 桌面高度（base 系 z）。None = 未标定，约束关闭。
        # 有了它，"末端不低于桌面"就是一条零成本的碰撞约束，不需要深度相机。
        # 关节速度上限（占行程比例/秒），运行时可调。
        # 0.15 = 15%/s（常规），调试/演示可以调到 0.03（3%/s，40% 的行程要 13 秒）。
        self.max_joint_frac_per_s = _load_rate_limit()
        self.table_height_m: float | None = None
        self.scene_name: str | None = None
        self.table_clearance_m = 0.02     # 末端与桌面至少留 2cm
        self.torque_warn: list[str] = []
        self.estop = False
        self.torque = False
        self.error: str | None = None
        self.base_cmd = (0.0, 0.0, 0.0)
        self.last_base_cmd = 0.0
        self.messages: list[tuple[str, str, float]] = []
        # Arm command state.  A motion is an interpolated joint trajectory fed
        # to the existing slew-limited control loop, so the end effector stays
        # below ARM_MAX_SPEED_MPS while the loop still does the final ramp.
        self.arm_side = "left"          # 指令台当前驱动哪条臂
        self.arm_busy = False
        self.arm_motion: dict[str, Any] | None = None
        self.arm_action: str | None = None
        self.arm_t0 = 0.0
        self.arm_last_error: str | None = None
        self.arm_safety_stop: str | None = None
        self.gripper_max_mm = GRIPPER_MAX_MM

    # -- logging ---------------------------------------------------------
    def log(self, msg: str, level: str = "info") -> None:
        self.messages.append((level, msg, time.time()))
        del self.messages[:-200]

    def drain_messages(self) -> list[dict[str, Any]]:
        with self.lock:
            out = [{"level": l, "msg": m, "ts": t} for l, m, t in self.messages]
            self.messages.clear()
            return out

    # -- connection ------------------------------------------------------
    def connect(self, **kwargs) -> None:  # pragma: no cover - overridden
        raise NotImplementedError

    def disconnect(self) -> None:  # pragma: no cover - overridden
        raise NotImplementedError

    # -- commands --------------------------------------------------------
    def _goal_pcts_for(self, side: str) -> dict[str, float]:
        """该侧所有关节的**目标**位置（不是当前位置）。"""
        out = {}
        for short in ARM_JOINTS:
            joint = self.joints.get(f"{side}_arm_{short}")
            out[short] = joint.target_pct if joint is not None else 50.0
        return out

    def _path_check_locked(self, changes: dict[str, float], steps: int = 12) -> str | None:
        """沿"当前位置 → 所有关节的目标位置"逐点判定。

        终点用的是**目标**而不是当前位置：两条臂常常同时被下达指令，
        只按当前位置检查会漏掉"另一条臂马上也要走到某处"的情况 ——
        实测就是这样放过了会撞的一摆（检查时左臂还在 52，实际终点 62）。

        必须调用 collision.check() 而不是自己比 clearance：后者只应用
        "整体最小间隙"，会漏掉只作用于双臂的实测间距规则。
        """
        left0, right0 = self._pcts_for("left"), self._pcts_for("right")
        left1, right1 = self._goal_pcts_for("left"), self._goal_pcts_for("right")
        for name, pct in changes.items():
            if name.startswith("left_arm_"):
                left1[name[len("left_arm_"):]] = pct
            elif name.startswith("right_arm_"):
                right1[name[len("right_arm_"):]] = pct

        cur = collision.check(link_points(left0, "left"), link_points(right0, "right"))
        for i in range(1, steps + 1):
            t = i / steps
            left = {k: left0[k] + (left1[k] - left0[k]) * t for k in left0}
            right = {k: right0[k] + (right1[k] - right0[k]) * t for k in right0}
            res = collision.check(link_points(left, "left"), link_points(right, "right"))
            if not res["ok"]:
                # 逃逸规则：如果当前已经在违规，而这一步让它变好，就放行
                cur_arm = cur.get("arm_gap_m", 0.0)
                new_arm = res.get("arm_gap_m", 0.0)
                if (not cur["ok"]) and new_arm > cur_arm + 1e-4:
                    return None
                return res["message"]
        return None

    def _path_gap_locked(self, changes: dict[str, float], steps: int = 12) -> tuple[float, float]:
        """返回 (当前间隙, 起点→终点路径上的最小间隙)。

        只查终点是不够的：两条臂同时在动时，中间会经过终点都没覆盖的姿态；
        而且两臂不同步，实际轨迹可能比任何单条指令的终点都更近。
        """
        left0, right0 = self._pcts_for("left"), self._pcts_for("right")
        left1, right1 = dict(left0), dict(right0)
        for name, pct in changes.items():
            if name.startswith("left_arm_"):
                left1[name[len("left_arm_"):]] = pct
            elif name.startswith("right_arm_"):
                right1[name[len("right_arm_"):]] = pct
        current = collision.clearance(link_points(left0, "left"),
                                      link_points(right0, "right"))["clearance_m"]
        worst = current
        for i in range(1, steps + 1):
            t = i / steps
            left = {k: left0[k] + (left1[k] - left0[k]) * t for k in left0}
            right = {k: right0[k] + (right1[k] - right0[k]) * t for k in right0}
            gap = collision.clearance(link_points(left, "left"),
                                      link_points(right, "right"))["clearance_m"]
            if gap < worst:
                worst = gap
        return current, worst

    def _joint_move_blocked_locked(self, name: str, pct: float) -> str | None:
        """关节点动的自碰撞检查，带"逃逸"规则。

        只要目标姿态比当前姿态**更安全**就放行 —— 否则一旦已经陷在碰撞里，
        任何动作都会被拒绝，手臂就再也退不出来了。
        """
        if not (name.startswith("left_arm_") or name.startswith("right_arm_")):
            return None
        return self._path_check_locked({name: pct})

    def set_joint_pct(self, name: str, pct: float) -> dict:
        with self.lock:
            joint = self.joints.get(name)
            if joint is None:
                return {"ok": False, "message": f"未知关节 {name}"}
            blocked = self._joint_move_blocked_locked(name, pct)
            if blocked is not None:
                return {"ok": False, "message": blocked}
            if name.startswith(self.arm_prefix):
                self._cancel_arm_locked(stop=False)
            joint.target = joint.pct_to_raw(pct)
            self.estop = False
            return {"ok": True}

    def nudge(self, name: str, delta_pct: float) -> dict:
        with self.lock:
            joint = self.joints.get(name)
            if joint is None:
                return {"ok": False, "message": f"未知关节 {name}"}
            target = joint.target_pct + delta_pct
            blocked = self._joint_move_blocked_locked(name, target)
            if blocked is not None:
                return {"ok": False, "message": blocked}
            if name.startswith(self.arm_prefix):
                self._cancel_arm_locked(stop=False)
            joint.target = joint.pct_to_raw(target)
            self.estop = False
            return {"ok": True}

    def all_mid(self) -> None:
        with self.lock:
            self._cancel_arm_locked(stop=False)
            for joint in self.joints.values():
                joint.target = joint.pct_to_raw(50.0)
            self.estop = False

    def home_pose(self) -> dict:
        """把所有关节送回初始姿态（见 HOME_POSE_PCT）。

        平移由控制循环的 slew 限制逐 tick 推进，所以不会一步跳到目标。
        """
        with self.lock:
            self._cancel_arm_locked(stop=False)
            if self.estop:
                self.log("home: 急停处于激活状态，先解除再回初始姿态", "warn")
                self.estop = False
            applied, missing = [], []
            for name, pct in self.home_pose_pct.items():
                joint = self.joints.get(name)
                if joint is None:
                    missing.append(name)
                    continue
                joint.target = joint.pct_to_raw(pct)
                applied.append(name)
            self.log(f"回到初始姿态：{len(applied)} 个关节", "info")
            return {"ok": not missing, "applied": len(applied), "missing": missing}

    def record_home_pose(self) -> dict:
        """把当前姿态记为初始姿态（写 calibration/home_pose.json）。

        用法：松力矩 -> 手动摆好 -> 点“记录为初始姿态” -> 上力矩。
        """
        with self.lock:
            if not self.joints:
                return {"ok": False, "message": "还没连接，读不到关节位置"}
            current = {name: round(j.pct, 1) for name, j in self.joints.items()}
            try:
                save_home_pose(current)
            except OSError as exc:
                return {"ok": False, "message": f"写入失败: {exc}"}
            self.home_pose_pct = current
            self.log(f"已记录初始姿态（{len(current)} 个关节）", "info")
            return {"ok": True, "count": len(current), "joints": current}

    def set_base(self, x: float, y: float, theta: float) -> None:
        with self.lock:
            if self.estop:
                return
            self.base_cmd = (x, y, theta)
            self.last_base_cmd = time.monotonic()

    def base_button(self, direction: str) -> None:
        """Convenience mapping used by the UI's base buttons."""
        mapping = {
            "forward": (BASE_SPEED, 0.0, 0.0),
            "backward": (-BASE_SPEED, 0.0, 0.0),
            "left": (0.0, BASE_SPEED, 0.0),
            "right": (0.0, -BASE_SPEED, 0.0),
            "rotate_left": (0.0, 0.0, ROT_SPEED),
            "rotate_right": (0.0, 0.0, -ROT_SPEED),
            "stop": (0.0, 0.0, 0.0),
        }
        self.set_base(*mapping.get(direction, (0.0, 0.0, 0.0)))

    def stop_base(self) -> None:
        with self.lock:
            self.base_cmd = (0.0, 0.0, 0.0)
            self.last_base_cmd = time.monotonic()

    def emergency_stop(self) -> None:
        with self.lock:
            self.estop = True
            self.base_cmd = (0.0, 0.0, 0.0)
            self._cancel_arm_locked(stop=True)
            for joint in self.joints.values():
                joint.target = joint.raw
            self.log("E-STOP: base stopped, holding current pose", "error")

    def clear_estop(self) -> None:
        with self.lock:
            self.estop = False
            for joint in self.joints.values():
                joint.target = joint.raw
            self.log("E-stop cleared; joints hold current pose", "info")

    # -- arm commands ----------------------------------------------------
    @property
    def arm_prefix(self) -> str:
        """当前手臂的关节名前缀。指令台默认左臂，可切到右臂。"""
        return f"{self.arm_side}_arm_"

    def set_arm_side(self, side: str) -> dict:
        """切换指令台驱动的臂；切换时先终止正在执行的臂动作。"""
        side = str(side or "").strip().lower()
        if side not in ("left", "right"):
            return {"ok": False, "message": "side 只能是 left 或 right"}
        with self.lock:
            self._cancel_arm_locked(stop=True)
            self.arm_side = side
            self.log(f"指令台目标改为{'左' if side == 'left' else '右'}臂", "info")
            return {"ok": True, "side": side}

    def set_max_joint_rate(self, frac) -> dict:
        """设置关节速度上限（占行程比例/秒）。调试时用它把动作放慢。"""
        with self.lock:
            try:
                v = float(frac)
            except (TypeError, ValueError):
                return {"ok": False, "message": "速度必须是数字（占行程比例/秒）"}
            if not math.isfinite(v) or not (0.01 <= v <= 0.30):
                return {"ok": False, "message": "速度需在 0.01 – 0.30 之间（1%/s – 30%/s）"}
            self.max_joint_frac_per_s = v
            _save_rate_limit(v)
            self.log(f"关节限速设为 {v * 100:.1f}%/s（已保存，重启后仍然有效）",
                     "warn" if v < 0.10 else "info")
            return {"ok": True, "max_joint_frac_per_s": v}

    def list_scenes(self) -> list[dict]:
        return scene_mod.list_scenes()

    def load_scene(self, name: str) -> dict:
        """加载场景：桌面高度随之生效，环境几何从此不再硬编码。"""
        try:
            info = scene_mod.load_scene(name)
        except (FileNotFoundError, ValueError) as exc:
            return {"ok": False, "message": str(exc)}
        with self.lock:
            self.scene_name = info["name"]
            self.table_height_m = info["z_table"]
            self.log(f"场景「{info['name']}」已加载：桌面 {info['z_table'] * 100:.1f} cm"
                     + ("（含相机映射）" if info["has_homography"] else "（仅高度）"))
        return {"ok": True, **info}

    def set_table_height(self, height_m) -> dict:
        """记录桌面高度；传 None 关闭该约束。"""
        with self.lock:
            if height_m is None:
                self.table_height_m = None
                self.log("桌面高度约束已关闭", "warn")
                return {"ok": True, "table_height_m": None}
            try:
                h = float(height_m)
            except (TypeError, ValueError):
                return {"ok": False, "message": "桌面高度必须是数字（米）"}
            if not math.isfinite(h) or not (-0.3 <= h <= 1.2):
                return {"ok": False, "message": "桌面高度需在 -0.3 ~ 1.2 m 之间"}
            self.table_height_m = h
            self.log(f"桌面高度设为 {h * 100:.1f} cm（末端最低 {h * 100 + self.table_clearance_m * 100:.1f} cm）")
            return {"ok": True, "table_height_m": h,
                    "min_ee_z": h + self.table_clearance_m}

    def _pcts_for(self, side: str) -> dict[str, float]:
        """指定一侧的 6 个关节百分比（与 arm_side 无关）。"""
        out = {}
        for short in ARM_JOINTS:
            joint = self.joints.get(f"{side}_arm_{short}")
            out[short] = joint.pct if joint is not None else 50.0
        return out

    def _collision_gap_locked(self, overrides: dict[str, float] | None = None) -> float:
        """自碰撞检查；返回错误说明或 None。

        ``overrides`` 是"将要下发"的关节目标（全名 -> pct），用来检查动作
        **结束之后**的姿态，而不是当前姿态。
        """
        left = self._pcts_for("left")
        right = self._pcts_for("right")
        for name, pct in (overrides or {}).items():
            if name.startswith("left_arm_"):
                left[name[len("left_arm_"):]] = pct
            elif name.startswith("right_arm_"):
                right[name[len("right_arm_"):]] = pct
        return collision.clearance(link_points(left, "left"),
                                    link_points(right, "right"))["clearance_m"]

    def _collision_message_locked(self, overrides=None) -> str | None:
        gap = self._collision_gap_locked(overrides)
        if gap >= collision.DEFAULT_MARGIN_M:
            return None
        return (f"自碰撞：最小间隙 {gap * 100:.1f} cm，小于安全间隙 "
                f"{collision.DEFAULT_MARGIN_M * 100:.0f} cm，已拒绝")

    def _arm_name(self, short: str) -> str:
        return f"{self.arm_prefix}{short}"

    def _arm_joint(self, short: str) -> Joint | None:
        return self.joints.get(self._arm_name(short))

    def _arm_pcts_locked(self) -> dict[str, float]:
        """Current (raw) percentage for every arm joint, short names."""
        out: dict[str, float] = {}
        for short in ARM_JOINTS:
            joint = self._arm_joint(short)
            out[short] = joint.pct if joint is not None else 50.0
        return out

    def _arm_ready_locked(self) -> str | None:
        if not self.connected:
            return "机器人未连接"
        missing = [self._arm_name(short) for short in ARM_JOINTS
                   if self._arm_joint(short) is None]
        if missing:
            return f"机械臂关节不可用: {', '.join(missing)}"
        return None

    def _arm_safety_error_locked(self) -> str | None:
        if self.estop:
            return "E-STOP 已触发，手臂动作中止"
        if self.arm_safety_stop:
            return self.arm_safety_stop
        if not self.torque:
            return "手臂力矩未使能"
        if self.error:
            return f"机器人错误: {self.error}"
        return None

    def _cancel_arm_locked(self, stop: bool = True) -> None:
        """Forget the current arm command; optionally hold the current pose."""
        if stop:
            for short in ARM_JOINTS:
                joint = self._arm_joint(short)
                if joint is not None:
                    joint.target = joint.raw
                    joint.goal = joint.raw
                    joint.goal_f = float(joint.raw)
        self.arm_busy = False
        self.arm_motion = None
        self.arm_action = None
        self.arm_t0 = 0.0

    @staticmethod
    def _smoothstep(t: float) -> float:
        t = clamp(t, 0.0, 1.0)
        return t * t * (3.0 - 2.0 * t)

    @staticmethod
    def _min_jerk(t: float) -> float:
        """Quintic minimum-jerk easing: s(0)=0, s(1)=1, v(0)=v(1)=0, a(0)=a(1)=0.

        Peak derivative is 1.875 at t=0.5, giving zero-impact start/stop on
        STS3215 servos even during brisk transit moves.
        """
        t = clamp(t, 0.0, 1.0)
        return t * t * t * (10.0 + t * (-15.0 + 6.0 * t))

    @staticmethod
    def _arm_duration(distance_m: float) -> float:
        """Duration for a minimum-jerk profile whose peak speed is the cap.

        min-jerk's peak derivative is 1.875, so 1.875 * distance / v_max keeps
        the Cartesian peak speed at the contract limit.
        """
        return max(0.10, 1.875 * max(0.0, distance_m) / ARM_MAX_SPEED_MPS)

    def _start_arm_motion_locked(self, end_pct: dict[str, float], duration: float,
                                 action: str,
                                 speed_frac: float | None = None) -> None:
        start = {}
        for short in end_pct:
            joint = self._arm_joint(short)
            if joint is None:
                continue
            start[short] = joint.pct
            raw = joint.pct_to_raw(joint.pct)
            # Freeze both target and last commanded goal at the current pose.
            # The motion profile below then advances goal directly along the
            # minimum-jerk curve without slew lag.
            joint.target = raw
            joint.goal = raw
            joint.goal_f = float(raw)
        # 关节空间硬限速：按每个关节跨度与单条指令的生效限速反推最短时长，
        # 保证最小加加速度曲线（峰值斜率 1.875）在任何时刻都不会超速。
        # 若调用方显式传入 speed_frac（如空载高速转移 0.13、接触慢速 0.05），
        # 只作用于本次轨迹，不修改全局 max_joint_frac_per_s 或 limits.json。
        gripper_only = bool(start) and all(short == "gripper" for short in start)
        if speed_frac is not None:
            hard_cap = (GRIPPER_MAX_COMMAND_SPEED_FRAC
                        if gripper_only else ARM_MAX_COMMAND_SPEED_FRAC)
            eff_base = clamp(float(speed_frac), ARM_MIN_COMMAND_SPEED_FRAC, hard_cap)
        else:
            eff_base = self.max_joint_frac_per_s

        max_span = 0.0
        min_duration = 0.0
        for short, start_pct in start.items():
            span = abs(float(end_pct[short]) - start_pct) / 100.0
            max_span = max(max_span, span)
            if short == "gripper" and speed_frac is not None:
                # Gripper is hardware torque-limited (30%); don't let opening the
                # jaw drag out a simultaneous 5-axis hover transit.
                eff_j = min(GRIPPER_MAX_COMMAND_SPEED_FRAC, max(eff_base, eff_base * 2.5))
            else:
                eff_j = min(eff_base, JOINT_RATE_CAPS.get(short, eff_base))
            if span > 1e-6:
                min_duration = max(min_duration, 1.875 * span / eff_j)
        if duration < min_duration:
            duration = min_duration
            if speed_frac is None:
                self.log(f"按关节限速拉长动作时长至 {duration:.2f}s（最大跨度 {max_span * 100:.0f}%）",
                         "warn")

        self.arm_motion = {
            "start": start,
            "end": {short: clamp(float(pct), 0.0, 100.0)
                    for short, pct in end_pct.items()},
            "duration": max(0.05, float(duration)),
            "speed_frac": round(eff_base, 4),
            "t0": time.monotonic(),
        }
        self.arm_busy = True
        self.arm_action = action
        self.arm_t0 = time.monotonic()

    def _update_arm_motion_locked(self, now: float) -> None:
        motion = self.arm_motion
        if not self.arm_busy or motion is None:
            return
        elapsed = now - float(motion["t0"])
        progress = clamp(elapsed / float(motion["duration"]), 0.0, 1.0)
        eased = self._min_jerk(progress)
        for short, start in motion["start"].items():
            joint = self._arm_joint(short)
            if joint is None:
                continue
            end = float(motion["end"][short])
            raw = joint.pct_to_raw(start + (end - start) * eased)
            joint.target = raw
            joint.goal = raw
            joint.goal_f = float(raw)

    def _arm_settled_locked(self) -> bool:
        for short in ARM_JOINTS:
            joint = self._arm_joint(short)
            if joint is None:
                continue
            # Goal must have been commanded and the measured raw position must
            # have caught up; the latter matters in the demo backend where the
            # simulated servo moves toward its goal over several ticks.
            if abs(joint.goal - joint.target) > ARM_SETTLE_RAW:
                return False
            # Real servos keep a small following error under gravity; a fixed
            # 1-count tolerance would leave the command "busy" until the 20 s
            # watchdog fires.  Allow 0.5 % of travel (and the grace deadline in
            # _arm_after_tick_locked) instead.
            span = max(1, joint.hi - joint.lo)
            tolerance = max(ARM_SETTLE_RAW * 2, int(round(span * ARM_SETTLE_FRAC)))
            if abs(joint.raw - joint.target) > tolerance:
                return False
        return True

    def _arm_after_tick_locked(self, now: float) -> None:
        if not self.arm_busy:
            return
        motion = self.arm_motion
        watchdog_s = ARM_WATCHDOG_S
        if motion is not None:
            watchdog_s = max(ARM_WATCHDOG_S, float(motion["duration"]) + ARM_SETTLE_GRACE_S + 5.0)
        if now - self.arm_t0 > watchdog_s:
            self._abort_arm_locked(
                f"手臂动作超过 {watchdog_s:.0f} s，已强制停止")
            return
        reason = self._arm_safety_error_locked()
        if reason is not None:
            self._abort_arm_locked(reason)
            return
        if motion is not None and now - float(motion["t0"]) < float(motion["duration"]):
            return
        settled = self._arm_settled_locked()
        if not settled and motion is not None:
            grace_s = ARM_SETTLE_GRACE_S
            if self.arm_action == "gripper":
                gj = self._arm_joint("gripper")
                if gj is not None and gj.load >= 100:
                    grace_s = GRIPPER_STALL_GRACE_S
            grace = float(motion["duration"]) + grace_s
            if now - float(motion["t0"]) >= grace:
                # The profile is over and the servo is only chasing its own
                # following error (or pinched firmly against an object): done.
                settled = True
        if settled:
            self.arm_busy = False
            self.arm_motion = None
            self.arm_action = None
            self.arm_t0 = 0.0

    def _abort_arm_locked(self, reason: str) -> None:
        self._cancel_arm_locked(stop=True)
        self.arm_last_error = reason
        self.log(reason, "error")

    def _arm_state_locked(self) -> dict[str, Any]:
        if any(self._arm_joint(short) is None for short in ARM_JOINTS):
            return {
                "side": self.arm_side,
                "ee": {"x": 0.0, "y": 0.0, "z": 0.0},
                "gripper_mm": 0.0,
                "roll_deg": 0.0,
                "busy": False,
                "frame": "base",
                "gripper_max_mm": round(self.gripper_max_mm, 1),
            }
        pcts = self._arm_pcts_locked()
        pose = forward_kinematics(pcts, self.gripper_max_mm, side=self.arm_side)
        return {
            "side": self.arm_side,
            "table_height_m": self.table_height_m,
            "scene": self.scene_name,
            "table_clearance_m": self.table_clearance_m,
            "ee": {"x": round(pose.x, 4), "y": round(pose.y, 4), "z": round(pose.z, 4)},
            "gripper_mm": round(pose.gripper_mm, 1),
            "roll_deg": round(pose.roll_deg, 1),
            "busy": bool(self.arm_busy),
            "frame": "base",
            "gripper_max_mm": round(self.gripper_max_mm, 1),
        }

    def arm_state(self) -> dict[str, Any]:
        with self.lock:
            return self._arm_state_locked()

    @staticmethod
    def _parse_speed_frac(speed_frac: Any) -> tuple[float | None, str | None]:
        if speed_frac is None:
            return None, None
        try:
            v = float(speed_frac)
        except (TypeError, ValueError):
            return None, "speed_frac 必须是数字"
        if not math.isfinite(v) or v <= 0.0:
            return None, "speed_frac 必须是正数"
        return v, None

    def move_arm_joints(self, targets_pct: dict[str, float],
                        speed_frac: float | None = None) -> dict[str, Any]:
        """Synchronized minimum-jerk joint-space move on the active arm.

        All joints start and arrive simultaneously with zero start/end velocity
        and zero start/end acceleration.  Optional ``speed_frac`` overrides the
        peak joint rate for this trajectory only (capped safely by
        ARM_MAX_COMMAND_SPEED_FRAC / GRIPPER_MAX_COMMAND_SPEED_FRAC) without
        mutating global ``limits.json``.
        """
        with self.lock:
            ready = self._arm_ready_locked()
            if ready is not None:
                return {"ok": False, "message": ready}
            if self.arm_busy:
                return {"ok": False, "message": "手臂正在执行动作，请稍候（或发送 arm.stop）"}
            safety = self._arm_safety_error_locked()
            if safety is not None:
                return {"ok": False, "message": safety}
            spd, spd_err = self._parse_speed_frac(speed_frac)
            if spd_err is not None:
                return {"ok": False, "message": spd_err}
            if not isinstance(targets_pct, dict) or not targets_pct:
                return {"ok": False, "message": "targets 必须是非空关节字典"}

            end: dict[str, float] = {}
            prefix = self.arm_prefix
            for raw_key, raw_val in targets_pct.items():
                key = str(raw_key).strip()
                if key.startswith(prefix):
                    key = key[len(prefix):]
                if key not in ARM_JOINTS:
                    return {"ok": False, "message": f"未知手臂关节: {raw_key!r}"}
                try:
                    val = float(raw_val)
                except (TypeError, ValueError):
                    return {"ok": False, "message": f"关节 {key} 目标必须是数字"}
                if not math.isfinite(val):
                    return {"ok": False, "message": f"关节 {key} 目标必须是有限数字"}
                end[key] = clamp(val, 0.0, 100.0)

            changes = {self._arm_name(short): pct for short, pct in end.items()}
            blocked = self._path_check_locked(changes)
            if blocked is not None:
                return {"ok": False, "message": blocked}

            self._start_arm_motion_locked(end, 0.10, "joints", speed_frac=spd)
            self.arm_last_error = None
            dur = float(self.arm_motion["duration"]) if self.arm_motion else 0.0
            eff = float(self.arm_motion["speed_frac"]) if self.arm_motion else self.max_joint_frac_per_s
            return {
                "ok": True,
                "targets": {k: round(v, 2) for k, v in end.items()},
                "duration_s": round(dur, 2),
                "speed_frac": round(eff, 4),
                "message": f"平滑关节轨迹 {len(end)} 轴 ({dur:.2f}s @ {eff * 100:.0f}%/s)",
            }

    def move_delta(self, dx: float, dy: float, dz: float,
                   speed_frac: float | None = None) -> dict[str, Any]:
        """Move the end effector by a small base-frame delta (metres)."""
        with self.lock:
            ready = self._arm_ready_locked()
            if ready is not None:
                return {"ok": False, "message": ready}
            if self.arm_busy:
                return {"ok": False, "message": "手臂正在执行动作，请稍候（或发送 arm.stop）"}
            safety = self._arm_safety_error_locked()
            if safety is not None:
                return {"ok": False, "message": safety}
            spd, spd_err = self._parse_speed_frac(speed_frac)
            if spd_err is not None:
                return {"ok": False, "message": spd_err}
            try:
                delta = (float(dx), float(dy), float(dz))
            except (TypeError, ValueError):
                return {"ok": False, "message": "移动参数必须是数字"}
            if not all(math.isfinite(v) for v in delta):
                return {"ok": False, "message": "移动参数必须是有限数字"}
            distance = math.sqrt(sum(v * v for v in delta))
            if distance <= 1e-9:
                return {"ok": False, "message": "移动量为 0"}
            if distance > ARM_MAX_DELTA_M + 1e-9:
                return {"ok": False,
                        "message": f"单次移动不能超过 10 cm（请求 {distance * 100:.1f} cm）"}

            current = self._arm_pcts_locked()
            result = inverse_kinematics(current, delta, side=self.arm_side)

            # 目标点不可达时，逆解会把关节投影到边界，投影结果可能把末端推向
            # **相反方向**（实测：请求向左 5cm，实际得到向右 5cm）。这种"求你往左、
            # 它往右"的静默反向必须拒绝，否则操作者会以为方向搞反了。
            # 桌面约束：末端不许低于桌面（+ 余量）。这是不需要任何传感器的
            # 环境碰撞防线，只要标定过一次桌面高度。
            if self.table_height_m is not None:
                floor = self.table_height_m + self.table_clearance_m
                if result.target_ee[2] < floor:
                    return {"ok": False,
                            "message": (f"会低于桌面：目标 z={result.target_ee[2] * 100:.1f} cm "
                                        f"< 下限 {floor * 100:.1f} cm（桌面 "
                                        f"{self.table_height_m * 100:.1f} + 余量 "
                                        f"{self.table_clearance_m * 100:.0f} cm），已拒绝")}

            dot = sum(a * b for a, b in zip(result.applied, delta))
            if dot < 0:
                return {"ok": False,
                        "message": ("该方向在当前姿态下不可达：投影会把末端推向反方向，已拒绝。"
                                    "请先把手臂移到工作空间中间（例如点「回到初始姿态」后"
                                    "再用关节面板把肩抬到 50%、肘放到 0%）。")}

            end = {short: result.target_pct[short] for short in IK_JOINTS}
            # 用**路径**最小间隙，而不是终点：arm.move 会让 4 个关节同时插值，
            # 中间经过的姿态可能比终点更近。
            changes = {self._arm_name(short): pct for short, pct in end.items()}
            blocked = self._path_check_locked(changes)
            if blocked is not None:
                return {"ok": False, "message": blocked}
            self._start_arm_motion_locked(end, self._arm_duration(result.applied_norm), "move",
                                          speed_frac=spd)
            self.arm_last_error = None
            return {
                "ok": True,
                "applied": {"x": round(result.applied[0], 4),
                            "y": round(result.applied[1], 4),
                            "z": round(result.applied[2], 4)},
                "target": {"x": round(result.target_ee[0], 4),
                           "y": round(result.target_ee[1], 4),
                           "z": round(result.target_ee[2], 4)},
                "reachable": result.reachable,
                "message": result.message,
            }

    def move_to_xyz(self, x: float, y: float, z: float,
                    speed_frac: float | None = None) -> dict[str, Any]:
        """Move the active arm end-effector to an absolute base-frame point (metres)."""
        with self.lock:
            ready = self._arm_ready_locked()
            if ready is not None:
                return {"ok": False, "message": ready}
            if self.arm_busy:
                return {"ok": False, "message": "手臂正在执行动作，请稍候（或发送 arm.stop）"}
            safety = self._arm_safety_error_locked()
            if safety is not None:
                return {"ok": False, "message": safety}
            spd, spd_err = self._parse_speed_frac(speed_frac)
            if spd_err is not None:
                return {"ok": False, "message": spd_err}
            try:
                goal = (float(x), float(y), float(z))
            except (TypeError, ValueError):
                return {"ok": False, "message": "目标坐标必须是数字"}
            if not all(math.isfinite(v) for v in goal):
                return {"ok": False, "message": "目标坐标必须是有限数字"}

            if self.table_height_m is not None:
                floor = self.table_height_m + self.table_clearance_m
                if goal[2] < floor:
                    return {"ok": False,
                            "message": (f"会低于桌面：目标 z={goal[2] * 100:.1f} cm "
                                        f"< 下限 {floor * 100:.1f} cm（桌面 "
                                        f"{self.table_height_m * 100:.1f} + 余量 "
                                        f"{self.table_clearance_m * 100:.0f} cm），已拒绝")}

            current = self._arm_pcts_locked()
            pose = forward_kinematics(current, self.gripper_max_mm, side=self.arm_side)
            delta = (goal[0] - pose.x, goal[1] - pose.y, goal[2] - pose.z)
            distance = math.sqrt(sum(v * v for v in delta))
            if distance <= 1e-4:
                return {
                    "ok": True,
                    "applied": {"x": 0.0, "y": 0.0, "z": 0.0},
                    "target": {"x": round(goal[0], 4), "y": round(goal[1], 4), "z": round(goal[2], 4)},
                    "actual": {"x": round(pose.x, 4), "y": round(pose.y, 4), "z": round(pose.z, 4)},
                    "reachable": True,
                    "ee_err_m": round(distance, 4),
                    "message": "已在目标位置",
                }
            if distance > ARM_MAX_GOTO_DIST_M + 1e-9:
                return {"ok": False,
                        "message": f"单次绝对移动不能超过 {ARM_MAX_GOTO_DIST_M * 100:.0f} cm（请求 {distance * 100:.1f} cm）"}

            result = inverse_kinematics(current, delta, side=self.arm_side)
            ee_err = math.dist(result.actual_ee, goal)
            if ee_err > 0.025:
                return {"ok": False,
                        "reachable": False,
                        "ee_err_m": round(ee_err, 4),
                        "actual": {"x": round(result.actual_ee[0], 4),
                                   "y": round(result.actual_ee[1], 4),
                                   "z": round(result.actual_ee[2], 4)},
                        "message": f"目标点不可达：最近可达点偏差 {ee_err * 100:.1f} cm（已拒绝）"}

            end = {short: result.target_pct[short] for short in IK_JOINTS}
            changes = {self._arm_name(short): pct for short, pct in end.items()}
            blocked = self._path_check_locked(changes)
            if blocked is not None:
                return {"ok": False, "message": blocked}

            self._start_arm_motion_locked(end, self._arm_duration(result.applied_norm), "goto",
                                          speed_frac=spd)
            self.arm_last_error = None
            return {
                "ok": True,
                "applied": {"x": round(result.applied[0], 4),
                            "y": round(result.applied[1], 4),
                            "z": round(result.applied[2], 4)},
                "target": {"x": round(goal[0], 4), "y": round(goal[1], 4), "z": round(goal[2], 4)},
                "actual": {"x": round(result.actual_ee[0], 4),
                           "y": round(result.actual_ee[1], 4),
                           "z": round(result.actual_ee[2], 4)},
                "reachable": result.reachable,
                "ee_err_m": round(ee_err, 4),
                "message": result.message,
            }

    def set_gripper_width_mm(self, width_mm: float,
                             speed_frac: float | None = None) -> dict[str, Any]:
        """Command a gripper opening width in millimetres (0..max)."""
        with self.lock:
            ready = self._arm_ready_locked()
            if ready is not None:
                return {"ok": False, "message": ready}
            if self.arm_busy:
                return {"ok": False, "message": "手臂正在执行动作，请稍候（或发送 arm.stop）"}
            safety = self._arm_safety_error_locked()
            if safety is not None:
                return {"ok": False, "message": safety}
            spd, spd_err = self._parse_speed_frac(speed_frac)
            if spd_err is not None:
                return {"ok": False, "message": spd_err}
            try:
                width = float(width_mm)
            except (TypeError, ValueError):
                return {"ok": False, "message": "夹爪宽度必须是数字"}
            if not math.isfinite(width):
                return {"ok": False, "message": "夹爪宽度必须是有限数字"}
            if width < 0.0 or width > self.gripper_max_mm + 1e-9:
                return {"ok": False,
                        "message": f"夹爪宽度需在 0–{self.gripper_max_mm:.0f} mm 之间"}
            pct = gripper_width_to_pct(width, self.gripper_max_mm)
            joint = self._arm_joint("gripper")
            span = abs(pct - joint.pct) / 100.0
            duration = 0.15 + 0.75 * span
            self._start_arm_motion_locked({"gripper": pct}, duration, "gripper",
                                          speed_frac=spd)
            self.arm_last_error = None
            actual = gripper_pct_to_width(pct, self.gripper_max_mm)
            return {
                "ok": True,
                "applied": {"width_mm": round(actual, 1)},
                "message": f"夹爪开口 {actual:.0f} mm",
            }

    def rotate_roll(self, delta_deg: float,
                    speed_frac: float | None = None) -> dict[str, Any]:
        """Rotate the wrist roll by a contract-signed angle (positive = cw)."""
        with self.lock:
            ready = self._arm_ready_locked()
            if ready is not None:
                return {"ok": False, "message": ready}
            if self.arm_busy:
                return {"ok": False, "message": "手臂正在执行动作，请稍候（或发送 arm.stop）"}
            safety = self._arm_safety_error_locked()
            if safety is not None:
                return {"ok": False, "message": safety}
            spd, spd_err = self._parse_speed_frac(speed_frac)
            if spd_err is not None:
                return {"ok": False, "message": spd_err}
            try:
                degrees = float(delta_deg)
            except (TypeError, ValueError):
                return {"ok": False, "message": "旋转角度必须是数字"}
            if not math.isfinite(degrees):
                return {"ok": False, "message": "旋转角度必须是有限数字"}
            if abs(degrees) < 1e-9:
                return {"ok": False, "message": "旋转角度为 0"}
            if abs(degrees) > ARM_ROLL_MAX_DEG + 1e-9:
                return {"ok": False, "message": "单次旋转不能超过 90°"}

            joint = self._arm_joint("wrist_roll")
            delta_pct = roll_delta_to_pct(degrees)
            target_pct = joint.pct + delta_pct
            if target_pct < -1e-6 or target_pct > 100.0 + 1e-6:
                room_deg = ((100.0 - joint.pct) if delta_pct > 0 else joint.pct) / 100.0
                room_deg *= 360.0 / max(abs(ROLL_SIGN), 1e-9)
                return {
                    "ok": False,
                    "message": f"腕部旋转超出标定行程（当前方向最多 {room_deg:.1f}°）",
                }
            target_pct = clamp(target_pct, 0.0, 100.0)
            duration = max(0.12, 0.9 * abs(degrees) / ARM_ROLL_MAX_DEG)
            self._start_arm_motion_locked({"wrist_roll": target_pct}, duration, "roll",
                                          speed_frac=spd)
            self.arm_last_error = None
            applied = (target_pct - joint.pct) * 360.0 / 100.0 * ROLL_SIGN
            return {
                "ok": True,
                "applied": {"delta_deg": round(applied, 1),
                            "roll_deg": round(roll_deg_from_pct(target_pct), 1)},
                "message": f"腕部旋转 {applied:+.0f}°",
            }

    def arm_stop(self) -> dict[str, Any]:
        """Immediately stop an arm command and clear its target."""
        with self.lock:
            was_busy = self.arm_busy
            self._cancel_arm_locked(stop=True)
            self.log("arm.stop: arm targets cleared", "info")
            return {"ok": True, "busy": False, "was_busy": was_busy,
                    "message": "手臂已停止"}

    def arm_reset(self) -> dict[str, Any]:
        """Return the arm to the home pose (mid-workspace, not mid-travel).

        "All joints at 50 %" is close to full extension for this arm, which
        leaves no room to move and makes the next 5 cm command fail.  Go to a
        home pose that sits at ~70 % of the reach instead.
        """
        with self.lock:
            ready = self._arm_ready_locked()
            if ready is not None:
                return {"ok": False, "message": ready}
            if self.arm_busy:
                return {"ok": False, "message": "手臂正在执行动作，请稍候（或先 arm.stop）"}
            safety = self._arm_safety_error_locked()
            if safety is not None:
                return {"ok": False, "message": safety}

            current = self._arm_pcts_locked()
            pose = forward_kinematics(current, self.gripper_max_mm, side=self.arm_side)
            home_y = -ARM_HOME_EE[1] if self.arm_side == "right" else ARM_HOME_EE[1]
            delta = (ARM_HOME_EE[0] - pose.x, home_y - pose.y,
                     ARM_HOME_EE[2] - pose.z)
            result = inverse_kinematics(current, delta, side=self.arm_side)
            if not result.reachable:
                self.all_mid()
                self.arm_busy = True
                self.arm_action = "reset"
                self.arm_motion = None
                self.arm_t0 = time.monotonic()
                self.arm_last_error = None
                self.log("arm.reset: home unreachable, falling back to all_mid", "warn")
                return {"ok": True, "message": "已回中位（home 不可达，使用 all_mid）"}
            end = {short: result.target_pct[short] for short in IK_JOINTS}
            # 用**路径**最小间隙，而不是终点：arm.move 会让 4 个关节同时插值，
            # 中间经过的姿态可能比终点更近。
            changes = {self._arm_name(short): pct for short, pct in end.items()}
            _, path_gap = self._path_gap_locked(changes)
            if path_gap < collision.DEFAULT_MARGIN_M:
                return {"ok": False,
                        "message": (f"自碰撞：路径最小间隙 {path_gap * 100:.1f} cm，"
                                    f"小于安全间隙 {collision.DEFAULT_MARGIN_M * 100:.0f} cm，"
                                    f"已拒绝")}
            self._start_arm_motion_locked(end, self._arm_duration(result.applied_norm), "reset")
            self.arm_last_error = None
            self.log("arm.reset: home pose", "info")
            return {
                "ok": True,
                "applied": {"x": round(result.applied[0], 4),
                            "y": round(result.applied[1], 4),
                            "z": round(result.applied[2], 4)},
                "target": {"x": round(result.target_ee[0], 4),
                           "y": round(result.target_ee[1], 4),
                           "z": round(result.target_ee[2], 4)},
                "message": "已回到初始位姿",
            }

    def release_torque(self) -> None:  # pragma: no cover - overridden
        raise NotImplementedError

    def _torque_limit_for(self, name: str) -> int | None:
        if "gripper" in name:
            return TORQUE_LIMITS["gripper"]
        if "_arm_" in name:
            return TORQUE_LIMITS["arm"]
        return None      # 底盘轮组不限（需要扭矩爬坡）

    def apply_torque_limits(self) -> list[str]:
        """把力矩上限写进舵机（公开入口，自己加锁）。"""
        with self.lock:
            return self._apply_torque_limits_locked()

    def _apply_torque_limits_locked(self) -> list[str]:
        """已持锁版本——enable_torque 内部调用它，避免重复取锁死锁。"""
        if True:
            if self.robot is None:
                return []
            bus1, bus2 = self._bus_motors()
            failed: list[str] = []
            wrote: dict[str, int] = {}
            for bus, names in ((self.robot.bus1, bus1), (self.robot.bus2, bus2)):
                by_limit: dict[int, dict[str, int]] = {}
                for name in names:
                    lim = self._torque_limit_for(name)
                    if lim is None:
                        continue
                    by_limit.setdefault(lim, {})[name] = lim
                for lim, payload in by_limit.items():
                    got = False
                    for attempt in range(3):
                        try:
                            bus.sync_write("Torque_Limit", payload, normalize=False,
                                           num_retry=1)
                            got = True
                            break
                        except Exception:
                            if attempt < 2:
                                time.sleep(0.03)
                    if got:
                        wrote.update({n: lim for n in payload})
                    else:
                        failed.extend(payload)
            if wrote:
                g = TORQUE_LIMITS["gripper"] / 10
                a = TORQUE_LIMITS["arm"] / 10
                self.log(f"力矩上限已写入：夹爪 {g:.0f}%、手臂 {a:.0f}%"
                         + (f"（失败 {len(failed)} 个）" if failed else ""),
                         "warn" if failed else "info")
            return failed

    def enable_torque(self) -> None:  # pragma: no cover - overridden
        raise NotImplementedError

    # -- loop ------------------------------------------------------------
    def tick(self) -> None:
        with self.lock:
            if not self.connected:
                return
            now = time.monotonic()
            # 用真实时间积分算限速，而不是"每个 tick 固定百分比"：
            # 控制循环的间隔会因串口重试、GIL、相机解码而抖动，
            # 固定步长会让运动随 tick 抖动而一顿一顿；按时间积分则速度恒定。
            dt = now - self._tick_prev if self._tick_prev else 1.0 / CONTROL_HZ
            self._tick_prev = now
            # 夹住异常值：偶发卡顿后不要一步跳很远（安全），也不要把速度算成 0
            # 不许"追赶"：卡顿后的下一拍不要加大步长补时间。允许补到 3 个周期时，
            # 一次 55ms 的长 tick 会让步长变成 1.66 倍，舵机上就是一次顿挫；而负载
            # 轮询每 0.5s 一次，正好制造规律性的"一抖一抖"。宁可整体慢一点。
            self._tick_dt = min(max(dt, 0.5 / CONTROL_HZ), 1.05 / CONTROL_HZ)
            if now - self.last_base_cmd > BASE_WATCHDOG_S:
                self.base_cmd = (0.0, 0.0, 0.0)
            self._update_arm_motion_locked(now)
            self._tick_locked()
            self._arm_after_tick_locked(now)

    def _tick_locked(self) -> None:  # pragma: no cover - overridden
        raise NotImplementedError

    def refresh(self) -> None:
        with self.lock:
            if not self.connected:
                return
            self._refresh_locked()

    def _refresh_locked(self) -> None:  # pragma: no cover - overridden
        raise NotImplementedError

    # -- state -----------------------------------------------------------
    def step_stats(self) -> dict:
        """最近约 200 拍的关节步长统计——量化"抖不抖"。"""
        steps = list(self._step_log)
        if not steps:
            return {"n": 0}
        mean = sum(steps) / len(steps)
        var = sum((x - mean) ** 2 for x in steps) / len(steps)
        return {"n": len(steps),
                "mean_counts": round(mean, 2),
                "std_counts": round(var ** 0.5, 2),
                "max_counts": round(max(steps), 2)}

    def state(self) -> dict[str, Any]:
        with self.lock:
            joints = [self.joints[name].as_dict() for _, names in self.groups for name in names]
            return {
                "mode": self.mode,
                "connected": self.connected,
                "torque": self.torque,
                "estop": self.estop,
                "error": self.error,
                # 手臂安全闸的状态（负载超限/碰撞停机），界面和脚本都要能看到
                "arm_safety_stop": getattr(self, "arm_safety_stop", None),
                "groups": [{"group": group, "joints": [pretty(n) for n in names]}
                           for group, names in self.groups],
                "joints": joints,
                "base": {
                    "x": round(self.base_cmd[0], 3),
                    "y": round(self.base_cmd[1], 3),
                    "theta": round(self.base_cmd[2], 1),
                },
                "arm": self._arm_state_locked(),
                "ts": time.time(),
            }

    def _set_all_targets_to_raw(self) -> None:
        for joint in self.joints.values():
            joint.target = joint.raw
            joint.goal = joint.raw
            joint.goal_f = float(joint.raw)

    def _apply_slew(self) -> dict[str, dict[str, int]]:
        """Advance the goal toward target and return per-bus write dicts."""
        changed: dict[str, dict[str, int]] = {}
        for _, names in self.groups:
            if names and names[0].startswith("base_"):
                continue
            bus_key = "bus1" if names and (names[0].startswith("left_arm_")
                                           or names[0].startswith("head_")) else "bus2"
            goals = {}
            for name in names:
                joint = self.joints[name]
                span = max(1, joint.hi - joint.lo)
                # 名义速率 × 本 tick 的真实时长；dt 已夹在 0.3–3 个周期之间
                rate = _rate_for(self.max_joint_frac_per_s, name) * self._tick_dt
                # 不要 max(1.0, ...)：那会让"每拍至少走 1 个计数"成为地板，
                # 小行程的夹爪因此永远慢于约 2%/s。浮点累加已经能处理
                # 亚计数步长（target 会在几次 tick 后跨过取整边界）。
                step = max(span * rate, 1e-9)
                # 浮点累加、写入时才取整。用整数累加会把 2.4 截成 2，
                # 每 tick 丢掉 0.4，运动就变成"走走停停"的微抖。
                before = joint.goal
                if joint.goal_f == 0.0:
                    joint.goal_f = float(joint.goal)
                delta = joint.target - joint.goal_f
                if abs(delta) <= step:
                    joint.goal_f = float(joint.target)
                else:
                    joint.goal_f += np.sign(delta) * step
                joint.goal = int(round(joint.goal_f))
                moved = abs(joint.goal - before)
                if moved and name.startswith(("left_arm_", "right_arm_", "head_")):
                    self._step_log.append(float(moved))
                    if len(self._step_log) > 200:
                        del self._step_log[:100]
                # 和"最后真正写进总线的值"比较，而不是和上一 tick 的内存值比较。
                # 轨迹路径（arm.move / reset）是直接改 joint.goal 的，那时
                # target-goal 恒为 0，若用内存值判断会判定"没变化"而永远不写，
                # 动作就会报成功但舵机一条指令都收不到。
                if joint.goal != joint.sent:
                    goals[name] = int(joint.goal)
            # 必须 merge，不能直接赋值：left_arm_* 和 head_* 都在 bus1 上，
            # 直接赋值会让后处理的分组覆盖前一个分组的目标，
            # 结果是左臂的目标每 tick 都被头部的目标顶掉、永远写不到总线。
            changed.setdefault(bus_key, {}).update(goals)
        return changed


# ---------------------------------------------------------------------------
# real robot
# ---------------------------------------------------------------------------
class RealBackend(BaseBackend):
    mode = "real"

    def __init__(self, calibration_dir: Path | None = None) -> None:
        super().__init__()
        self.robot = None
        self.calibration_dir = calibration_dir   # None = repo first, then cache
        self._last_goal_written: dict[str, int] = {}
        self._last_arm_health = 0.0
        self._arm_health_fails = 0
        self._prev_loads: dict[str, int] = {}
        self._limit_warned: dict[str, float] = {}
        self._temp_over_streak: dict[str, int] = {}

    def connect(self, port1: str, port2: str, robot_id: str = "my_xlerobot") -> None:
        if self.connected:
            return
        from lerobot_robot_xlerobot import XLerobot, XLerobotConfig

        calib_file, source = resolve_calibration(robot_id, self.calibration_dir)
        if not calib_file.is_file():
            candidates = calibration_candidates(robot_id)
            raise RuntimeError(
                "calibration file missing; checked:\n"
                f"  repo : {candidates['repo']}\n"
                f"  cache: {candidates['cache']}\n"
                "Run `lerobot-calibrate --robot.type=xlerobot ...`, or "
                "`tools/auto_calibrate.py ...` (it now exports this file automatically)."
            )
        self.log(f"calibration: {calib_file} (source: {source})")

        def close_quietly(robot) -> None:
            # Release any port a failed attempt may still hold. Never send commands:
            # the wrong board may be attached to that bus.
            for bus in (getattr(robot, "bus1", None), getattr(robot, "bus2", None)):
                if bus is None:
                    continue
                try:
                    bus.disconnect(disable_torque=False)
                except Exception:
                    pass

        def open_robot(p1: str, p2: str):
            cfg = XLerobotConfig(
                id=robot_id,
                port1=p1,
                port2=p2,
                calibration_dir=calib_file.parent,
                use_degrees=True,
                max_relative_target=None,   # this dashboard applies its own slew limit
                cameras={},                 # cameras are handled by CameraManager
            )
            self.log(f"connecting {p1} + {p2} (id={robot_id})")
            robot = XLerobot(cfg)
            # XLerobot.connect() asks for ENTER to restore the calibration file;
            # answer it non-interactively for the dashboard.
            import builtins
            original_input = builtins.input
            builtins.input = lambda *a, **k: ""
            try:
                robot.connect(calibrate=False)
            except Exception:
                close_quietly(robot)
                raise
            finally:
                builtins.input = original_input
            return robot

        try:
            robot = open_robot(port1, port2)
        except RuntimeError as exc:
            # The two boards are indistinguishable by name; the wrong A/B order is
            # caught by the motor-ID check before anything is written, so retry swapped.
            if "motor check failed" not in str(exc):
                raise
            self.log("motor check failed -> retrying with Port A / Port B swapped", "warn")
            robot = open_robot(port2, port1)

        self.robot = robot
        bus1, bus2 = robot.bus1, robot.bus2

        def ranges(bus, names):
            out = {}
            for name in names:
                cal = bus.calibration.get(name)
                if cal is None:
                    raise RuntimeError(
                        f"no calibration entry for {name}; delete the JSON and recalibrate"
                    )
                out[name] = (int(cal.range_min), int(cal.range_max))
            return out

        self.groups = []
        specs = [
            ("left", robot.left_arm_motors, bus1),
            ("right", robot.right_arm_motors, bus2),
            ("head", robot.head_motors, bus1),
        ]
        self.joints = {}
        for group, names, bus in specs:
            self.groups.append((group, list(names)))
            for name, (lo, hi) in ranges(bus, names).items():
                self.joints[name] = Joint(name=name, group=group, lo=lo, hi=hi)

        self.base_names = list(robot.base_motors)
        self._raw: dict[str, int] = {}
        self._refresh_locked()
        self._set_all_targets_to_raw()
        self.torque = True
        self.connected = True
        self.error = None
        self.log("connected; torque enabled; cameras are managed separately")

    def disconnect(self) -> None:
        with self.lock:
            if self.robot is not None:
                try:
                    self.robot.stop_base()
                except Exception:
                    pass
                try:
                    self.robot.disconnect()
                except Exception as exc:
                    self.log(f"disconnect warning: {exc}", "warn")
            self.robot = None
            self.connected = False
            self.torque = False
            self._cancel_arm_locked(stop=True)
            self.log("disconnected")

    # -- low level -------------------------------------------------------
    def _read_raw(self) -> dict[str, int]:
        bus1, bus2 = self.robot.bus1, self.robot.bus2
        out = {}
        out.update(bus1.sync_read("Present_Position",
                                  self.robot.left_arm_motors + self.robot.head_motors,
                                  normalize=False, num_retry=1))
        out.update(bus2.sync_read("Present_Position", self.robot.right_arm_motors,
                                  normalize=False, num_retry=1))
        return out

    def _poll_arm_health_locked(self) -> None:
        """Best-effort load/temperature check for the arm command watchdog.

        The LeRobot bus exposes these as standard STS3215 registers.  If a
        firmware variant lacks one, disable the poll after the first failure
        rather than breaking normal position control; the other safety checks
        (E-stop / torque / error) still apply.
        """
        # 不再因为一次读失败就永久关闭轮询：启动瞬间总线还没稳，第一次读取
        # 很容易失败，那样负载/温度会一直是 0，碰撞判据也就失效了。
        now = time.monotonic()
        moving = bool(self.arm_busy) or any(
            abs(j.target - j.goal) > 0 for j in (self.joints.get(n) for n in self.joints)
            if j is not None)
        # 有动作时 10Hz（碰撞必须及时停），空闲 1Hz。
        # num_retry 从 0 提到 1：之前的 10Hz 试验里 num_retry=0 的读失败会静默
        # 返回 0，负载全变 0、碰撞判据失效。提频必须同时加重试。
        # 只回落到 2Hz：14 个舵机的负载+温度读在 10Hz 时会把总线占满，
        # 写入被拖慢 —— 实测设定 3%/s 却只走出 0.84%/s，运动也因此发涩。
        # 平稳运动优先于碰撞采样率；碰撞的最终防线是写入节拍本身。
        # 固定 2Hz。原先"空闲 1Hz / 有动作 2Hz"，但夹爪顶住瓶子时
        # target 早已等于 goal（指令层面"动完了"），moving 变 False，
        # 采样退回 1Hz 且下面的检测被整体跳过——恰恰在最需要盯的时刻失明。
        if now - self._last_arm_health < 0.5:
            return
        self._last_arm_health = now
        # 两条总线、所有位置模式的关节都读一遍：负载/温度是判断"某个关节是不是
        # 正顶着机械限位在出力"的唯一直接指标，只监控左臂会漏掉右臂和头部。
        bus1_names = [n for n in self.joints if n.startswith(("left_arm_", "head_"))]
        bus2_names = [n for n in self.joints if n.startswith("right_arm_")]
        loads: dict[str, int] = {}
        temps: dict[str, int] = {}
        try:
            for bus, names in ((self.robot.bus1, bus1_names), (self.robot.bus2, bus2_names)):
                if not names:
                    continue
                loads.update(bus.sync_read("Present_Load", names, normalize=False, num_retry=1))
                temps.update(bus.sync_read("Present_Temperature", names, normalize=False, num_retry=1))
        except Exception as exc:  # noqa: BLE001 - 诊断寄存器，失败不能让循环挂掉
            self._arm_health_fails += 1
            if self._arm_health_fails == 1:
                self.log(f"负载/温度读取失败，将重试：{exc}", "warn")
            if self._arm_health_fails >= 20:
                # 连续失败就先退避，别把总线塞满
                self._last_arm_health = now + 5.0
            return
        self._arm_health_fails = 0
        for name, value in loads.items():
            joint = self.joints.get(name)
            if joint is not None:
                joint.load = int(value)
        for name, value in temps.items():
            joint = self.joints.get(name)
            if joint is not None:
                joint.temp = int(value)

        # 安全阈值仍只作用于左臂：arm_safety_stop 拦的是 arm.* 指令（只驱动左臂），
        # 把它绑到右臂或头部的负载上没有意义，反而会让左臂莫名拒绝动作。
        arm_motors = {self._arm_name(short) for short in ARM_JOINTS}
        arm_loads = {k: v for k, v in loads.items() if k in arm_motors}
        arm_temps = {k: v for k, v in temps.items() if k in arm_motors}
        for name, value in arm_loads.items():
            if abs(int(value)) & 0x3FF > ARM_LOAD_STOP:
                self.arm_safety_stop = f"负载超限: {name} load={int(value)} > {ARM_LOAD_STOP}"
                break

        # 碰撞停机：看负载的**突增**，不看绝对值。
        # 绝对值判据是错的——抬着手臂时正常持重就有 100 左右，把阈值压到 50
        # 会把正常持重当成碰撞（实测误判过一次）。撞上的特征是：一两个采样
        # 周期内负载跳上去，而不是缓慢变化。
        now_loads = {n: abs(int(v)) & 0x3FF for n, v in loads.items()}
        # 只要"在动"或者"负载已经很高"都检测。后者是夹住物体/顶住时的情况：
        # 指令层面已经停了，舵机却还在持续出力。
        high_load = any(v > ARM_LOAD_STOP for v in now_loads.values())
        if moving or high_load:
            for name, value in now_loads.items():
                prev = self._prev_loads.get(name)
                if prev is None:
                    continue
                jump = value - prev
                if jump < ARM_COLLISION_JUMP:
                    continue
                joint = self.joints.get(name)
                label = pretty(name) if joint is not None else name
                self._cancel_arm_locked(stop=True)
                self.arm_last_error = (f"疑似碰撞：{label} 负载突增 {prev} → {value}"
                                       f"（+{jump}），已停机")
                self.log(self.arm_last_error, "error")
                break

        # 绝对过载硬停：不管走哪条指令路径，负载超过 ARM_LOAD_STOP 就立刻
        # 把目标钉在当前位置。实测夹瓶子时负载冲到 920（满量程 90%），
        # 而原来的 400 阈值只拦 arm.* 指令，关节面板根本不看它。
        if high_load:
            worst = max(now_loads.items(), key=lambda kv: kv[1])
            self._set_all_targets_to_raw()
            self.arm_safety_stop = (f"负载超限停机：{pretty(worst[0])} "
                                    f"{worst[1]} > {ARM_LOAD_STOP}")
            self.log(self.arm_safety_stop + "（目标已钉在当前位置）", "error")

        # 顶在限位上的提醒：负载高但**平稳**（不是碰撞），常见于姿态贴着
        # 机械挡块。只提醒一次，不拦动作。
        for name, value in now_loads.items():
            joint = self.joints.get(name)
            if joint is None or joint.group == "base":
                continue
            pct = joint.pct
            near_limit = pct < 2.0 or pct > 98.0
            if near_limit and value > ARM_LIMIT_LOAD:
                last = self._limit_warned.get(name, 0.0)
                if now - last > 60.0:
                    self._limit_warned[name] = now
                    self.log(f"{pretty(name)} 在限位附近（{pct:.1f}%）持续受力 {value}，"
                             f"建议往行程内侧回收 2%", "warn")
            elif name in self._limit_warned and not near_limit:
                self._limit_warned.pop(name, None)

        self._prev_loads = now_loads
        over_temp_hit: tuple[str, int] | None = None
        for name, value in arm_temps.items():
            temp_c = int(value)
            if temp_c > ARM_TEMP_STOP_C:
                streak = self._temp_over_streak.get(name, 0) + 1
                self._temp_over_streak[name] = streak
                if streak >= ARM_TEMP_CONSECUTIVE and over_temp_hit is None:
                    over_temp_hit = (name, temp_c)
                elif streak == 1:
                    self.log(
                        f"温度预警（1/{ARM_TEMP_CONSECUTIVE}，排除单帧总线毛刺）："
                        f"{pretty(name)} {temp_c}°C > {ARM_TEMP_STOP_C:.0f}°C",
                        "warn",
                    )
            else:
                self._temp_over_streak[name] = 0
        if self.arm_safety_stop is None and over_temp_hit is not None:
            name, temp_c = over_temp_hit
            self.arm_safety_stop = (
                f"温度超限: {name} {temp_c}°C > {ARM_TEMP_STOP_C:.0f}°C")
        if self.arm_safety_stop is None or self.arm_safety_stop.startswith(("负载超限", "温度超限")):
            # Clear a latched overload once the bus reports a healthy reading.
            if arm_loads and arm_temps and \
                    all((abs(int(v)) & 0x3FF) <= ARM_LOAD_STOP for v in arm_loads.values()) and \
                    all(int(v) <= ARM_TEMP_STOP_C for v in arm_temps.values()):
                self.arm_safety_stop = None

    def _refresh_locked(self) -> None:
        if self.robot is None:
            return
        try:
            raw = self._read_raw()
            self._raw.update(raw)
            for name, val in raw.items():
                if name in self.joints:
                    self.joints[name].raw = int(val)
            self._poll_arm_health_locked()
            wheel_raw = self.robot.bus2.sync_read(
                "Present_Velocity", self.robot.base_motors, normalize=False, num_retry=1
            )
            body = self.robot._wheel_raw_to_body(
                wheel_raw["base_left_wheel"], wheel_raw["base_back_wheel"], wheel_raw["base_right_wheel"]
            )
            self.base_feedback = {
                "x": round(float(body["x.vel"]), 3),
                "y": round(float(body["y.vel"]), 3),
                "theta": round(float(body["theta.vel"]), 1),
            }
            self.error = None
        except Exception as exc:
            self.error = f"{type(exc).__name__}: {exc}"
            self.log(self.error, "error")

    def _write_goal(self, bus_key: str, goals: dict[str, int]) -> None:
        bus = self.robot.bus1 if bus_key == "bus1" else self.robot.bus2
        changed = {n: g for n, g in goals.items() if self._last_goal_written.get(n) != g}
        if not changed:
            return
        bus.sync_write("Goal_Position", changed, normalize=False, num_retry=0)
        self._last_goal_written.update(changed)

    def _tick_locked(self) -> None:
        if self.robot is None or not self.connected:
            return
        if not self.torque:
            # 松力矩期间持续把目标/浮点累加器钉在当前真实位置，避免上力矩瞬间回弹跳动
            self._set_all_targets_to_raw()
            return
        # joints: slew-limited goal tracking
        for bus_key, goals in self._apply_slew().items():
            try:
                self._write_goal(bus_key, goals)
            except Exception as exc:
                self.error = f"write failed: {exc}"
                self.log(self.error, "error")
                return
            # 写成功了才记账；写失败时不动 sent，下个 tick 会重发同一批目标
            for name, raw in goals.items():
                joint = self.joints.get(name)
                if joint is not None:
                    joint.sent = raw
        # base: body velocities -> raw wheel speeds
        try:
            raw = self.robot._body_to_wheel_raw(*self.base_cmd)
            self.robot.bus2.sync_write("Goal_Velocity", raw, normalize=False, num_retry=0)
        except Exception as exc:
            self.error = f"base write failed: {exc}"
            self.log(self.error, "error")

    def _torque_write_per_motor(self, bus, names: list[str], enable: bool) -> list[str]:
        """逐个关节写力矩开关，带重试；返回最终失败的关节名。

        lerobot 的 disable_torque() 会尽量逐个关但失败的不保证关掉，
        而本机串口偶发失败（build_log 记录 20–30%），一次性调用经常
        出现"部分关节还锁着"。逐关节重试可以把绝大部分瞬态错误吃掉。
        """
        failed: list[str] = []
        for name in names:
            ok = False
            for attempt in range(3):
                try:
                    if enable:
                        bus.enable_torque(name, num_retry=1)
                    else:
                        bus.disable_torque(name, num_retry=1)
                    ok = True
                    break
                except Exception:
                    if attempt < 2:
                        time.sleep(0.03)
            if not ok:
                failed.append(name)
        return failed

    def _bus_motors(self) -> tuple[list[str], list[str]]:
        bus1 = [n for n in self.joints if n.startswith(("left_arm_", "head_"))]
        bus2 = [n for n in self.joints if n.startswith(("right_arm_", "base_"))]
        return bus1, bus2

    def release_torque(self) -> None:
        with self.lock:
            if self.robot is None:
                return
            try:
                self.robot.stop_base()
            except Exception as exc:
                self.log(f"stop_base failed: {exc}", "error")
            bus1, bus2 = self._bus_motors()
            failed = (self._torque_write_per_motor(self.robot.bus1, bus1, False)
                      + self._torque_write_per_motor(self.robot.bus2, bus2, False))
            self.torque_warn = failed
            if failed:
                self.log("力矩释放部分失败：" + "、".join(failed)
                         + "（这些关节可能还锁着，再点一次可重试）", "error")
            else:
                self.log("力矩已全部释放（手臂会下垂，注意支撑）", "warn")
            self.torque = False
            self._set_all_targets_to_raw()

    def enable_torque(self) -> None:
        with self.lock:
            if self.robot is None:
                return
            bus1, bus2 = self._bus_motors()
            # 上力矩前必须先读回当前位置、把 Goal_Position 与力矩上限写到当前姿态，
            # 否则 Feetech 舵机使能瞬间会以全速猛冲向松力矩前的旧 Goal_Position。
            self._refresh_locked()
            self._set_all_targets_to_raw()
            self._last_goal_written.clear()
            for bus_key, names in (("bus1", bus1), ("bus2", bus2)):
                cur = {n: int(self.joints[n].raw) for n in names if n in self.joints}
                if cur:
                    try:
                        self._write_goal(bus_key, cur)
                        for n, r in cur.items():
                            self.joints[n].sent = r
                    except Exception as exc:
                        self.log(f"上力矩前同步目标位置失败({bus_key}): {exc}", "warn")
            # SRAM 寄存器，掉电恢复默认，每次使能前先写限力矩
            self._apply_torque_limits_locked()
            failed = (self._torque_write_per_motor(self.robot.bus1, bus1, True)
                      + self._torque_write_per_motor(self.robot.bus2, bus2, True))
            self.torque_warn = failed
            self._refresh_locked()
            self._set_all_targets_to_raw()
            if failed:
                self.log("上力矩部分失败：" + "、".join(failed)
                         + "（这些关节可能还是松的，再点一次可重试）", "error")
            else:
                self.log("力矩已全部上电，保持当前姿态")
            self.torque = True
            self.estop = False

    def state(self) -> dict[str, Any]:
        state = super().state()
        state["base_feedback"] = getattr(self, "base_feedback", {"x": 0.0, "y": 0.0, "theta": 0.0})
        return state


# ---------------------------------------------------------------------------
# demo robot
# ---------------------------------------------------------------------------
DEMO_LAYOUT = {
    "left": [
        ("left_arm_shoulder_pan", (600, 3280)),
        ("left_arm_shoulder_lift", (300, 2700)),
        ("left_arm_elbow_flex", (100, 2320)),
        ("left_arm_wrist_flex", (45, 2380)),
        ("left_arm_wrist_roll", (60, 3800)),
        ("left_arm_gripper", (25, 1486)),
    ],
    "right": [
        ("right_arm_shoulder_pan", (600, 3345)),
        ("right_arm_shoulder_lift", (300, 2647)),
        ("right_arm_elbow_flex", (150, 2385)),
        ("right_arm_wrist_flex", (100, 2527)),
        ("right_arm_wrist_roll", (60, 3900)),
        ("right_arm_gripper", (12, 1487)),
    ],
    "head": [
        ("head_motor_1", (209, 3069)),
        ("head_motor_2", (400, 2820)),
    ],
}
DEMO_BASE = ["base_left_wheel", "base_back_wheel", "base_right_wheel"]


class DemoBackend(BaseBackend):
    mode = "demo"

    def __init__(self) -> None:
        super().__init__()
        self.groups = []
        for group, pairs in DEMO_LAYOUT.items():
            names = []
            for name, (lo, hi) in pairs:
                self.joints[name] = Joint(name=name, group=group, lo=lo, hi=hi,
                                          raw=(lo + hi) // 2, target=(lo + hi) // 2,
                                          goal=(lo + hi) // 2)
                names.append(name)
            self.groups.append((group, names))
        self.base_names = DEMO_BASE
        self.base_feedback = {"x": 0.0, "y": 0.0, "theta": 0.0}
        self.connected = True
        self.torque = True
        self._apply_demo_home()
        self.t0 = time.monotonic()
        self.log("demo mode: no hardware, joints move on their own")

    def _apply_demo_home(self) -> None:
        """Start the simulated arm at the same home pose arm.reset uses."""
        pcts = {short: 50.0 for short in ARM_JOINTS}
        try:
            pose = forward_kinematics(pcts, self.gripper_max_mm)
            result = inverse_kinematics(
                pcts, (ARM_HOME_EE[0] - pose.x, ARM_HOME_EE[1] - pose.y,
                       ARM_HOME_EE[2] - pose.z))
        except Exception:  # noqa: BLE001 - demo must never fail to start
            return
        if not result.reachable:
            return
        for short, pct in result.target_pct.items():
            joint = self.joints.get(self.arm_prefix + short)
            if joint is None:
                continue
            raw = joint.pct_to_raw(pct)
            joint.raw = raw
            joint.target = raw
            joint.goal = raw
            joint.goal_f = float(raw)

    def connect(self, **kwargs) -> None:
        self.connected = True

    def disconnect(self) -> None:
        with self.lock:
            self.connected = False
            self.base_cmd = (0.0, 0.0, 0.0)
            self._cancel_arm_locked(stop=True)

    def _tick_locked(self) -> None:
        for joint in self.joints.values():
            span = max(1, joint.hi - joint.lo)
            step = span * 0.03
            delta = joint.target - joint.raw
            if abs(delta) <= step:
                joint.raw = joint.target
            else:
                joint.raw += int(np.sign(delta) * step)
            # The demo has no separate goal/actual: the simulated raw position
            # is both.  Keeping goal in sync lets the arm watchdog use the same
            # "at target" test as the real backend.
            joint.goal = joint.raw
            joint.goal_f = float(joint.raw)
        self.base_feedback = {
            "x": round(self.base_cmd[0], 3),
            "y": round(self.base_cmd[1], 3),
            "theta": round(self.base_cmd[2], 1),
        }

    def _refresh_locked(self) -> None:
        pass

    def release_torque(self) -> None:
        with self.lock:
            self.torque = False
            self.log("demo: torque released")

    def enable_torque(self) -> None:
        with self.lock:
            self.torque = True
            self.estop = False
            self.log("demo: torque enabled")

    def state(self) -> dict[str, Any]:
        state = super().state()
        state["base_feedback"] = self.base_feedback
        return state


# ---------------------------------------------------------------------------
# cameras
# ---------------------------------------------------------------------------
_INVENTORY_CACHE: dict[str, Any] = {"t": 0.0, "data": []}


def camera_inventory(max_age: float = 2.0) -> list[dict[str, Any]]:
    """Names + OpenCV indices for AVFoundation cameras (macOS).

    OpenCV's AVFoundation backend enumerates cameras in the **opposite order**
    from ``AVCaptureDevice.devicesWithMediaType``, so the OpenCV index is
    ``n - 1 - pos``.  Verified empirically: ``ffmpeg -list_devices`` lists the
    C920 last while ``cv2.VideoCapture(0)`` shows the C920.

    The order can change when cameras are replugged, so callers that are about
    to open a camera must re-check this inventory instead of caching it for a
    long time (the capture loop does exactly that).

    ``AVCaptureDeviceTypeBuiltInWideAngleCamera`` (and the MacBook/Desk
    View/FaceTime names) are marked ``builtin`` so no code path can use them.

    Results are cached for a couple of seconds because the capture loop and the
    watchdog both ask for it.
    """
    now = time.monotonic()
    if _INVENTORY_CACHE["data"] and now - _INVENTORY_CACHE["t"] < max_age:
        return list(_INVENTORY_CACHE["data"])
    try:
        import objc  # type: ignore

        objc.loadBundle("AVFoundation", globals(),
                        bundle_path="/System/Library/Frameworks/AVFoundation.framework")
        devices = AVCaptureDevice.devicesWithMediaType_("vide")  # noqa: F821
        n = len(devices)
        out = []
        for pos, dev in enumerate(devices):
            name = str(dev.localizedName())
            try:
                dtype = str(dev.deviceType())
            except Exception:
                dtype = ""
            builtin = (
                "BuiltIn" in dtype
                or any(k in name for k in ("MacBook", "Desk View", "FaceTime"))
            )
            out.append({"index": n - 1 - pos, "name": name, "builtin": builtin})
        _INVENTORY_CACHE.update(t=now, data=out)
        return list(out)
    except Exception:
        return []


def builtin_camera_indices(max_age: float = 2.0) -> set[int]:
    """Indices that must never be shown on the monitor page."""
    return {int(c["index"]) for c in camera_inventory(max_age) if c.get("builtin")}


class CameraManager:
    """Three independent UVC camera readers with MJPEG snapshots."""

    def __init__(self, config: dict[str, int | str] | None = None, demo: bool = False) -> None:
        self.lock = threading.RLock()
        # Config values are camera *names* ("HD Pro Webcam C920"), not indices:
        # macOS reshuffles OpenCV indices when cameras are replugged, so an
        # index stored now may point at the built-in Mac camera later.
        self.config: dict[str, str | None] = {"head": None, "left": None, "right": None}
        self.auto_mode = config is None
        self._active_index: dict[str, int | None] = {k: None for k in self.config}
        self._active_uid: dict[str, str | None] = {k: None for k in self.config}
        self._avf_captures: dict[str, Any] = {}
        if config:
            by_index = {}
            for cam in camera_inventory(max_age=0.0):
                if not cam.get("builtin"):
                    by_index[int(cam["index"])] = str(cam["name"])
            for key, value in config.items():
                if isinstance(value, int):
                    self.config[key] = by_index.get(value)
                elif value:
                    self.config[key] = str(value)
        self.demo = demo
        self.frames: dict[str, bytes | None] = {k: None for k in self.config}
        self.info: dict[str, dict[str, Any]] = {
            k: {"status": "stopped", "fps": 0.0, "width": 0, "height": 0, "error": None}
            for k in self.config
        }
        self._threads: dict[str, threading.Thread] = {}
        self._stop = threading.Event()
        self._captures: dict[str, Any] = {}
        self._counters: dict[str, int] = {k: 0 for k in self.config}
        self._last_t: dict[str, float] = {k: 0.0 for k in self.config}
        self._last_count: dict[str, int] = {k: 0 for k in self.config}
        self._watchdog: threading.Thread | None = None
        self.detected: list[int] = []
        if self.auto_mode and not demo:
            self.auto_assign()

    # -- discovery -------------------------------------------------------
    def auto_assign(self) -> bool:
        """Bind channels to external camera *names*; the Mac built-in is never used."""
        inv = camera_inventory(max_age=0.0)
        external = [c for c in inv if not c.get("builtin")]
        with self.lock:
            names = [str(c["name"]) for c in external]
            head = None
            if len(names) >= 3:
                for n in names:
                    if any(k in n.lower() for k in ("c920", "pro webcam", "logitech")):
                        head = n
                        break
                if head is None:
                    uniq = [n for n in names if names.count(n) == 1]
                    head = uniq[0] if uniq else None
            wrists = list(names)
            if head is not None and head in wrists:
                wrists.remove(head)
            if not names:
                new = {"head": None, "left": None, "right": None}
            elif len(names) == 1:
                new = {"head": None, "left": names[0], "right": None}
            elif len(names) == 2:
                new = {"head": None, "left": names[0], "right": names[1]}
            else:
                new = {"head": head, "left": wrists[0], "right": wrists[1]}
            changed = new != self.config
            if changed:
                self.config.update(new)
                for name in self.config:
                    self.frames[name] = None
                    self.info[name] = {"status": "binding", "fps": 0.0,
                                       "width": 0, "height": 0, "error": None}
            self.detected = [int(c["index"]) for c in external]
            return changed

    def resolve_index(self, name: str, taken: set[int] | None = None) -> int | None:
        """Map a camera *name* to the OpenCV index that carries it right now.

        The inventory is always re-read (no cache): replugging cameras shuffles
        OpenCV indices, and a stale mapping is exactly what used to put the
        built-in Mac camera on the page.  Built-in devices are never returned.
        """
        taken = taken or set()
        for cam in camera_inventory(max_age=0.0):
            if cam.get("builtin"):
                continue
            if str(cam.get("name")) != name:
                continue
            index = int(cam["index"])
            if index in taken:
                continue
            return index
        return None

    # -- lifecycle -------------------------------------------------------
    def start(self) -> None:
        self._stop.clear()
        for name in self.config:
            if name in self._threads and self._threads[name].is_alive():
                continue
            target = self._demo_loop if self.demo else self._capture_loop
            thread = threading.Thread(target=target, args=(name,), daemon=True)
            thread.start()
            self._threads[name] = thread
        if self._watchdog is None or not self._watchdog.is_alive():
            self._watchdog = threading.Thread(target=self._watchdog_loop, daemon=True)
            self._watchdog.start()

    def stop(self) -> None:
        self._stop.set()
        for name, cap in list(self._captures.items()):
            try:
                cap.release()
            except Exception:
                pass
        self._captures.clear()
        for cap in list(self._avf_captures.values()):
            try:
                cap.stop()
            except Exception:
                pass
        self._avf_captures.clear()

    def reconfigure(self, config: dict[str, str]) -> None:
        """Bind channels to camera names chosen in the UI."""
        self.auto_mode = False
        self.stop()
        inv = camera_inventory(max_age=0.0)
        builtin_names = {str(c["name"]) for c in inv if c.get("builtin")}
        by_index = {int(c["index"]): str(c["name"]) for c in inv}
        with self.lock:
            for name, value in config.items():
                if name not in self.config:
                    continue
                device = str(value or "").strip()
                if not device:
                    self.config[name] = None
                    self._active_index[name] = None
                    self._active_uid[name] = None
                    continue
                # tolerate the old numeric protocol: 3 -> that device's name
                if device.lstrip("-").isdigit():
                    device = by_index.get(int(device), "")
                    if not device:
                        self.log(f"{name}: index {value} not found, ignored", "warn")
                        continue
                if device in builtin_names:
                    # Never let the Mac built-in camera into the monitor page.
                    self.log(f"{name}: '{device}' is the built-in camera, refused", "warn")
                    continue
                self.config[name] = device
            for name in self.config:
                self.frames[name] = None
                self.info[name] = {"status": "connecting", "fps": 0.0,
                                   "width": 0, "height": 0, "error": None}
        self.start()

    # -- accessors -------------------------------------------------------
    def frame(self, name: str) -> bytes | None:
        with self.lock:
            return self.frames.get(name)

    def status(self) -> dict[str, dict[str, Any]]:
        with self.lock:
            return {name: dict(info) for name, info in self.info.items()}

    # -- loops -----------------------------------------------------------
    def _store(self, name: str, frame) -> None:
        import cv2
        ok, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 78])
        if not ok:
            return
        now = time.monotonic()
        with self.lock:
            self.frames[name] = buf.tobytes()
            self.info[name].update(status="live", error=None,
                                   width=int(frame.shape[1]), height=int(frame.shape[0]))
            self._counters[name] += 1
            if self._last_t[name] == 0.0:
                self._last_t[name] = now
                self._last_count[name] = self._counters[name]
            elif now - self._last_t[name] >= 1.0:
                self.info[name]["fps"] = round(
                    (self._counters[name] - self._last_count[name]) / (now - self._last_t[name]), 1)
                self._last_t[name] = now
                self._last_count[name] = self._counters[name]

    def _avf_devices(self) -> list[dict[str, Any]]:
        return [d for d in avf_capture.list_devices() if not d.get("builtin")]

    def _capture_loop(self, name: str) -> None:
        if avf_capture.available():
            return self._avf_capture_loop(name)
        return self._cv2_capture_loop(name)

    def _avf_capture_loop(self, name: str) -> None:
        """Open the camera by device identity (UID), never by an index.

        The Mac built-in camera is filtered out of ``_avf_devices`` and a device
        already streaming on another channel is excluded by UID, so two
        channels can never show the same camera.
        """
        while not self._stop.is_set():
            dev_name = self.config.get(name)
            if not dev_name:
                with self.lock:
                    self.info[name].update(status="disabled", error=None)
                    self._active_uid[name] = None
                self._stop.wait(2.0)
                continue
            # Pick *and reserve* the device UID under one lock: two channels
            # that share the name "HD Camera" must never grab the same camera.
            with self.lock:
                used = {uid for other, uid in self._active_uid.items()
                        if other != name and uid}
                entry = next((d for d in self._avf_devices()
                              if d["name"] == dev_name and d["uid"] not in used), None)
                if entry is not None:
                    self._active_uid[name] = entry["uid"]
            if entry is None:
                with self.lock:
                    self.info[name].update(status="not found",
                                           error=f"camera '{dev_name}' not connected")
                self._stop.wait(2.0)
                continue
            capture = avf_capture.Capture(entry["uid"], lambda arr, n=name: self._store(n, arr))
            try:
                capture.start()
            except Exception as exc:  # noqa: BLE001 - retry, keep the loop alive
                with self.lock:
                    self.info[name].update(status="not found", error=str(exc))
                    if self._active_uid.get(name) == entry["uid"]:
                        self._active_uid[name] = None
                self._stop.wait(2.0)
                continue
            with self.lock:
                self._active_index[name] = None
                self.info[name].update(status="live", error=None)
            self._avf_captures[name] = capture
            self.log(f"camera {name}: {dev_name} ({entry['uid']})", "info")
            while not self._stop.is_set():
                if self.config.get(name) != dev_name:
                    break
                self._stop.wait(0.2)
                # a camera that stops delivering frames was unplugged
                if capture.frames and time.monotonic() - capture.last_frame_at > 3.0:
                    break
            capture.stop()
            self._avf_captures.pop(name, None)
            with self.lock:
                if self.config.get(name) == dev_name:
                    self.info[name].update(status="not found", error="camera stopped")
                    self._active_uid[name] = None

    def _cv2_capture_loop(self, name: str) -> None:
        import cv2
        while not self._stop.is_set():
            dev_name = self.config.get(name)
            if not dev_name:
                with self.lock:
                    self.info[name].update(status="disabled", error=None)
                    self._active_index[name] = None
                self._stop.wait(2.0)
                continue
            # Resolve *and reserve* under the same lock: two channels that share
            # a device name ("HD Camera") must never both grab the same camera.
            #
            # 设备路径（/dev/v4l/by-path/...）不需要解析：它本身就绑定了物理端口，
            # 而两个同型号的腕部相机连 by-id 都会撞车（没有唯一序列号）。
            path_mode = _is_device_path(dev_name)
            with self.lock:
                if path_mode:
                    index = str(dev_name).strip()
                    self._active_index[name] = index
                else:
                    taken = {idx for other, idx in self._active_index.items()
                             if other != name and idx is not None}
                    index = self.resolve_index(str(dev_name), taken)
                    if index is not None:
                        self._active_index[name] = index
            if index is None:
                with self.lock:
                    self.info[name].update(status="not found",
                                           error=f"camera '{dev_name}' not connected")
                    self._active_index[name] = None
                self._stop.wait(2.0)
                continue
            if not path_mode and int(index) in builtin_camera_indices(max_age=0.2):
                with self.lock:
                    self.info[name].update(status="blocked",
                                           error="built-in camera refused")
                    self._active_index[name] = None
                self._stop.wait(2.0)
                continue
            with self.lock:
                self._active_index[name] = index if path_mode else int(index)
            try:
                # 三路相机各自开 OpenCV 内部线程会互相抢 CPU，进而拖延
                # 30Hz 的控制循环（表现为关节抖动）。这里限制为单线程解码。
                cv2.setNumThreads(1)
            except Exception:
                pass
            cap = _open_capture(_capture_target(index))
            if not cap.isOpened():
                with self.lock:
                    self.info[name].update(status="not found", error="cannot open index")
                cap.release()
                self._stop.wait(2.0)
                continue
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
            cap.set(cv2.CAP_PROP_FPS, 20)
            self._captures[name] = cap
            with self.lock:
                self.info[name].update(status="live", error=None)
            while not self._stop.is_set():
                ok, frame = cap.read()
                if not ok or frame is None:
                    with self.lock:
                        self.info[name].update(status="error", error="frame read failed")
                    break
                self._store(name, frame)
            cap.release()
            self._captures.pop(name, None)
            self._stop.wait(1.0)

    def _watchdog_loop(self) -> None:
        """Every 3 s, if a camera is down, rescan and auto-remap its index.

        Camera indices on macOS are not stable across replug/reboot; the old
        capture thread keeps retrying the stale index forever.  This watcher
        only scans when something is not live, skips indices used by live
        cameras, and moves a failed camera to the first free working index.
        """
        while not self._stop.is_set():
            self._stop.wait(3.0)
            if self._stop.is_set():
                break
            with self.lock:
                bad = [n for n in self.config if self.info[n].get("status") != "live"]
                used = {self.config[n] for n in self.config
                        if self.info[n].get("status") == "live"}
            if not bad:
                continue
            if self.auto_mode:
                # A channel is missing: re-enumerate (hot-plug) and re-assign.
                # auto_assign() only ever picks non-built-in cameras, and the
                # capture loop refuses a built-in index even if one slips in.
                try:
                    self.auto_assign()
                except Exception as exc:  # noqa: BLE001 - keep the loop alive
                    with self.lock:
                        for name in bad:
                            self.info[name]["error"] = f"rescan failed: {exc}"
                continue
            # Manual mapping: the capture loop re-resolves the device name on
            # every retry, so just record which names are currently visible.
            try:
                inv = camera_inventory(max_age=0.0)
            except Exception as exc:  # noqa: BLE001 - keep the loop alive
                with self.lock:
                    for name in bad:
                        self.info[name]["error"] = f"scan failed: {exc}"
                continue
            with self.lock:
                self.detected = [int(c["index"]) for c in inv if not c.get("builtin")]
                for name in bad:
                    dev = self.config.get(name)
                    if dev and not any(c["name"] == dev and not c.get("builtin") for c in inv):
                        self.info[name]["error"] = f"camera '{dev}' not connected"

    def _demo_loop(self, name: str) -> None:
        import cv2
        t0 = time.monotonic()
        colors = {"head": (40, 120, 200), "left": (60, 170, 90), "right": (180, 90, 60)}
        while not self._stop.is_set():
            import numpy as np
            w, h = 640, 480
            frame = np.zeros((h, w, 3), dtype=np.uint8)
            base = colors.get(name, (90, 90, 90))
            frame[:, :] = base
            t = time.monotonic() - t0
            cx = int(w / 2 + 120 * np.sin(t * 0.7))
            cy = int(h / 2 + 80 * np.cos(t * 0.9))
            cv2.circle(frame, (cx, cy), 60, (255, 255, 255), -1)
            cv2.putText(frame, f"DEMO {name.upper()}", (20, 45),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.2, (255, 255, 255), 3)
            cv2.putText(frame, time.strftime("%H:%M:%S"), (20, h - 20),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
            self._store(name, frame)
            self._stop.wait(1.0 / 15.0)


# ---------------------------------------------------------------------------
# discovery helpers
# ---------------------------------------------------------------------------
def _looks_like_robot_port(device: str) -> bool:
    """True for USB-serial adapters (the two servo boards), not Bluetooth/debug."""
    if device.startswith("/dev/cu.usbmodem"):
        return True
    return device.startswith("/dev/ttyACM") or device.startswith("/dev/ttyUSB")


def list_serial_ports() -> list[dict[str, str]]:
    out = []
    seen = set()
    # udev 稳定符号链接优先（Linux 上的 /dev/xlerobot_a / _b）。
    # 用它们而不是 /dev/ttyACM*：后者会随插拔/重启重排，
    # 两块一模一样的板子很容易对调。
    for link in sorted(glob.glob("/dev/xlerobot*")):
        try:
            target = os.path.realpath(link)
        except OSError:
            continue
        if not _looks_like_robot_port(target):
            continue
        seen.add(link)
        seen.add(target)
        out.append({"device": link,
                    "description": f"udev 稳定链接 → {os.path.basename(target)}"})
    try:
        from serial.tools import list_ports
        for p in list_ports.comports():
            if not _looks_like_robot_port(p.device) or p.device in seen:
                continue
            seen.add(p.device)
            out.append({"device": p.device, "description": p.description or ""})
    except Exception:
        pass
    if not out:
        for dev in sorted(glob.glob("/dev/cu.usbmodem*") + glob.glob("/dev/ttyACM*")
                          + glob.glob("/dev/ttyUSB*")):
            if dev not in seen:
                seen.add(dev)
                out.append({"device": dev, "description": ""})
    return out


def _is_device_path(value) -> bool:
    """True for /dev/... 形式的设备路径（区别于名字和 OpenCV 索引）。"""
    text = str(value).strip()
    return text.startswith("/dev/")


def _capture_target(value):
    """相机标识：纯数字当作 OpenCV 索引，其余当作设备路径。

    Linux 上 /dev/videoN 的编号会随插拔重排，而两个同型号的腕部相机连
    by-id 都会撞车（没有唯一序列号）。用 /dev/v4l/by-path/... 按物理端口
    绑定才是稳定的，所以这里必须允许传路径。
    """
    if isinstance(value, int):
        return value
    text = str(value).strip()
    return int(text) if text.isdigit() else text


def _open_capture(index):
    """Open a UVC camera; AVFoundation is more reliable on macOS than default."""
    import cv2
    if isinstance(index, str):
        # 设备路径：直接交给 V4L2 后端
        return cv2.VideoCapture(index)
    if sys.platform == "darwin":
        cap = cv2.VideoCapture(index, cv2.CAP_AVFOUNDATION)
        if cap.isOpened():
            return cap
        cap.release()
    return cv2.VideoCapture(index)


def scan_cameras(max_index: int = 6, exclude: set[int] | None = None) -> list[dict[str, Any]]:
    import cv2
    exclude = exclude or set()
    # Never expose the Mac built-in camera to the dashboard/scan UI.
    builtin = {c["index"] for c in camera_inventory() if c.get("builtin")}
    found = []
    for index in range(max_index):
        if index in exclude or index in builtin:
            continue
        capture = _open_capture(index)
        try:
            if capture.isOpened():
                ok, frame = capture.read()
                if ok and frame is not None:
                    found.append({"index": index, "width": int(frame.shape[1]),
                                  "height": int(frame.shape[0])})
        finally:
            capture.release()
    return found
