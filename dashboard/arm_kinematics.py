"""Small, hardware-free FK/IK model for the XLeRobot SO-101 arm.

The dashboard talks in **percent of calibrated joint travel** (0..100), while
the arm geometry is naturally expressed in radians.  This module is the only
place where those two worlds meet.  It has no imports from the serial / LeRobot
layers, so it can be unit-tested and used by the demo backend.

Frame (contract ``ARM_COMMANDS.md`` section 3)
---------------------------------------------
``+x`` is the robot's forward direction, ``+y`` its left side, ``+z`` up.
The URDF's chassis frame has the robot facing ``-x`` (see ``tools/arm_lang.py``);
the contract frame is therefore the URDF frame rotated 180 degrees about z::

    x_base = -x_urdf
    y_base = -y_urdf
    z_base =  z_urdf

For the left arm the shoulder-pan axis is therefore at::

    fixed_Base (-0.09, -0.15, 0.4615)
      + Rotation_L (0, -0.0452, 0.0165)
      -> URDF (-0.09, -0.1952, 0.4780)
      -> base (+0.09, +0.1952, 0.4780)

Geometry (main lengths taken from ``simulation/xlerobot/xlerobot.urdf``):
``L1 = 0.11257`` (shoulder -> elbow), ``L2 = 0.13490`` (elbow -> wrist pitch)
and ``L3 = 0.06010`` (wrist pitch -> Fixed_Jaw origin, via the wrist roll
offset).  Small lateral joint offsets are ignored by this v1 planar model.

The arm is modelled as a pan joint plus a 2-link planar arm in the vertical
plane followed by a wrist-pitch/tool link.  The wrist roll does not move the
tool tip; it only rotates the gripper about the forearm axis.  ``wrist_flex``
is used to keep the tool direction (the direction from wrist pitch to the jaw)
at its current elevation while the shoulder/elbow move, so the gripper does
not tumble when the arm translates.  This is the same coupling used by the
teleop example (``wrist_flex = -shoulder_lift - elbow_flex``).

The pct -> angle spans below are **nominal** and deliberately centred so that
50 % is a useful pose: shoulder level, elbow bent 70 degrees, wrist
compensating -70 degrees (jaw horizontal).  They preserve the URDF travel
unless noted.  After measuring the real arm, replace ``JOINT_LIMITS_DEG`` with
the measured values; every function in this module takes the mapping from
these tables, so no other code has to change.

``ROLL_SIGN``: the URDF wrist-roll axis is parallel to the forearm and points
from the wrist towards the gripper.  A positive right-hand rotation about that
axis is seen as clockwise when looking from behind the robot towards the
gripper -- exactly the contract's positive-roll convention.  The left wrist
roll joint is mounted with the same sense (``axis xyz="0 -1 0"`` in a frame
that already turns the forearm), so ``ROLL_SIGN = +1``: increasing the wrist
roll pct increases the contract roll angle.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Mapping

# ---------------------------------------------------------------------------
# geometry
# ---------------------------------------------------------------------------
# URDF-derived link lengths (m).
L1 = 0.11257              # shoulder lift axis -> elbow axis
L2 = 0.13490              # elbow axis -> wrist pitch axis
L3 = 0.06010              # wrist pitch axis -> Fixed_Jaw origin

# Shoulder pan axis in the contract base frame (see module docstring).
# 肩部基准点 = **lift 轴**的位置，不是 pan 轴。
# 2026-12-12 对照 URDF 发现：pan 轴在 (0.09, 0.1952, 0.4780)，lift 轴在其上方
# (0.1206, 0.1952, 0.5805) —— 中间有 10cm 立架。旧值用的是 pan 轴，导致末端
# z 整体偏低 10cm，桌面高度约束会因此完全错位。
SHOULDER_BASE = (0.1206, 0.1952, 0.5805)

# 右臂肩部基准点是左臂关于 xz 平面的镜像。
SHOULDER_BASE_Y_RIGHT = -SHOULDER_BASE[1]

# 两条臂的 pan 转向是否相反。2026-12-12 实测：两条臂的 pan 百分比增大时，
# 俯视都是顺时针（手朝 -y 即机器人右侧走），方向一致 —— 所以不需要按侧别镜像。
ARM_MIRROR_PAN = False

# pan 的舵机方向相对本模型的名义方向是反的：模型里角度增大 -> 手朝 +y（左），
# 真机里百分比增大 -> 手朝 -y（右）。俯视实测（两条臂都顺时针）后修正。
# 这个符号同时作用于正解和逆解，所以"向左/向右"这类指令才能走对方向。
PAN_SIGN = -1.0

ARM_JOINTS = (
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_roll",
    "gripper",
)
IK_JOINTS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex")

# Nominal pct 0..100 -> joint angle mapping.  Values are degrees in the
# planar model (shoulder lift: 0 = horizontal forward, + = up).
JOINT_LIMITS_DEG: dict[str, tuple[float, float]] = {
    "shoulder_pan": (-120.0, 120.0),
    "shoulder_lift": (-110.0, 110.0),
    "elbow_flex": (0.0, 140.0),
    "wrist_flex": (-140.0, 0.0),
    "wrist_roll": (-180.0, 180.0),
}

ROLL_LIMIT_DEG = JOINT_LIMITS_DEG["wrist_roll"]
ROLL_SIGN = 1.0          # see module docstring
ROLL_SPAN_DEG = ROLL_LIMIT_DEG[1] - ROLL_LIMIT_DEG[0]

# Workspace radii for the two-link wrist point, derived from the elbow range.
_ELBOW_MIN = math.radians(JOINT_LIMITS_DEG["elbow_flex"][0])
_ELBOW_MAX = math.radians(JOINT_LIMITS_DEG["elbow_flex"][1])
REACH_MAX = L1 + L2
REACH_MIN = math.sqrt(L1 * L1 + L2 * L2 + 2.0 * L1 * L2 * math.cos(_ELBOW_MAX))

# Numerical / reporting tolerances.
EPS = 1e-9
REACHED_TOL_M = 1e-3


def clamp(value: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, value))


# ---------------------------------------------------------------------------
# pct <-> joint angle
# ---------------------------------------------------------------------------
def _lookup(pcts: Mapping[str, float], name: str) -> float | None:
    """Accept short names and the backend's ``left_arm_*`` names."""
    if name in pcts:
        return float(pcts[name])
    for prefix in ("left_arm_", "right_arm_"):
        if f"{prefix}{name}" in pcts:
            return float(pcts[f"{prefix}{name}"])
    return None


def joint_pct(pcts: Mapping[str, float], name: str, default: float = 50.0) -> float:
    value = _lookup(pcts, name)
    return default if value is None else clamp(value, 0.0, 100.0)


def pct_to_angle(name: str, pct: float) -> float:
    """Map a 0..100 joint percentage to a model angle in radians."""
    lo, hi = JOINT_LIMITS_DEG[name]
    return math.radians(lo + clamp(pct, 0.0, 100.0) / 100.0 * (hi - lo))


def angle_to_pct(name: str, angle: float) -> float:
    """Inverse of :func:`pct_to_angle`; always returns 0..100."""
    lo, hi = JOINT_LIMITS_DEG[name]
    if hi <= lo:
        return 50.0
    return clamp((math.degrees(angle) - lo) / (hi - lo) * 100.0, 0.0, 100.0)


# ---------------------------------------------------------------------------
# gripper / roll helpers
# ---------------------------------------------------------------------------
def gripper_width_to_pct(width_mm: float, max_mm: float) -> float:
    """Contract section 6: linear ``width_mm = max_mm * pct / 100``."""
    if max_mm <= 0:
        raise ValueError("gripper max width must be positive")
    return clamp(float(width_mm) / float(max_mm) * 100.0, 0.0, 100.0)


def gripper_pct_to_width(pct: float, max_mm: float) -> float:
    return clamp(pct, 0.0, 100.0) / 100.0 * float(max_mm)


def roll_deg_from_pct(pct: float) -> float:
    """Absolute roll angle in the contract sense, 0 at 50 % travel."""
    lo, hi = ROLL_LIMIT_DEG
    angle = lo + clamp(pct, 0.0, 100.0) / 100.0 * (hi - lo)
    return ROLL_SIGN * angle


def roll_delta_to_pct(delta_deg: float) -> float:
    """Map a contract roll delta (positive = clockwise from behind) to pct."""
    return ROLL_SIGN * float(delta_deg) / ROLL_SPAN_DEG * 100.0


# ---------------------------------------------------------------------------
# forward kinematics
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    z: float
    roll_deg: float = 0.0
    gripper_mm: float = 0.0
    angles_deg: dict[str, float] = field(default_factory=dict)

    @property
    def xyz(self) -> tuple[float, float, float]:
        return (self.x, self.y, self.z)

    def as_dict(self) -> dict[str, float]:
        return {"x": round(self.x, 5), "y": round(self.y, 5), "z": round(self.z, 5)}


def forward_kinematics(pcts: Mapping[str, float], gripper_max_mm: float = 70.0,
                       side: str = "left") -> Pose:
    """End-effector pose for six joint percentages (roll/gripper included).

    ``pcts`` may use short joint names or the backend's ``left_arm_*`` names.
    右臂只改肩部基准点的 y，以及（必要时）pan 的转向；其余几何完全相同，
    因为两条臂的连杆长度、关节顺序一致。
    """
    sby = SHOULDER_BASE_Y_RIGHT if side == "right" else SHOULDER_BASE[1]
    pan_sign = PAN_SIGN * (-1.0 if (side == "right" and ARM_MIRROR_PAN) else 1.0)
    pan = pan_sign * pct_to_angle("shoulder_pan", joint_pct(pcts, "shoulder_pan"))
    lift = pct_to_angle("shoulder_lift", joint_pct(pcts, "shoulder_lift"))
    elbow = pct_to_angle("elbow_flex", joint_pct(pcts, "elbow_flex"))
    wrist = pct_to_angle("wrist_flex", joint_pct(pcts, "wrist_flex"))
    roll = pct_to_angle("wrist_roll", joint_pct(pcts, "wrist_roll"))

    # Radial distance from the pan axis and height above the shoulder base.
    radial = (L1 * math.cos(lift)
              + L2 * math.cos(lift + elbow)
              + L3 * math.cos(lift + elbow + wrist))
    z = SHOULDER_BASE[2] + (L1 * math.sin(lift)
                            + L2 * math.sin(lift + elbow)
                            + L3 * math.sin(lift + elbow + wrist))
    x = SHOULDER_BASE[0] + radial * math.cos(pan)
    y = sby + radial * math.sin(pan)

    return Pose(
        x=x,
        y=y,
        z=z,
        roll_deg=roll_deg_from_pct(joint_pct(pcts, "wrist_roll")),
        gripper_mm=gripper_pct_to_width(joint_pct(pcts, "gripper"), gripper_max_mm),
        angles_deg={
            "shoulder_pan": math.degrees(pan),
            "shoulder_lift": math.degrees(lift),
            "elbow_flex": math.degrees(elbow),
            "wrist_flex": math.degrees(wrist),
            "wrist_roll": math.degrees(roll),
        },
    )


# ---------------------------------------------------------------------------
# inverse kinematics
# ---------------------------------------------------------------------------
@dataclass
class IKResult:
    """Result of a small base-frame delta command."""

    target_pct: dict[str, float]
    applied: tuple[float, float, float]
    target_ee: tuple[float, float, float]
    actual_ee: tuple[float, float, float]
    reachable: bool
    message: str
    clamped: tuple[str, ...] = ()

    @property
    def applied_norm(self) -> float:
        return math.hypot(*self.applied)


def _fmt_mm(value: float) -> str:
    return f"{value * 100.0:+.1f}cm"


def _tool_angle(pcts: Mapping[str, float]) -> float:
    return (pct_to_angle("shoulder_lift", joint_pct(pcts, "shoulder_lift"))
            + pct_to_angle("elbow_flex", joint_pct(pcts, "elbow_flex"))
            + pct_to_angle("wrist_flex", joint_pct(pcts, "wrist_flex")))


def link_points(pcts: Mapping[str, float], side: str = "left") -> dict[str, tuple[float, float, float]]:
    """各关节原点在 base 系下的位置（肩/肘/腕/末端）。

    与 forward_kinematics 用同一套几何，所以和已验证的平面模型自洽 ——
    自碰撞检测必须用被实测验证过的模型，不能用未验证的那套。
    """
    sby = SHOULDER_BASE_Y_RIGHT if side == "right" else SHOULDER_BASE[1]
    pan_sign = PAN_SIGN * (-1.0 if (side == "right" and ARM_MIRROR_PAN) else 1.0)
    pan = pan_sign * pct_to_angle("shoulder_pan", joint_pct(pcts, "shoulder_pan"))
    lift = pct_to_angle("shoulder_lift", joint_pct(pcts, "shoulder_lift"))
    elbow = pct_to_angle("elbow_flex", joint_pct(pcts, "elbow_flex"))
    wrist = pct_to_angle("wrist_flex", joint_pct(pcts, "wrist_flex"))
    sx, sz = SHOULDER_BASE[0], SHOULDER_BASE[2]

    def at(radial: float, height: float):
        return (sx + radial * math.cos(pan), sby + radial * math.sin(pan), height)

    r1, z1 = L1 * math.cos(lift), sz + L1 * math.sin(lift)
    r2, z2 = (r1 + L2 * math.cos(lift + elbow),
              z1 + L2 * math.sin(lift + elbow))
    r3, z3 = (r2 + L3 * math.cos(lift + elbow + wrist),
              z2 + L3 * math.sin(lift + elbow + wrist))
    return {
        "shoulder": (sx, sby, sz),
        "elbow": at(r1, z1),
        "wrist": at(r2, z2),
        "tcp": at(r3, z3),
    }


def inverse_kinematics(pcts: Mapping[str, float], delta: tuple[float, float, float],
                        side: str = "left") -> IKResult:
    """Solve a small base-frame translation for the four positioning joints.

    ``delta`` is relative to the current end-effector position (metres).  The
    current tool elevation is preserved using wrist flex.  When the requested
    point lies outside the arm's workspace (radial reach, pan travel, shoulder
    or wrist limits) the solution is projected onto the boundary; the returned
    ``applied`` is always the *actual* delta of the returned joint targets, not
    the requested one.
    """
    current = forward_kinematics(pcts, side=side)
    px = joint_pct(pcts, "shoulder_pan")
    target = (current.x + float(delta[0]),
              current.y + float(delta[1]),
              current.z + float(delta[2]))

    clamped: list[str] = []
    q_pan_lo = math.radians(JOINT_LIMITS_DEG["shoulder_pan"][0])
    q_pan_hi = math.radians(JOINT_LIMITS_DEG["shoulder_pan"][1])
    q_lift_lo = math.radians(JOINT_LIMITS_DEG["shoulder_lift"][0])
    q_lift_hi = math.radians(JOINT_LIMITS_DEG["shoulder_lift"][1])
    q_wrist_lo = math.radians(JOINT_LIMITS_DEG["wrist_flex"][0])
    q_wrist_hi = math.radians(JOINT_LIMITS_DEG["wrist_flex"][1])

    # -- pan: point the arm at the target, or to the nearest pan limit -------
    sby = SHOULDER_BASE_Y_RIGHT if side == "right" else SHOULDER_BASE[1]
    dx = target[0] - SHOULDER_BASE[0]
    dy = target[1] - sby
    horizontal = math.hypot(dx, dy)
    if horizontal > EPS:
        pan_raw = math.atan2(dy, dx)
    else:
        pan_raw = PAN_SIGN * pct_to_angle("shoulder_pan", px)
    pan = clamp(pan_raw, q_pan_lo, q_pan_hi)
    if abs(pan - pan_raw) > 1e-6:
        clamped.append("pan")

    # Project the target onto the vertical plane selected by the (possibly
    # clamped) pan angle.  Negative projections are behind that plane.
    radial_target = dx * math.cos(pan) + dy * math.sin(pan)
    if radial_target < 0.0:
        radial_target = 0.0
        if "pan" not in clamped:
            clamped.append("pan")

    # -- preserve the current tool elevation --------------------------------
    psi = _tool_angle(pcts)

    # Wrist point = tool point minus the tool link along its current elevation.
    r_wrist = radial_target - L3 * math.cos(psi)
    h_wrist = target[2] - SHOULDER_BASE[2] - L3 * math.sin(psi)
    if r_wrist < 0.0:
        # Keeping the tool pointing away while the wrist crosses the pan axis
        # is not representable; put the wrist on the axis.
        r_wrist = 0.0
        clamped.append("tool")

    distance = math.hypot(r_wrist, h_wrist)
    if distance > REACH_MAX:
        scale = REACH_MAX / distance
        r_wrist *= scale
        h_wrist *= scale
        distance = REACH_MAX
        clamped.append("reach")
    elif distance < REACH_MIN:
        if distance > EPS:
            scale = REACH_MIN / distance
            r_wrist *= scale
            h_wrist *= scale
        else:
            r_wrist, h_wrist = REACH_MIN, 0.0
        distance = REACH_MIN
        clamped.append("reach")

    # -- 2-link IK in the selected vertical plane ---------------------------
    cos_elbow = (distance * distance - L1 * L1 - L2 * L2) / (2.0 * L1 * L2)
    elbow = math.acos(clamp(cos_elbow, -1.0, 1.0))
    elbow = clamp(elbow, _ELBOW_MIN, _ELBOW_MAX)

    lift = math.atan2(h_wrist, r_wrist) - math.atan2(
        L2 * math.sin(elbow), L1 + L2 * math.cos(elbow))
    lift_clamped = clamp(lift, q_lift_lo, q_lift_hi)
    if abs(lift_clamped - lift) > 1e-6:
        clamped.append("lift")
        lift = lift_clamped

    # Wrist flex compensates the sum of the other two angles so the tool keeps
    # its original elevation; clamp when the compensation would exceed travel.
    wrist = psi - (lift + elbow)
    wrist_clamped = clamp(wrist, q_wrist_lo, q_wrist_hi)
    if abs(wrist_clamped - wrist) > 1e-6:
        clamped.append("wrist")
        wrist = wrist_clamped

    target_pct = {
        name: joint_pct(pcts, name) for name in ARM_JOINTS
    }
    target_pct["shoulder_pan"] = angle_to_pct("shoulder_pan", PAN_SIGN * pan)
    target_pct["shoulder_lift"] = angle_to_pct("shoulder_lift", lift)
    target_pct["elbow_flex"] = angle_to_pct("elbow_flex", elbow)
    target_pct["wrist_flex"] = angle_to_pct("wrist_flex", wrist)
    # wrist_roll and gripper are not part of a translation command.

    actual = forward_kinematics(target_pct, side=side)
    applied = (actual.x - current.x, actual.y - current.y, actual.z - current.z)
    error = math.hypot(applied[0] - float(delta[0]),
                       applied[1] - float(delta[1]),
                       applied[2] - float(delta[2]))
    reachable = error <= REACHED_TOL_M

    if reachable:
        message = f"实际移动 ({_fmt_mm(applied[0])}, {_fmt_mm(applied[1])}, {_fmt_mm(applied[2])})"
    else:
        reasons = []
        if "reach" in clamped:
            reasons.append("已到工作空间边界")
        if "pan" in clamped:
            reasons.append(f"偏航限位 ±{JOINT_LIMITS_DEG['shoulder_pan'][1]:.0f}°")
        if "lift" in clamped:
            reasons.append("肩部俯仰限位")
        if "wrist" in clamped:
            reasons.append("腕部俯仰限位，夹爪朝向无法完全保持")
        if "tool" in clamped:
            reasons.append("目标越过偏航轴")
        reason = "；".join(dict.fromkeys(reasons)) or "不可达"
        message = (f"目标点不可达：{reason}；"
                   f"实际移动 ({_fmt_mm(applied[0])}, {_fmt_mm(applied[1])}, "
                   f"{_fmt_mm(applied[2])})，目标 "
                   f"({_fmt_mm(delta[0])}, {_fmt_mm(delta[1])}, {_fmt_mm(delta[2])})")

    return IKResult(
        target_pct=target_pct,
        applied=applied,
        target_ee=target,
        actual_ee=(actual.x, actual.y, actual.z),
        reachable=reachable,
        message=message,
        clamped=tuple(dict.fromkeys(clamped)),
    )
