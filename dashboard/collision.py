"""自碰撞检测：用胶囊体近似手臂，段-段距离判定。

为什么放在本地（树莓派）而不是 ROS：
    自碰撞是纯几何问题——只要有 FK 就能算，不需要任何传感器，也不需要
    地图/规划器。它必须在**下发指令之前**完成，延迟要在毫秒级；ROS 2 的
    规划器跑不到这个时间尺度，也不需要它的能力。

覆盖范围：
    * 左臂 vs 右臂（最常见：两手交叉、同时收拢）
    * 手臂 vs 头部（头部在肩后方 22cm，后摆时容易撞）
    * 手臂 vs 桌面（由 backend 的 table_height_m 单独处理，不在这里）

不覆盖：
    * 手臂 vs 环境物体（需要深度/ToF 传感器）
    * 底盘轮组（手臂正常工作时到不了那个高度）

几何来源：`arm_kinematics.link_points()` —— 必须用被实机验证过的模型，
而不是未经校核的 URDF 逐位映射（两者的 lift 角约定不同）。
"""

from __future__ import annotations

import math
from typing import Iterable

# 胶囊半径（米）。SO-101 连杆的实际厚度约 2-3cm。
SEGMENT_RADIUS = {"upper": 0.020, "fore": 0.018, "hand": 0.020}

# 头部（舵机 + 摄像头支架）近似成球。位置来自 URDF：
#   head_pan_link  在 chassis 系 (-0.103, 0, 0.673)
#   head_tilt_link 在 chassis 系 (-0.102, 0, 0.771)
HEAD_CENTER = (-0.103, 0.0, 0.71)
HEAD_RADIUS = 0.075

# 默认安全间隙：两段表面的最小距离。3cm 比 1.5cm 保守，容得下模型误差。
DEFAULT_MARGIN_M = 0.030

# 双臂之间的额外安全间距。
# 2026-12-12 实测：两臂抬到 lift42/肘55，慢速向内摆，负载在
# 左 pan 60.7 / 右 pan 39.5 上升（接触）。而模型在同样姿态下算出
# 模型给出两臂间距 0.159 m —— 平面模型对双臂间距乐观了约 16 cm。
# 与其硬改几何（会连带影响同臂判断），不如把这条实测直接变成一个
# 只作用于"左臂↔右臂"的间距要求：0.170 m，比实测接触间距高 1 cm。
INTER_ARM_MARGIN_M = 0.170


def _clamp01(v: float) -> float:
    return 0.0 if v < 0.0 else (1.0 if v > 1.0 else v)


def _seg_seg_distance(p1, q1, p2, q2) -> float:
    """两条线段之间的最短距离（含平行/退化情形）。"""
    d1 = [q1[i] - p1[i] for i in range(3)]
    d2 = [q2[i] - p2[i] for i in range(3)]
    r = [p1[i] - p2[i] for i in range(3)]
    a = sum(v * v for v in d1)
    e = sum(v * v for v in d2)
    f = sum(d2[i] * r[i] for i in range(3))
    eps = 1e-12
    if a <= eps and e <= eps:
        s = t = 0.0
    elif a <= eps:
        s, t = 0.0, _clamp01(f / e)
    else:
        c = sum(d1[i] * r[i] for i in range(3))
        if e <= eps:
            s, t = _clamp01(-c / a), 0.0
        else:
            b = sum(d1[i] * d2[i] for i in range(3))
            denom = a * e - b * b
            s = _clamp01((b * f - c * e) / denom) if denom > eps else 0.0
            t = (b * s + f) / e
            if t < 0.0:
                t, s = 0.0, _clamp01(-c / a)
            elif t > 1.0:
                t, s = 1.0, _clamp01((b - c) / a)
    c1 = [p1[i] + d1[i] * s for i in range(3)]
    c2 = [p2[i] + d2[i] * t for i in range(3)]
    return math.dist(c1, c2)


def _segments(points: dict) -> list[tuple[str, tuple, tuple, float]]:
    """把 link_points 变成三条胶囊：上臂 / 小臂 / 手。"""
    return [
        ("upper", points["shoulder"], points["elbow"], SEGMENT_RADIUS["upper"]),
        ("fore", points["elbow"], points["wrist"], SEGMENT_RADIUS["fore"]),
        ("hand", points["wrist"], points["tcp"], SEGMENT_RADIUS["hand"]),
    ]


def clearance(left_points: dict, right_points: dict) -> dict:
    """返回最小间隙和它出现在哪两个部件之间。

    ``left_points`` / ``right_points`` 是 ``arm_kinematics.link_points()`` 的结果。
    """
    segs_l = [("left." + n, p, q, r) for n, p, q, r in _segments(left_points)]
    segs_r = [("right." + n, p, q, r) for n, p, q, r in _segments(right_points)]

    best = (float("inf"), "", "")
    arm_best = [float("inf")]

    def consider(name_a, name_b, dist, ra, rb):
        nonlocal best
        gap = dist - ra - rb
        if gap < best[0]:
            best = (gap, name_a, name_b)

    # 左臂 vs 右臂（单独记一份：这一对的实测误差最大）
    for na, pa, qa, ra in segs_l:
        for nb, pb, qb, rb in segs_r:
            d = _seg_seg_distance(pa, qa, pb, qb)
            arm_best[0] = min(arm_best[0], d - ra - rb)
            consider(na, nb, d, ra, rb)

    # 同一条臂自己撞自己：手 vs 上臂（这两段不相邻，折叠过度时会碰）
    for side_segs in (segs_l, segs_r):
        by = {n.split(".", 1)[1]: (n, p, q, r) for n, p, q, r in side_segs}
        if "hand" in by and "upper" in by:
            _, p1, q1, r1 = by["hand"]
            _, p2, q2, r2 = by["upper"]
            consider(by["hand"][0], by["upper"][0],
                     _seg_seg_distance(p1, q1, p2, q2), r1, r2)

    # 每条臂 vs 头部球
    for side_segs in (segs_l, segs_r):
        for na, pa, qa, ra in side_segs:
            d = _seg_seg_distance(pa, qa, HEAD_CENTER, HEAD_CENTER)
            consider(na, "head", d, ra, HEAD_RADIUS)

    return {"clearance_m": best[0], "a": best[1], "b": best[2],
            "arm_gap_m": arm_best[0]}


def check(left_points: dict, right_points: dict,
          margin: float = DEFAULT_MARGIN_M) -> dict:
    """判定是否安全；不安全时给出人和机器都读得懂的说明。"""
    info = clearance(left_points, right_points)
    gap = info["clearance_m"]
    arm_gap = info.get("arm_gap_m", float("inf"))
    if arm_gap < INTER_ARM_MARGIN_M:
        return {
            "ok": False,
            "clearance_m": round(gap, 4),
            "arm_gap_m": round(arm_gap, 4),
            "message": (f"自碰撞：两臂间距 {arm_gap * 100:.1f} cm，小于实测安全间距 "
                        f"{INTER_ARM_MARGIN_M * 100:.0f} cm，已拒绝"),
        }
    if gap < margin:
        a = info["a"].replace("left.", "左臂").replace("right.", "右臂")
        b = info["b"].replace("left.", "左臂").replace("right.", "右臂")
        b = {"head": "头部"}.get(b, b)
        return {
            "ok": False,
            "clearance_m": round(gap, 4),
            "message": (f"自碰撞：{a} 与 {b} 距离 {gap * 100:.1f} cm，"
                        f"小于安全间隙 {margin * 100:.1f} cm，已拒绝"),
        }
    return {"ok": True, "clearance_m": round(gap, 4),
            "arm_gap_m": round(arm_gap, 4), "message": ""}
