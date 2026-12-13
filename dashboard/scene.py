"""场景（桌子）：把"环境几何"从代码里挪到可保存的文件。

为什么要有这一层：
    桌面高度、相机↔桌面映射这些**每个场景都不一样**——换张桌子就得
    重新知道。把它写成常量是不对的抽象，但也不能指望"自动通用"：
    没有深度传感器时，平面位置只能靠标定得到。

所以设计是：
    每个场景一个 JSON（格式与 tools/table_map.py 产物一致），
    运行时按名字加载/切换；代码里没有任何硬编码位置。

    calibration/scenes/desk_home.json
    calibration/scenes/bench_garage.json

场景之外的东西（自碰撞、关节限位、速度上限）与场景无关，不在这里。
"""

from __future__ import annotations

import json
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
SCENE_DIR = REPO / "calibration" / "scenes"
LEGACY = REPO / "calibration" / "table_map.json"

# 高度合理区间（米，base 系）。超出这个范围基本是标定或输入错了。
Z_MIN, Z_MAX = -0.30, 1.20


def _safe_name(name: str) -> str:
    """只允许字母数字下划线短横，防止路径穿越。"""
    cleaned = "".join(c for c in str(name) if c.isalnum() or c in "-_")
    if not cleaned or cleaned != str(name):
        raise ValueError("场景名只能包含字母、数字、下划线和短横")
    return cleaned


def list_scenes() -> list[dict]:
    """列出可用场景；legacy 的单个 table_map.json 也当作一个场景。"""
    out = []
    if SCENE_DIR.is_dir():
        for path in sorted(SCENE_DIR.glob("*.json")):
            item = {"name": path.stem, "path": str(path)}
            try:
                data = json.loads(path.read_text(encoding="utf-8"))
                item["z_table"] = data.get("z_table")
                item["created_at"] = data.get("created_at")
                item["has_homography"] = data.get("H") is not None
                item["points"] = len(data.get("points") or [])
            except Exception as exc:  # noqa: BLE001 - 坏文件不该让列表挂掉
                item["error"] = f"{type(exc).__name__}: {exc}"
            out.append(item)
    if LEGACY.is_file():
        try:
            data = json.loads(LEGACY.read_text(encoding="utf-8"))
            out.append({"name": "default", "path": str(LEGACY),
                        "z_table": data.get("z_table"),
                        "created_at": data.get("created_at"),
                        "has_homography": data.get("H") is not None,
                        "points": len(data.get("points") or [])})
        except Exception:
            pass
    return out


def scene_path(name: str) -> Path:
    if name == "default" and LEGACY.is_file():
        return LEGACY
    return SCENE_DIR / f"{_safe_name(name)}.json"


def load_scene(name: str) -> dict:
    """读取场景，返回 {name, z_table, has_homography, points, created_at}。"""
    path = scene_path(name)
    if not path.is_file():
        raise FileNotFoundError(f"场景不存在：{name}")
    data = json.loads(path.read_text(encoding="utf-8"))
    z = data.get("z_table")
    if z is None:
        raise ValueError(f"场景 {name} 缺少 z_table（桌面高度）")
    z = float(z)
    if not (Z_MIN <= z <= Z_MAX):
        raise ValueError(f"场景 {name} 的 z_table={z:.3f} 超出合理范围 "
                         f"{Z_MIN}~{Z_MAX} m")
    return {
        "name": name,
        "z_table": z,
        "has_homography": data.get("H") is not None,
        "points": len(data.get("points") or []),
        "created_at": data.get("created_at"),
        "path": str(path),
    }


def save_scene(name: str, payload: dict) -> dict:
    """保存场景。``payload`` 至少要有 z_table；有 H 时会一并校验形状。"""
    path = scene_path(name)
    z = payload.get("z_table")
    if z is None:
        raise ValueError("z_table（桌面高度）是必填项")
    z = float(z)
    if not (Z_MIN <= z <= Z_MAX):
        raise ValueError(f"z_table={z:.3f} 超出合理范围 {Z_MIN}~{Z_MAX} m")
    data = dict(payload)
    data["z_table"] = z
    if data.get("H") is not None:
        h = data["H"]
        if (not isinstance(h, list) or len(h) != 3
                or any(not isinstance(row, list) or len(row) != 3 for row in h)):
            raise ValueError("H 必须是 3×3 数组")
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")
    return load_scene(name)
