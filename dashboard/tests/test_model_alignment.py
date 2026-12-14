#!/usr/bin/env python3
"""Static regression tests for the 3D model / LivePose alignment work.

Run with pytest::

    PYTHONPATH=dashboard/.pydeps python -m pytest dashboard/tests/test_model_alignment.py -q

Everything here reads files (URDF / JS / HTML / calibration JSON) and asserts on
their content.  No dashboard server, browser or hardware is needed, so these
tests are cheap enough to run in CI and they pin the invariants that the
RASKOG-wheel removal, the arm-limit span alignment and the LivePose wiring rely
on.  Keep them in sync with the source files rather than with any particular
run of the app.
"""

from __future__ import annotations

import json
import math
import re
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

DASH = Path(__file__).resolve().parents[1]
ROOT = DASH.parent
STATIC = DASH / "static"

URDF_PATH = STATIC / "robot3d" / "xlerobot.urdf"
ROBOT3D_JS = STATIC / "robot3d.js"
LIVEPOSE_JS = STATIC / "livepose.js"
INDEX_HTML = STATIC / "index.html"
ARM1_JSON = ROOT / "calibration" / "arm1.json"
ARM2_JSON = ROOT / "calibration" / "arm2.json"

# LeRobot joint name -> (URDF joint name, calibration file, joint name inside it)
ARM_JOINTS = {
    "left_arm_shoulder_pan": ("Rotation_L", ARM1_JSON, "shoulder_pan"),
    "left_arm_shoulder_lift": ("Pitch_L", ARM1_JSON, "shoulder_lift"),
    "left_arm_elbow_flex": ("Elbow_L", ARM1_JSON, "elbow_flex"),
    "left_arm_wrist_flex": ("Wrist_Pitch_L", ARM1_JSON, "wrist_flex"),
    "left_arm_wrist_roll": ("Wrist_Roll_L", ARM1_JSON, "wrist_roll"),
    "left_arm_gripper": ("Jaw_L", ARM1_JSON, "gripper"),
    "right_arm_shoulder_pan": ("Rotation_R", ARM2_JSON, "shoulder_pan"),
    "right_arm_shoulder_lift": ("Pitch_R", ARM2_JSON, "shoulder_lift"),
    "right_arm_elbow_flex": ("Elbow_R", ARM2_JSON, "elbow_flex"),
    "right_arm_wrist_flex": ("Wrist_Pitch_R", ARM2_JSON, "wrist_flex"),
    "right_arm_wrist_roll": ("Wrist_Roll_R", ARM2_JSON, "wrist_roll"),
    "right_arm_gripper": ("Jaw_R", ARM2_JSON, "gripper"),
}

SPAN_TOLERANCE_DEG = 2.0

# Methods the rest of the dashboard (index.html / calibration.js / livepose.js)
# calls on a Robot3D instance.  Keep this list in sync with those call sites.
PUBLIC_API = (
    "setJoints",
    "setCalibration",
    "setJointStatus",
    "selectJoint",
    "clearSelection",
    "getSelection",
    "resetView",
)


def read_text(path: Path) -> str:
    return path.read_text(encoding="utf-8")


def parse_urdf() -> ET.Element:
    return ET.parse(URDF_PATH).getroot()


def urdf_links(root: ET.Element) -> dict[str, ET.Element]:
    return {el.get("name"): el for el in root.findall("link")}


def urdf_joints(root: ET.Element) -> dict[str, ET.Element]:
    return {el.get("name"): el for el in root.findall("joint")}


def urdf_joint_span_deg(joint: ET.Element) -> float:
    limit = joint.find("limit")
    if limit is None or limit.get("lower") is None or limit.get("upper") is None:
        raise AssertionError("joint %r 没有 lower/upper limit" % joint.get("name"))
    return (float(limit.get("upper")) - float(limit.get("lower"))) * 180.0 / math.pi


def lerobot_to_urdf(js: str) -> dict[str, str | None]:
    """Extract the LEROBOT_TO_URDF literal from robot3d.js."""
    match = re.search(
        r"LEROBOT_TO_URDF\s*=\s*\{(?P<body>.*?)\n\s*\};", js, re.S
    )
    if not match:
        raise AssertionError("robot3d.js 里找不到 LEROBOT_TO_URDF 字面量")
    entries: dict[str, str | None] = {}
    for name, single, double in re.findall(
        r"([A-Za-z_][A-Za-z0-9_]*)\s*:\s*(?:'([^']*)'|\"([^\"]*)\"|null)", match.group("body")
    ):
        entries[name] = single or double or None
    return entries


def calibration_spans(path: Path) -> dict[str, float]:
    data = json.loads(read_text(path))
    return {joint["name"]: float(joint["span_deg"]) for joint in data["joints"]}


class UrdfWheelRemovalTests(unittest.TestCase):
    """真机全身图（IMG_2586）显示 RASKOG 原厂脚轮还在，所以现在允许脚轮网格；
    但已删除的 left_wheel/right_wheel link 不允许回来。"""

    def test_raskog_casters_are_allowed_but_body_must_exist(self) -> None:
        root = parse_urdf()
        filenames = [mesh.get("filename", "") for mesh in root.iter("mesh")]
        has_body = any("raskogbody" in name.lower() for name in filenames)
        self.assertTrue(has_body, "URDF 缺少 raskogbody.stl（真机就是这台推车）")

    def test_no_left_or_right_wheel_link_or_joint(self) -> None:
        root = parse_urdf()
        links = urdf_links(root)
        joints = urdf_joints(root)
        for name in ("left_wheel", "right_wheel"):
            self.assertNotIn(name, links, "URDF 仍存在 link %r" % name)
            self.assertNotIn(name, joints, "URDF 仍存在 joint %r" % name)
        for name in ("left_wheel_joint", "right_wheel_joint"):
            self.assertNotIn(name, joints, "URDF 仍存在 joint %r" % name)


class WheelMappingTests(unittest.TestCase):
    """base_*_wheel entries must point somewhere real (URDF joint or virtual)."""

    def setUp(self) -> None:
        self.js = read_text(ROBOT3D_JS)
        self.mapping = lerobot_to_urdf(self.js)
        self.joints = urdf_joints(parse_urdf())

    def test_three_base_wheel_keys_exist(self) -> None:
        for key in ("base_left_wheel", "base_back_wheel", "base_right_wheel"):
            self.assertIn(key, self.mapping, "LEROBOT_TO_URDF 缺少 %r" % key)
            self.assertTrue(self.mapping[key], "%r 映射为空" % key)

    def test_base_wheel_targets_resolve(self) -> None:
        resolved = []
        for key in ("base_left_wheel", "base_back_wheel", "base_right_wheel"):
            target = self.mapping.get(key)
            if target is None:
                continue
            if target in self.joints:
                resolved.append((key, target, "urdf"))
            elif "'%s'" % target in self.js or '"%s"' % target in self.js:
                # 虚拟关节：robot3d.js 的 _buildWheelAssembly() 自己注册
                resolved.append((key, target, "virtual"))
            else:
                raise AssertionError(
                    "%s -> %r 既不是 URDF joint，robot3d.js 里也没有注册" % (key, target)
                )
        self.assertTrue(resolved, "三个 base_*_wheel 全部映射到不存在的关节")


class ArmLimitSpanTests(unittest.TestCase):
    """12 arm joint limit spans match the measured calibration span_deg."""

    def test_span_matches_calibration_within_tolerance(self) -> None:
        joints = urdf_joints(parse_urdf())
        spans = {
            ARM1_JSON: calibration_spans(ARM1_JSON),
            ARM2_JSON: calibration_spans(ARM2_JSON),
        }
        failures = []
        for lerobot_name, (urdf_name, cal_path, cal_name) in ARM_JOINTS.items():
            self.assertIn(urdf_name, joints, "URDF 缺少关节 %r" % urdf_name)
            self.assertIn(cal_name, spans[cal_path], "%s 缺少关节 %r" % (cal_path.name, cal_name))
            measured = spans[cal_path][cal_name]
            modelled = urdf_joint_span_deg(joints[urdf_name])
            delta = abs(modelled - measured)
            if delta > SPAN_TOLERANCE_DEG:
                failures.append(
                    "%s (%s): URDF %.2f° vs %s %s %.2f° -> Δ%.2f°"
                    % (lerobot_name, urdf_name, modelled, cal_path.name, cal_name, measured, delta)
                )
        self.assertEqual(failures, [], "臂关节限位跨度与标定不符:\n" + "\n".join(failures))


class UrdfAssetTests(unittest.TestCase):
    def test_every_mesh_file_exists(self) -> None:
        root = parse_urdf()
        missing = []
        for mesh in root.iter("mesh"):
            filename = mesh.get("filename")
            self.assertTrue(filename, "<mesh> 缺少 filename")
            target = STATIC / "robot3d" / filename
            if not target.is_file():
                missing.append(filename)
        self.assertEqual(missing, [], "URDF 引用了不存在的网格: %r" % missing)

    def test_urdf_is_valid_xml_without_nested_visual(self) -> None:
        try:
            root = parse_urdf()
        except ET.ParseError as exc:  # pragma: no cover - only on broken edits
            self.fail("URDF 不是合法 XML: %s" % exc)
        self.assertEqual(root.tag, "robot", "URDF 根节点应为 <robot>")
        nested = []
        for link in root.findall("link"):
            for visual in link.findall("visual"):
                if visual.findall("visual"):
                    nested.append(link.get("name"))
        self.assertEqual(nested, [], "<visual> 内又嵌套了 <visual>: %r" % nested)


class LivePoseWiringTests(unittest.TestCase):
    def test_livepose_reuses_shared_transport(self) -> None:
        js = read_text(LIVEPOSE_JS)
        self.assertNotIn(
            "new WebSocket(",
            js,
            "livepose.js 不应自己开 WebSocket，必须复用 window.__xlWs",
        )
        self.assertIn("__xlWs", js, "livepose.js 没有使用 window.__xlWs")
        self.assertIn("/api/state", js, "livepose.js 缺少 /api/state 轮询降级")
        self.assertIn("window.LivePose", js, "livepose.js 没有导出 window.LivePose")

    def test_index_references_versioned_livepose(self) -> None:
        html = read_text(INDEX_HTML)
        self.assertRegex(
            html,
            r"livepose\.js\?v=[0-9A-Za-z._-]+",
            "index.html 引用 livepose.js 时必须带 ?v= 版本参数（防缓存）",
        )


class Robot3DPublicApiTests(unittest.TestCase):
    def test_public_methods_are_defined(self) -> None:
        js = read_text(ROBOT3D_JS)
        missing = []
        for name in PUBLIC_API:
            pattern = r"(?:Robot3D\.prototype\.%s\s*=\s*function|function\s+%s\s*\()" % (
                re.escape(name),
                re.escape(name),
            )
            if not re.search(pattern, js):
                missing.append(name)
        self.assertEqual(missing, [], "robot3d.js 缺少公开方法: %r" % missing)

    def test_trim_applied_after_clamp_not_before(self) -> None:
        """_angleForRaw 必须先 clamp 到 [lo, hi] 再 _applyTrim，否则 ±90° 等偏移会被截断。"""
        js = read_text(ROBOT3D_JS)
        self.assertNotIn(
            "clamp(this._applyTrim(",
            js,
            "robot3d.js 不应在 _applyTrim 之后再 clamp 到 [lo, hi]",
        )
        self.assertIn("left_arm_shoulder_pan: { deg: 90, invert: false }", js)
        self.assertIn("right_arm_shoulder_pan: { deg: -90, invert: false }", js)
        self.assertIn("left_arm_shoulder_lift: { deg: 0, invert: true }", js)
        self.assertIn("right_arm_shoulder_lift: { deg: 0, invert: true }", js)

    def test_right_arm_urdf_matches_unmirrored_stl_orientation(self) -> None:
        """右臂复用同一套非镜像 STL，fixed_Base_2 须 yaw=π、Rotation_R 须 roll=+π/2，避免倒置脱节。"""
        joints = urdf_joints(parse_urdf())
        base2_rpy = [float(x) for x in joints["fixed_Base_2"].find("origin").get("rpy").split()]
        rot_r_rpy = [float(x) for x in joints["Rotation_R"].find("origin").get("rpy").split()]
        self.assertAlmostEqual(base2_rpy[2], math.pi, places=4)
        self.assertAlmostEqual(rot_r_rpy[0], math.pi / 2, places=3)

    def test_raskog_basket_extends_forward_under_arms(self) -> None:
        """真机上装固定在推车顶层后半区，空篮子在双臂前方（-X），手臂越过篮子向前伸出。"""
        root = parse_urdf()
        links = urdf_links(root)
        joints = urdf_joints(root)
        chassis_vis = links["chassis"].find("visual/origin")
        self.assertIsNotNone(chassis_vis)
        cart_x = float(chassis_vis.get("xyz").split()[0])
        arm_x = float(joints["fixed_Base"].find("origin").get("xyz").split()[0])
        # RASKOG 车体中心必须在双臂基座 (-0.09) 前方 (-X 方向)，保证空篮子在前方
        self.assertLess(
            cart_x,
            arm_x - 0.05,
            f"RASKOG 车体 x={cart_x} 应在双臂基座 x={arm_x} 前方（-X），否则手臂会背离篮子",
        )


if __name__ == "__main__":
    unittest.main()
