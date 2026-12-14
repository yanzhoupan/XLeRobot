#!/usr/bin/env python3
"""Unit tests for System 0 (minimum-jerk arm.joints + staged speeds),
System 1 (5-DoF URDF IK + atomic pick-to-basket), and System 2 (vlm_agent).

Runs completely offline without hardware or API keys.
"""

from __future__ import annotations

import asyncio
import math
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

DASH = Path(__file__).resolve().parents[1]
ROOT = DASH.parent
TOOLS = ROOT / "tools"
for entry in (DASH, DASH / ".pydeps", TOOLS):
    if str(entry) not in sys.path:
        sys.path.insert(0, str(entry))

import robot_skills as rs  # noqa: E402
import vlm_agent  # noqa: E402


class System1IKAndSkillsTests(unittest.TestCase):
    """Pure-stdlib tests (work under both system Python 3.9 and conda Python 3.12)."""

    def test_urdf_5dof_ik_position_and_pitch_nominal(self):
        # Nominal tabletop grasp point (well inside left-arm workspace)
        target = (0.38, 0.14, 0.442)
        ik = rs.urdf_tip_ik(target, rs.WORK_POSE_JOINTS, side="left", pitch_deg=-80.0)
        self.assertTrue(ik["ok"], ik)
        self.assertLess(ik["ee_err_m"], 0.006, ik)
        self.assertLess(abs(ik["actual_pitch_deg"] - (-80.0)), 6.0, ik)

        # Verify forward kinematics matches IK actual_xyz
        pose = rs.urdf_tip_pose(ik["target_pct"], side="left")
        for a, b in zip(pose["tip_xyz"], ik["actual_xyz"]):
            self.assertAlmostEqual(a, b, places=3)

    def test_urdf_5dof_ik_far_reach_graceful_pitch_fallback(self):
        # Near outer reach edge: position must stay accurate even if -80° is unreachable
        target = (0.45, 0.08, 0.442)
        ik = rs.urdf_tip_ik(target, rs.WORK_POSE_JOINTS, side="left", pitch_deg=-80.0)
        self.assertTrue(ik["ok"], ik)
        self.assertLess(ik["ee_err_m"], 0.008, ik)
        self.assertLess(ik["actual_pitch_deg"], -40.0, ik)

    def test_urdf_5dof_ik_wrist_roll_passthrough(self):
        ik = rs.urdf_tip_ik(
            (0.38, 0.14, 0.50),
            rs.WORK_POSE_JOINTS,
            side="left",
            pitch_deg=-75.0,
            wrist_roll_deg=36.0,
        )
        self.assertTrue(ik["ok"], ik)
        self.assertAlmostEqual(ik["target_pct"]["wrist_roll"], 60.0, places=1)

    def test_pick_to_basket_dry_run_on_desk_main(self):
        if not (rs.SCENES_DIR / "desk_main.json").is_file():
            self.skipTest("desk_main.json not present")
        sk = rs.RobotSkills(base_url="http://127.0.0.1:1")  # offline: falls back to local scene
        res = sk.pick_to_basket("desk_main", 260, 300, dry_run=True)
        self.assertTrue(res["ok"], res)
        self.assertTrue(res["dry_run"])
        plan = res["pick"]["plan"]
        self.assertGreater(plan["hover"]["xyz"][2], plan["grasp"]["xyz"][2] + 0.05)
        self.assertGreater(plan["grasp"]["xyz"][2], plan["z_table"] + 0.005)
        self.assertEqual(res["place"]["plan"]["slot"], "left")
        self.assertEqual(plan["max_retries"], 2)

    def test_pick_at_pixel_auto_retries_on_air_miss_and_post_lift_slip(self):
        if not (rs.SCENES_DIR / "desk_main.json").is_file():
            self.skipTest("desk_main.json not present")

        # Fake online RobotSkills: attempt 1 misses (empty air),
        # attempt 2 pinches then slips during lift, attempt 3 succeeds & holds!
        class FakeSkills(rs.RobotSkills):
            def __init__(self):
                super().__init__(base_url="http://127.0.0.1:1")
                self.hold_seq = [
                    {"holding": False, "cmd_mm": 14.0, "actual_mm": 14.1, "stall_gap_mm": 0.1, "grip_load": 10.0},
                    {"holding": True, "cmd_mm": 11.5, "actual_mm": 18.0, "stall_gap_mm": 6.5, "grip_load": 280.0},
                    {"holding": False, "cmd_mm": 11.5, "actual_mm": 11.6, "stall_gap_mm": 0.1, "grip_load": 5.0},
                    {"holding": True, "cmd_mm": 9.0, "actual_mm": 16.5, "stall_gap_mm": 7.5, "grip_load": 300.0},
                    {"holding": True, "cmd_mm": 9.0, "actual_mm": 16.4, "stall_gap_mm": 7.4, "grip_load": 295.0},
                ]
                self.hold_idx = 0
                self.place_called = False

            def get_state(self):
                return {
                    "connected": True,
                    "torque": True,
                    "estop": False,
                    "arm": {"gripper_max_mm": 70.0},
                    "joints": [
                        {"name": f"left_arm_{k}", "pct": v}
                        for k, v in rs.WORK_POSE_JOINTS.items()
                    ],
                }

            def move_arm_joints(self, targets, *, side="left", speed_frac=None, wait=True):
                return {"ok": True, "duration_s": 0.1, "message": "ok"}

            def set_gripper(self, width_mm, *, side="left", speed_frac=None, wait=True):
                return {"ok": True, "message": f"gripper {width_mm}"}

            def _check_gripper_holding(self, side, cmd_mm):
                out = self.hold_seq[self.hold_idx]
                self.hold_idx += 1
                return out

            def place_in_basket(self, **_kw):
                self.place_called = True
                return {"ok": True}

        fk = FakeSkills()
        res = fk.pick_to_basket("desk_main", 260, 300, max_retries=2)
        self.assertTrue(res["ok"], res)
        self.assertEqual(res["pick"]["attempts"], 3)
        self.assertTrue(res["pick"]["grasp_verified"])
        self.assertTrue(fk.place_called)

        # If all attempts miss, must NOT proceed to place_in_basket!
        fk2 = FakeSkills()
        fk2.hold_seq = [
            {"holding": False, "cmd_mm": 14.0, "actual_mm": 14.0, "stall_gap_mm": 0.0, "grip_load": 0.0}
        ] * 5
        res2 = fk2.pick_to_basket("desk_main", 260, 300, max_retries=1)
        self.assertFalse(res2["ok"])
        self.assertEqual(res2["pick"]["attempts"], 2)
        self.assertFalse(fk2.place_called)


class System2VLMAgentTests(unittest.TestCase):
    """Offline tests for vlm_agent tool schema and mocked Interactions API loop."""

    def test_tool_declarations_shape(self):
        tools = vlm_agent.build_tool_declarations()
        names = {t["name"] for t in tools}
        self.assertIn("pick_to_basket", names)
        self.assertIn("pick_at_pixel", names)
        self.assertIn("place_in_basket", names)
        self.assertIn("push_pixels", names)
        for t in tools:
            self.assertEqual(t["type"], "function")
            self.assertIn("description", t)
            self.assertEqual(t["parameters"]["type"], "object")

    def test_mocked_two_turn_interactions_loop_dry_run(self):
        if not (rs.SCENES_DIR / "desk_main.json").is_file():
            self.skipTest("desk_main.json not present")

        calls = []

        class FakeInteractions:
            def create(self, **kwargs):
                calls.append(kwargs)
                if len(calls) == 1:
                    return SimpleNamespace(
                        id="int_turn1",
                        steps=[
                            SimpleNamespace(
                                type="function_call",
                                id="fc_1",
                                name="pick_to_basket",
                                arguments={"u": 260, "v": 300, "grip_mm": 28, "object_name": "red_box"},
                            )
                        ],
                        output_text="",
                    )
                return SimpleNamespace(
                    id="int_turn2",
                    steps=[],
                    output_text="规划完成（dry-run）：准备抓取红色盒子并放入左侧篮子。",
                )

        fake_client = SimpleNamespace(interactions=FakeInteractions())
        sk = rs.RobotSkills(base_url="http://127.0.0.1:1")

        with tempfile.TemporaryDirectory() as td:
            img = Path(td) / "dummy.jpg"
            img.write_bytes(b"\xff\xd8\xff\xd9")
            res = vlm_agent.run_vlm_task(
                "把红色盒子放到篮子里",
                skills=sk,
                client=fake_client,
                model="gemini-4-hydrogen",
                scene="desk_main",
                dry_run=True,
                input_image=img,
                work_dir=Path(td),
            )

        self.assertTrue(res["ok"], res)
        self.assertEqual(len(calls), 2)
        self.assertEqual(calls[0]["model"], "gemini-4-hydrogen")
        self.assertEqual(calls[0]["input"][0]["type"], "image")
        self.assertEqual(calls[1]["previous_interaction_id"], "int_turn1")
        self.assertEqual(calls[1]["input"][0]["type"], "function_result")
        self.assertEqual(calls[1]["input"][0]["call_id"], "fc_1")
        self.assertIn("dry-run", res["reply"])


class System0BackendTests(unittest.TestCase):
    """Tests for dashboard/backend.py & server.py (requires numpy/fastapi env)."""

    @classmethod
    def setUpClass(cls):
        try:
            import backend  # noqa: F401
            import server  # noqa: F401
            cls.backend_mod = backend
            cls.server_mod = server
        except ImportError as exc:
            raise unittest.SkipTest(f"dashboard runtime deps unavailable: {exc}")

    def test_min_jerk_profile_endpoints_and_peak(self):
        mj = self.backend_mod.BaseBackend._min_jerk
        self.assertAlmostEqual(mj(0.0), 0.0, places=9)
        self.assertAlmostEqual(mj(0.5), 0.5, places=9)
        self.assertAlmostEqual(mj(1.0), 1.0, places=9)
        # Zero derivative near start & end
        dt = 1e-4
        self.assertLess((mj(dt) - mj(0.0)) / dt, 1e-3)
        self.assertLess((mj(1.0) - mj(1.0 - dt)) / dt, 1e-3)
        # Peak derivative at midpoint == 1.875
        slope_mid = (mj(0.5 + dt) - mj(0.5 - dt)) / (2 * dt)
        self.assertAlmostEqual(slope_mid, 1.875, places=3)

    def test_move_arm_joints_staged_speed_does_not_mutate_global_limit(self):
        b = self.backend_mod.DemoBackend()
        b.max_joint_frac_per_s = 0.04
        res = b.move_arm_joints(
            {"shoulder_pan": 58.0, "shoulder_lift": 40.0, "elbow_flex": 60.0},
            speed_frac=0.14,
        )
        self.assertTrue(res["ok"], res)
        self.assertAlmostEqual(res["speed_frac"], 0.14, places=3)
        self.assertAlmostEqual(b.max_joint_frac_per_s, 0.04, places=4)
        self.assertTrue(b.arm_busy)
        b.arm_stop()

        # Overspeed request gets safely clamped to ARM_MAX_COMMAND_SPEED_FRAC (0.18)
        res_hi = b.move_arm_joints({"shoulder_pan": 52.0}, speed_frac=0.95)
        self.assertTrue(res_hi["ok"], res_hi)
        self.assertAlmostEqual(res_hi["speed_frac"], self.backend_mod.ARM_MAX_COMMAND_SPEED_FRAC, places=3)
        b.arm_stop()

        # Invalid inputs rejected cleanly
        self.assertFalse(b.move_arm_joints({"unknown_joint": 50.0})["ok"])
        self.assertFalse(b.move_arm_joints({"shoulder_pan": float("nan")})["ok"])
        self.assertFalse(b.move_arm_joints({"shoulder_pan": 50.0}, speed_frac=-0.1)["ok"])

    def test_ws_arm_joints_dispatch(self):
        service = self.server_mod.Service(
            demo=True, cameras={}, port1=None, port2=None, robot_id="my_xlerobot"
        )
        try:
            out = asyncio.run(service.handle({
                "type": "arm.joints",
                "id": "j1",
                "side": "left",
                "targets": {"shoulder_pan": 54.0, "wrist_flex": 65.0},
                "speed_frac": 0.12,
            }))
            msg = next(m for m in out if m.get("type") == "arm.result")
            self.assertEqual(msg["id"], "j1")
            self.assertTrue(msg["ok"], msg)
            self.assertAlmostEqual(msg["speed_frac"], 0.12, places=3)
            self.assertIn("duration_s", msg)
        finally:
            service.stop()

    def test_single_frame_temp_glitch_is_debounced(self):
        # Verify 1-frame bus spike (e.g. 96C) warns without tripping stop,
        # while 2 consecutive over-temp polls trigger arm_safety_stop.
        b = self.backend_mod.RealBackend()
        b.joints = {
            "left_arm_shoulder_lift": self.backend_mod.Joint(
                "left_arm_shoulder_lift", "left", 0, 4095, 2048
            )
        }
        readings = [
            ({"left_arm_shoulder_lift": 10}, {"left_arm_shoulder_lift": 96}),  # 1-frame glitch
            ({"left_arm_shoulder_lift": 10}, {"left_arm_shoulder_lift": 29}),  # normal -> resets streak
            ({"left_arm_shoulder_lift": 10}, {"left_arm_shoulder_lift": 55}),  # real over-temp #1
            ({"left_arm_shoulder_lift": 10}, {"left_arm_shoulder_lift": 56}),  # real over-temp #2 -> STOP
        ]
        idx = {"i": 0}

        class FakeBus:
            def sync_read(self, reg, names, **_kw):
                loads, temps = readings[idx["i"]]
                return loads if reg == "Present_Load" else temps

        b.robot = SimpleNamespace(bus1=FakeBus(), bus2=FakeBus())
        b._bus_motors = lambda: (["left_arm_shoulder_lift"], [])

        # Poll 1: single spike -> must NOT trigger stop
        b._last_arm_health = 0.0
        b._poll_arm_health_locked()
        self.assertIsNone(b.arm_safety_stop)

        # Poll 2: normal reading -> resets streak
        idx["i"] = 1
        b._last_arm_health = 0.0
        b._poll_arm_health_locked()
        self.assertIsNone(b.arm_safety_stop)

        # Poll 3: real over-temp #1 -> warning only
        idx["i"] = 2
        b._last_arm_health = 0.0
        b._poll_arm_health_locked()
        self.assertIsNone(b.arm_safety_stop)

        # Poll 4: real over-temp #2 -> MUST latch stop!
        idx["i"] = 3
        b._last_arm_health = 0.0
        b._poll_arm_health_locked()
        self.assertIsNotNone(b.arm_safety_stop)
        self.assertIn("温度超限", b.arm_safety_stop)


if __name__ == "__main__":
    unittest.main()
