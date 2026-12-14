#!/usr/bin/env python3
"""System 2 Gemini VLM agent for XLeRobot tabletop manipulation.

Architecture (System 2 -> System 1 -> System 0)
-----------------------------------------------
* **System 2 (this script, Mac)**: Captures one 640x480 head-camera snapshot
  with an 80 px coordinate grid, sends it with the natural-language task to
  Gemini (``gemini-4-hydrogen`` via the ``google-genai`` Interactions API),
  and receives a structured function call (e.g. ``pick_to_basket(u, v)``).
* **System 1 (``tools/robot_skills.py``)**: Executes the entire atomic skill
  (5-DoF URDF IK + hover/open -> slow descent -> grasp -> lift -> basket drop
  -> home) in ~15 s with zero LLM round-trips during motion.
* **System 0 (Pi 5 ``dashboard/backend.py``)**: Runs 30 Hz quintic
  minimum-jerk joint trajectories with hardware torque limits, swept-path
  self-collision checks, and load-jump collision stop.

After executing each tool call, this agent captures a fresh post-execution
head-camera photo and returns BOTH the JSON execution trace AND the photo
inside a multimodal ``function_result`` so Gemini can visually verify success
in a single follow-up turn.

Usage
-----
    export GEMINI_API_KEY="..."
    python tools/vlm_agent.py "把桌上的红色树莓派盒子抓起来放到篮子里"
    python tools/vlm_agent.py --dry-run "把红色盒子放到篮子里"
    python tools/vlm_agent.py --confirm "把蓝色水瓶往左推一点"
"""

from __future__ import annotations

import argparse
import base64
import json
import os
import signal
import sys
import tempfile
import time
from pathlib import Path
from typing import Any

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from robot_skills import (  # noqa: E402
    DEFAULT_APPROACH_SPEED,
    DEFAULT_TRANSIT_SPEED,
    DEFAULT_URL,
    RobotSkills,
)

DEFAULT_MODEL = os.environ.get("XLEROBOT_VLM_MODEL", "gemini-4-hydrogen")
DEFAULT_SCENE = os.environ.get("XLEROBOT_SCENE", "desk_main")

SYSTEM_INSTRUCTION = """\
You are the System 2 visual-manipulation brain for an XLeRobot dual-arm mobile
manipulator facing a calibrated tabletop workspace.

Camera & Coordinates:
- You receive a 640x480 head-camera JPEG with an 80 px coordinate grid overlaid
  (u = horizontal pixel 0..639 left-to-right, v = vertical pixel 0..479 top-to-bottom).
- Always pick the pixel (u, v) at the **table-contact base center** of the target
  object (slightly toward the lower-middle of the object footprint so the homography
  maps accurately onto the table plane, NOT the top face of a tall object).
- The robot's left arm reaches the left/center tabletop best; the right arm reaches
  the right tabletop. Default to side="left" unless the target is clearly on the far right.
- The white front basket sits below the arms; slot="left" is usually open if a bottle
  occupies the right side.

Execution Policy:
- Prefer single atomic System 1 skills (like `pick_to_basket`) so the entire
  pick-and-place runs smoothly in ~15 seconds without extra round-trips.
- Choose `grip_mm` to match the target object width (e.g. 25-32 mm for a small
  box/case, 10-18 mm for a pen/cable, 40-50 mm for a wide cup/block).
- Never guess if the target object is clearly not visible on the table; explain
  what you see instead of calling a manipulation tool blindly.
- After receiving a multimodal `function_result` containing the post-execution
  head-camera photo, inspect BOTH the JSON result (`ok`, `grasp_verified`) AND
  the image carefully:
  * If `ok` is false (`grasp_verified=false`) OR the target object is STILL
    sitting on the table in the post-execution photo (e.g., slipped or nudged),
    DO NOT give up or pretend it succeeded — re-localize the object's updated
    pixel `(u, v)` from the fresh photo, adjust `grasp_cm` / `grip_mm` / `side`
    if needed, and retry the skill automatically!
  * Only stop and report task completion in Chinese once the post-execution
    photo visually confirms the object has been picked off the table and placed
    in the basket (or a safety fault / unreachable workspace prevents retrying).
"""


def build_tool_declarations() -> list[dict[str, Any]]:
    """Interactions API function declarations for XLeRobot System 1 skills."""
    return [
        {
            "type": "function",
            "name": "pick_to_basket",
            "description": (
                "Atomic end-to-end skill: hover above pixel (u, v) on the table, "
                "descend slowly, pinch-grasp the object, lift, carry over the front "
                "basket, release, and smoothly fold back to home (~15 s)."
            ),
            "parameters": {
                "type": "object",
                "properties": {
                    "u": {"type": "number", "description": "Target horizontal pixel coordinate (0..639)."},
                    "v": {"type": "number", "description": "Target vertical pixel coordinate (0..479)."},
                    "object_name": {"type": "string", "description": "Short name of target object for logging."},
                    "grip_mm": {
                        "type": "number",
                        "description": "Closed gripper width in mm (8..40, default 14 so 30% torque stalls on a small box and verifies grasp).",
                    },
                    "grasp_cm": {
                        "type": "number",
                        "description": "Grasp tip height above table in cm (0.8..5.0, default 0.9).",
                    },
                    "side": {"type": "string", "enum": ["left", "right"], "description": "Arm to use (default left)."},
                    "slot": {
                        "type": "string",
                        "enum": ["left", "center", "right"],
                        "description": "Empty region of the front basket to drop into (default left).",
                    },
                },
                "required": ["u", "v"],
            },
        },
        {
            "type": "function",
            "name": "pick_at_pixel",
            "description": (
                "Pick up the object at tabletop pixel (u, v) and lift it to hover height "
                "(without dropping into the basket yet)."
            ),
            "parameters": {
                "type": "object",
                "properties": {
                    "u": {"type": "number", "description": "Target horizontal pixel coordinate (0..639)."},
                    "v": {"type": "number", "description": "Target vertical pixel coordinate (0..479)."},
                    "object_name": {"type": "string", "description": "Short name of target object."},
                    "grip_mm": {"type": "number", "description": "Closed gripper width in mm (default 28)."},
                    "grasp_cm": {"type": "number", "description": "Grasp tip height above table in cm (default 1.8)."},
                    "side": {"type": "string", "enum": ["left", "right"]},
                },
                "required": ["u", "v"],
            },
        },
        {
            "type": "function",
            "name": "place_in_basket",
            "description": "Carry the currently held object over the front basket, release it, and return home.",
            "parameters": {
                "type": "object",
                "properties": {
                    "side": {"type": "string", "enum": ["left", "right"]},
                    "slot": {"type": "string", "enum": ["left", "center", "right"]},
                    "return_home": {"type": "boolean", "description": "Fold arm back to home after drop (default true)."},
                },
            },
        },
        {
            "type": "function",
            "name": "push_pixels",
            "description": "Push an object on the tabletop from start pixel (u1, v1) to end pixel (u2, v2).",
            "parameters": {
                "type": "object",
                "properties": {
                    "u1": {"type": "number", "description": "Start pixel u (0..639)."},
                    "v1": {"type": "number", "description": "Start pixel v (0..479)."},
                    "u2": {"type": "number", "description": "End pixel u (0..639)."},
                    "v2": {"type": "number", "description": "End pixel v (0..479)."},
                    "side": {"type": "string", "enum": ["left", "right"]},
                },
                "required": ["u1", "v1", "u2", "v2"],
            },
        },
        {
            "type": "function",
            "name": "hover_pixel",
            "description": "Hover the gripper safely above tabletop pixel (u, v) without touching.",
            "parameters": {
                "type": "object",
                "properties": {
                    "u": {"type": "number", "description": "Target pixel u (0..639)."},
                    "v": {"type": "number", "description": "Target pixel v (0..479)."},
                    "height_cm": {"type": "number", "description": "Height above table in cm (default 10)."},
                    "side": {"type": "string", "enum": ["left", "right"]},
                },
                "required": ["u", "v"],
            },
        },
        {
            "type": "function",
            "name": "go_home",
            "description": "Smoothly return the robot arms and head to the calibrated home pose.",
            "parameters": {"type": "object", "properties": {}},
        },
        {
            "type": "function",
            "name": "move_head",
            "description": "Re-aim the head camera pan/tilt (0..100%).",
            "parameters": {
                "type": "object",
                "properties": {
                    "pan_pct": {"type": "number", "description": "Head pan 0..100% (50=center)."},
                    "tilt_pct": {"type": "number", "description": "Head tilt 0..100% (higher=look down)."},
                },
            },
        },
    ]


def execute_tool_call(
    skills: RobotSkills,
    name: str,
    arguments: dict[str, Any],
    *,
    scene: str = DEFAULT_SCENE,
    transit_speed: float = DEFAULT_TRANSIT_SPEED,
    approach_speed: float = DEFAULT_APPROACH_SPEED,
    dry_run: bool = False,
) -> dict[str, Any]:
    """Dispatch one System 2 function call to the corresponding System 1 skill."""
    args = dict(arguments or {})
    if name == "pick_to_basket":
        return skills.pick_to_basket(
            scene,
            float(args["u"]),
            float(args["v"]),
            side=str(args.get("side") or "left"),
            slot=str(args.get("slot") or "left"),
            grip_mm=float(args.get("grip_mm", 14.0)),
            grasp_cm=float(args.get("grasp_cm", 0.9)),
            transit_speed=transit_speed,
            approach_speed=approach_speed,
            dry_run=dry_run,
        )
    if name == "pick_at_pixel":
        return skills.pick_at_pixel(
            scene,
            float(args["u"]),
            float(args["v"]),
            side=str(args.get("side") or "left"),
            grip_mm=float(args.get("grip_mm", 14.0)),
            grasp_cm=float(args.get("grasp_cm", 0.9)),
            transit_speed=transit_speed,
            approach_speed=approach_speed,
            dry_run=dry_run,
        )
    if name == "place_in_basket":
        return skills.place_in_basket(
            side=str(args.get("side") or "left"),
            slot=str(args.get("slot") or "left"),
            return_home=bool(args.get("return_home", True)),
            transit_speed=transit_speed,
            dry_run=dry_run,
        )
    if name == "push_pixels":
        return skills.push_pixels(
            scene,
            float(args["u1"]),
            float(args["v1"]),
            float(args["u2"]),
            float(args["v2"]),
            side=str(args.get("side") or "left"),
            transit_speed=transit_speed,
            push_speed=approach_speed,
            dry_run=dry_run,
        )
    if name == "hover_pixel":
        return skills.hover_pixel(
            scene,
            float(args["u"]),
            float(args["v"]),
            height_cm=float(args.get("height_cm", 10.0)),
            side=str(args.get("side") or "left"),
            speed_frac=transit_speed,
            dry_run=dry_run,
        )
    if name == "go_home":
        if dry_run:
            return {"ok": True, "dry_run": True, "action": "home"}
        return skills.home(speed_frac=transit_speed, wait=True)
    if name == "move_head":
        if dry_run:
            return {"ok": True, "dry_run": True, "action": "move_head", "args": args}
        return skills.set_head(
            pan_pct=args.get("pan_pct"),
            tilt_pct=args.get("tilt_pct"),
            wait=True,
        )
    return {"ok": False, "message": f"未知技能: {name}"}


def _capture_head_b64(
    skills: RobotSkills,
    work_dir: Path,
    *,
    prefix: str,
    grid: bool = True,
) -> tuple[str, str]:
    """Capture head camera snapshot (with optional 80px grid) and return (path, b64)."""
    snaps = skills.snap(work_dir, cameras=("head",), grid=grid, prefix=prefix)
    files = snaps.get("files") or {}
    img_path = Path(files.get("head_grid") or files["head"])
    b64 = base64.b64encode(img_path.read_bytes()).decode("ascii")
    return str(img_path), b64


def _compact_tool_result(res: dict[str, Any]) -> str:
    """Summarize tool result JSON for Gemini without bloating token context."""
    compact = {
        "ok": res.get("ok"),
        "dry_run": res.get("dry_run", False),
        "elapsed_s": res.get("elapsed_s"),
        "message": res.get("message"),
        "failed_step": res.get("failed_step"),
        "phase": res.get("phase"),
    }
    if isinstance(res.get("pick"), dict):
        compact["pick_ok"] = res["pick"].get("ok")
        compact["grasp_verified"] = res["pick"].get("grasp_verified")
        compact["attempts"] = res["pick"].get("attempts")
        compact["pick_message"] = res["pick"].get("message")
        compact["pick_plan"] = (res["pick"].get("plan") or {}).get("table_xy")
    elif "grasp_verified" in res:
        compact["grasp_verified"] = res.get("grasp_verified")
        compact["attempts"] = res.get("attempts")
    if isinstance(res.get("place"), dict):
        compact["place_ok"] = res["place"].get("ok")
    if isinstance(res.get("plan"), dict):
        compact["plan_table_xy"] = res["plan"].get("table_xy")
    return json.dumps({k: v for k, v in compact.items() if v is not None}, ensure_ascii=False)


def run_vlm_task(
    instruction: str,
    *,
    skills: RobotSkills,
    client: Any,
    model: str = DEFAULT_MODEL,
    scene: str = DEFAULT_SCENE,
    transit_speed: float = DEFAULT_TRANSIT_SPEED,
    approach_speed: float = DEFAULT_APPROACH_SPEED,
    dry_run: bool = False,
    confirm: bool = False,
    max_turns: int = 4,
    work_dir: Path | None = None,
    input_image: Path | None = None,
) -> dict[str, Any]:
    """Run one System 2 VLM perception -> System 1 execution -> verification cycle."""
    t0 = time.monotonic()
    out_dir = work_dir or Path(tempfile.mkdtemp(prefix="xlerobot_vlm_"))
    out_dir.mkdir(parents=True, exist_ok=True)
    tools = build_tool_declarations()

    # 1. Read robot state & capture initial head-camera image
    state_summary: dict[str, Any] = {}
    if input_image is not None:
        img_path = str(input_image)
        img_b64 = base64.b64encode(input_image.read_bytes()).decode("ascii")
    else:
        state_summary = skills.summary()
        img_path, img_b64 = _capture_head_b64(skills, out_dir, prefix="before", grid=True)

    user_context = (
        f"任务指令：{instruction}\n"
        f"当前标定场景：{scene}\n"
        f"执行模式：{'DRY-RUN（仅规划不移动真机）' if dry_run else 'LIVE（真机执行）'}\n"
    )
    if state_summary:
        arm_info = state_summary.get("arm") or {}
        user_context += (
            f"当前状态：connected={state_summary.get('connected')}, "
            f"torque={state_summary.get('torque')}, "
            f"table_z={arm_info.get('table_height_m')}m, "
            f"max_load={state_summary.get('max_load')}\n"
        )

    t_vlm_start = time.monotonic()
    interaction = client.interactions.create(
        model=model,
        system_instruction=SYSTEM_INSTRUCTION,
        tools=tools,
        input=[
            {"type": "image", "mime_type": "image/jpeg", "data": img_b64},
            {"type": "text", "text": user_context},
        ],
    )
    vlm_total_s = time.monotonic() - t_vlm_start

    history_log: list[dict[str, Any]] = []
    for turn in range(max_turns):
        steps = getattr(interaction, "steps", None) or []
        tool_calls = [s for s in steps if getattr(s, "type", None) == "function_call"]
        if not tool_calls:
            break

        fn_results: list[dict[str, Any]] = []
        for tc in tool_calls:
            tc_name = str(tc.name)
            tc_args = dict(tc.arguments or {})
            print(f"[System 2 -> System 1] 调用 {tc_name}({json.dumps(tc_args, ensure_ascii=False)})",
                  file=sys.stderr, flush=True)

            if confirm and not dry_run:
                ans = input(f"确认执行 {tc_name} {tc_args} ? [y/N]: ").strip().lower()
                if ans not in ("y", "yes"):
                    res = {"ok": False, "message": "用户取消执行"}
                    history_log.append({"turn": turn + 1, "tool": tc_name, "args": tc_args, "result": res})
                    return {
                        "ok": False,
                        "cancelled": True,
                        "model": model,
                        "before_image": img_path,
                        "actions": history_log,
                        "elapsed_s": round(time.monotonic() - t0, 2),
                    }

            res = execute_tool_call(
                skills,
                tc_name,
                tc_args,
                scene=scene,
                transit_speed=transit_speed,
                approach_speed=approach_speed,
                dry_run=dry_run,
            )
            history_log.append({"turn": turn + 1, "tool": tc_name, "args": tc_args, "result": res})

            result_blocks: list[dict[str, Any]] = [
                {"type": "text", "text": _compact_tool_result(res)},
            ]
            # Capture fresh post-execution photo for visual verification (skip if offline image)
            if input_image is None and not dry_run:
                after_path, after_b64 = _capture_head_b64(
                    skills, out_dir, prefix=f"after_t{turn + 1}", grid=True
                )
                history_log[-1]["after_image"] = after_path
                result_blocks.append(
                    {"type": "image", "mime_type": "image/jpeg", "data": after_b64}
                )

            fn_results.append(
                {
                    "type": "function_result",
                    "name": tc_name,
                    "call_id": tc.id,
                    "result": result_blocks,
                }
            )

        t_vlm = time.monotonic()
        interaction = client.interactions.create(
            model=model,
            previous_interaction_id=interaction.id,
            system_instruction=SYSTEM_INSTRUCTION,
            tools=tools,
            input=fn_results,
        )
        vlm_total_s += time.monotonic() - t_vlm

    final_text = getattr(interaction, "output_text", None) or ""
    all_ok = all(item["result"].get("ok") for item in history_log) if history_log else True
    return {
        "ok": all_ok,
        "dry_run": dry_run,
        "model": model,
        "scene": scene,
        "instruction": instruction,
        "before_image": img_path,
        "actions": history_log,
        "reply": final_text,
        "vlm_s": round(vlm_total_s, 2),
        "elapsed_s": round(time.monotonic() - t0, 2),
    }


def _create_genai_client() -> Any:
    if not os.environ.get("GEMINI_API_KEY"):
        raise RuntimeError(
            "未检测到环境变量 GEMINI_API_KEY。请先运行：\n"
            "  export GEMINI_API_KEY='your-api-key'\n"
            "或先使用 robot_skills.py pick-to-basket 直接测试 System 1 技能。"
        )
    try:
        from google import genai  # type: ignore
    except ImportError as exc:
        raise RuntimeError(
            "当前 Python 环境未安装 google-genai (>=3.5.0)。请运行：\n"
            "  pip install -U google-genai"
        ) from exc
    return genai.Client()


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="XLeRobot System 2 Gemini VLM Agent (Interactions API -> System 1 skills)"
    )
    parser.add_argument("instruction", help="Natural-language manipulation instruction")
    parser.add_argument("--url", default=DEFAULT_URL, help=f"Pi dashboard URL (default {DEFAULT_URL})")
    parser.add_argument("--scene", default=DEFAULT_SCENE, help=f"Calibrated scene name (default {DEFAULT_SCENE})")
    parser.add_argument("--model", default=DEFAULT_MODEL, help=f"Gemini model (default {DEFAULT_MODEL})")
    parser.add_argument("--transit-speed", type=float, default=DEFAULT_TRANSIT_SPEED)
    parser.add_argument("--approach-speed", type=float, default=DEFAULT_APPROACH_SPEED)
    parser.add_argument("--max-turns", type=int, default=4)
    parser.add_argument("--dry-run", action="store_true", help="Ask VLM and plan IK without moving robot")
    parser.add_argument("--confirm", action="store_true", help="Prompt y/N before executing each skill")
    parser.add_argument("--image", default=None, help="Optional local JPEG instead of snapping Pi head camera")
    parser.add_argument("--out", default=None, help="Directory to save before/after snapshots")
    args = parser.parse_args(argv)

    skills = RobotSkills(base_url=args.url)

    def _on_signal(signum: int, _frame: Any) -> None:
        try:
            skills.arm_stop()
            skills.base_stop()
        except Exception:
            pass
        sys.exit(128 + signum)

    signal.signal(signal.SIGINT, _on_signal)
    signal.signal(signal.SIGTERM, _on_signal)

    try:
        client = _create_genai_client()
    except RuntimeError as exc:
        print(json.dumps({"ok": False, "message": str(exc)}, ensure_ascii=False, indent=2))
        return 2

    res = run_vlm_task(
        args.instruction,
        skills=skills,
        client=client,
        model=args.model,
        scene=args.scene,
        transit_speed=args.transit_speed,
        approach_speed=args.approach_speed,
        dry_run=args.dry_run,
        confirm=args.confirm,
        max_turns=args.max_turns,
        work_dir=Path(args.out) if args.out else None,
        input_image=Path(args.image) if args.image else None,
    )
    print(json.dumps(res, ensure_ascii=False, indent=2))
    return 0 if res.get("ok") else 1


if __name__ == "__main__":
    sys.exit(main())
