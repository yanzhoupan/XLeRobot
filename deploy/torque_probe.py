#!/usr/bin/env python3
"""探针：确认 Feetech STS3215 的 Torque_Limit 寄存器能不能读写。

必须在 dashboard 服务停止时运行（串口是独占的）：
    sudo systemctl stop xlerobot-dashboard
    python3 /tmp/torque_probe.py
    sudo systemctl start xlerobot-dashboard

它只读一次、写回一个"保持不变"的值，不做任何运动。
"""
from __future__ import annotations

import sys
import traceback

sys.path.insert(0, "/home/andrew/robotics/XLeRobot-bringup/dashboard/.pydeps")

PORT = "/dev/xlerobot_a"          # A 板：左臂 + 头，舵机 ID 1..8
MODEL = "sts3215"


def main() -> int:
    from lerobot.motors import Motor, MotorNormMode
    from lerobot.motors.motors_bus import SerialMotorsBus

    motors = {"probe": Motor(1, MODEL, MotorNormMode.RANGE_M100_100)}
    bus = SerialMotorsBus(PORT, motors)
    bus.connect(handshake=False)
    try:
        # 1) 模型表里到底有哪些寄存器？
        table = None
        for attr in ("model_resolution", "motors_model", "_models", "model_table"):
            table = getattr(bus, attr, table)
        model = None
        for attr in ("motors_model", "model_resolution"):
            m = getattr(bus, attr, None)
            if isinstance(m, dict):
                model = m.get("probe")
                break
        print("=== 模型对象 ===", type(model).__name__)
        entries = getattr(model, "entries", None) or getattr(model, "registers", None)
        if isinstance(entries, dict):
            names = sorted(entries)
            print(f"=== 寄存器共 {len(names)} 个 ===")
            print(", ".join(names))
        else:
            print("（拿不到寄存器字典，改用逐个试探）")

        # 2) 试着读 Torque_Limit
        print("\n=== 读 Torque_Limit ===")
        try:
            value = bus.read("Torque_Limit", "probe", normalize=False)
            print("可读，当前值 =", value)
        except Exception as exc:
            print("读失败：", type(exc).__name__, exc)
            return 2

        # 3) 写回同一个值（不改动），再读一次确认可写
        print("\n=== 写回同一个值（不做任何改变）===")
        try:
            bus.write("Torque_Limit", "probe", int(value), normalize=False)
            again = bus.read("Torque_Limit", "probe", normalize=False)
            print("回读 =", again, "-> 可写 ✅" if int(again) == int(value) else "-> 值不一致 ⚠")
        except Exception as exc:
            print("写失败：", type(exc).__name__, exc)
            return 3
        return 0
    finally:
        try:
            bus.disconnect()
        except Exception:
            pass


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except SystemExit:
        raise
    except Exception:
        traceback.print_exc()
        raise SystemExit(1)
