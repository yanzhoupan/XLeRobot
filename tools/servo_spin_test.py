#!/usr/bin/env python3
"""Verify that a single Feetech servo can rotate, without touching EEPROM.

It scans the common baud rates, finds the servo(s) on the bus, prints the
registers, then does a small guarded bidirectional move around the current
position and releases torque:

    start -> start-amp -> start -> start+amp -> start

Guards: load >= 500, tracking stall, position jump, temperature >= 55 C,
voltage outside 10-12.8 V.  A position-mode servo is required; velocity mode
is refused.  If torque is already on, it is released before the test.

Examples:
    PYTHONPATH=$PWD/tools python3 tools/servo_spin_test.py --scan-only
    PYTHONPATH=$PWD/tools python3 tools/servo_spin_test.py --yes
    PYTHONPATH=$PWD/tools python3 tools/servo_spin_test.py --port /dev/cu.usbmodemXXX --id 1 --yes
"""

from __future__ import annotations

import argparse
import sys
import time

from xlbus import Bus, ports

BAUDS = [1_000_000, 500_000, 250_000, 128_000, 115_200]
STEP, DWELL = 8, 0.02
LOAD_STOP = 500
TEMP_STOP = 55
V_MIN, V_MAX = 10.0, 12.8


def log(msg: str) -> None:
    print(msg, flush=True)


def scan_port(port: str) -> tuple[int, list[int]]:
    for baud in BAUDS:
        try:
            with Bus(port, baudrate=baud, timeout=0.08) as bus:
                ids = bus.scan()
        except Exception as exc:  # noqa: BLE001
            log(f"  baud {baud}: {type(exc).__name__}: {exc}")
            continue
        log(f"  baud {baud}: ids={ids}")
        if ids:
            return baud, ids
    return 0, []


def feedback(bus: Bus, sid: int) -> tuple[int, int, int, float, int]:
    """One 15-byte feedback block: pos, load, current, voltage, temperature."""
    frame = bus._xfer(sid, 2, [56, 15], 15)
    data = frame[5:-1]
    pos = int.from_bytes(data[0:2], "little")
    load = int.from_bytes(data[4:6], "little") & 0x3FF
    current = int.from_bytes(data[13:15], "little") & 0x7FFF
    voltage, temperature = data[6] / 10.0, data[7]
    return pos, load, current, voltage, temperature


def read_regs(bus: Bus, sid: int) -> dict:
    regs = {
        "pos": bus.read(sid, "pos", 2),
        "goal": bus.read(sid, "goal", 2),
        "homing": bus.read(sid, "homing", 2),
        "min": bus.read(sid, "min", 2),
        "max": bus.read(sid, "max", 2),
        "torque": bus.read_byte(sid, "torque"),
        "mode": bus.read_byte(sid, "mode"),
        "lock": bus.read_byte(sid, "lock"),
        "phase": bus.read_byte(sid, "phase"),
    }
    pos, load, current, voltage, temperature = feedback(bus, sid)
    regs.update(load=load, current=current, voltage=voltage, temperature=temperature)
    return regs


def move_to(bus: Bus, sid: int, target: int, label: str) -> int:
    goal = bus.read(sid, "goal", 2)
    if not 0 <= goal <= 4095:
        goal = bus.read(sid, "pos", 2)
    last_pos = goal
    last_change = time.monotonic()
    peak = 0
    deadline = time.monotonic() + abs(target - goal) / (STEP / DWELL) * 4 + 5
    while goal != target:
        delta = target - goal
        goal += max(-STEP, min(STEP, delta))
        bus.write(sid, "goal", goal, 2)
        time.sleep(DWELL)
        pos, load, current, voltage, temperature = feedback(bus, sid)
        peak = max(peak, load)
        if temperature >= TEMP_STOP:
            raise RuntimeError(f"temperature {temperature} C")
        if not V_MIN <= voltage <= V_MAX:
            raise RuntimeError(f"voltage {voltage:.1f} V")
        if load >= LOAD_STOP:
            raise RuntimeError(f"load {load}")
        if pos != last_pos:
            last_pos, last_change = pos, time.monotonic()
        elif time.monotonic() - last_change > 0.5 and abs(goal - pos) > 40:
            raise RuntimeError(f"position stalled at {pos} (goal {goal})")
        if time.monotonic() > deadline:
            raise RuntimeError("timeout")
    time.sleep(0.25)
    pos, load, current, voltage, temperature = feedback(bus, sid)
    log(f"  {label:26s} target={target:4d} actual={pos:4d} "
        f"load={load:3d} peak={peak:3d} {voltage:.1f}V {temperature}C")
    return pos


def main(argv: list[str] | None = None) -> int:
    global STEP, DWELL
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port", help="serial port; default: first /dev/cu.usbmodem*")
    parser.add_argument("--baud", type=int, default=0, help="baud rate; default: auto")
    parser.add_argument("--id", type=int, default=0, help="servo id; default: auto if exactly one")
    parser.add_argument("--amplitude", type=int, default=300,
                        help="counts to move each side of the start position (default 300)")
    parser.add_argument("--step", type=int, default=STEP)
    parser.add_argument("--dwell", type=float, default=DWELL)
    parser.add_argument("--one-direction", action="store_true",
                        help="only test the lower direction (safer near an end stop)")
    parser.add_argument("--scan-only", action="store_true", help="print registers, do not move")
    parser.add_argument("--yes", action="store_true", help="actually move (otherwise stop after reading)")
    args = parser.parse_args(argv)

    STEP, DWELL = args.step, args.dwell

    port = args.port
    if not port:
        candidates = ports()
        if not candidates:
            log("no serial port found")
            return 2
        port = candidates[0]
    log(f"port: {port}")

    if args.baud:
        baud = args.baud
        with Bus(port, baudrate=baud, timeout=0.08) as bus:
            ids = bus.scan()
    else:
        log("scanning common baud rates ...")
        baud, ids = scan_port(port)
    if not ids:
        log("NO SERVO ANSWERED (check 12 V power, wiring, and that the servo is on this bus)")
        return 2
    log(f"found ids {ids} at {baud} baud")

    sid = args.id
    if not sid:
        if len(ids) != 1:
            log(f"multiple servos on the bus ({ids}); pass --id")
            return 2
        sid = ids[0]
    if sid not in ids:
        log(f"id {sid} not in {ids}; pass --id")
        return 2

    with Bus(port, baudrate=baud, timeout=0.1) as bus:
        regs = read_regs(bus, sid)
        log(f"id {sid}: " + ", ".join(f"{k}={v}" for k, v in regs.items()))
        if regs["mode"] != 0:
            log(f"mode={regs['mode']} is not position mode; refusing to run a spin test")
            return 2

        if args.scan_only or not args.yes:
            log("read-only finished; add --yes to move this servo")
            return 0

        start = regs["pos"]
        if regs["torque"]:
            log("torque is on; releasing it before the test")
            bus.write(sid, "goal", start, 2)
            bus.write(sid, "torque", 0)
            time.sleep(0.2)
        bus.write(sid, "goal", start, 2)
        bus.write(sid, "torque", 1)
        time.sleep(0.3)

        low = max(10, start - args.amplitude)
        high = min(4085, start + args.amplitude)
        sequence = [(low, f"move to {low}")]
        sequence.append((start, "back to start"))
        if not args.one_direction:
            sequence.append((high, f"move to {high}"))
            sequence.append((start, "back to start"))

        seen = []
        try:
            for target, label in sequence:
                seen.append(move_to(bus, sid, target, label))
            log(f"RESULT: start={start}, seen={seen} -> position tracked")
        except Exception as exc:  # noqa: BLE001
            log(f"STOPPED: {exc}")
        finally:
            pos = bus.read(sid, "pos", 2)
            bus.write(sid, "goal", pos, 2)
            bus.write(sid, "torque", 0)
            time.sleep(0.2)
            log(f"torque off; final pos={bus.read(sid,'pos',2)} "
                f"torque={bus.read_byte(sid,'torque')}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
