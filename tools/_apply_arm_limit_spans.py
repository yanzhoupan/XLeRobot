#!/usr/bin/env python3
"""Rewrite the 12 arm joint <limit> spans from calibration/arm1.json / arm2.json.

Keeps each joint's current limit *midpoint* and sets span = measured span_deg.
Idempotent: running twice produces the same file.
"""
import json
import math
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
URDF = ROOT / 'dashboard/static/robot3d/xlerobot.urdf'

# LeRobot joint  ->  (URDF joint, calibration file)
MAP = [
    ('Rotation_L', 'shoulder_pan', 'arm1.json'),
    ('Pitch_L', 'shoulder_lift', 'arm1.json'),
    ('Elbow_L', 'elbow_flex', 'arm1.json'),
    ('Wrist_Pitch_L', 'wrist_flex', 'arm1.json'),
    ('Wrist_Roll_L', 'wrist_roll', 'arm1.json'),
    ('Jaw_L', 'gripper', 'arm1.json'),
    ('Rotation_R', 'shoulder_pan', 'arm2.json'),
    ('Pitch_R', 'shoulder_lift', 'arm2.json'),
    ('Elbow_R', 'elbow_flex', 'arm2.json'),
    ('Wrist_Pitch_R', 'wrist_flex', 'arm2.json'),
    ('Wrist_Roll_R', 'wrist_roll', 'arm2.json'),
    ('Jaw_R', 'gripper', 'arm2.json'),
]


def spans():
    out = {}
    for f in ('arm1.json', 'arm2.json'):
        doc = json.loads((ROOT / 'calibration' / f).read_text())
        for j in doc['joints']:
            out[(f, j['name'])] = float(j['span_deg'])
    return out


LIMIT_RE = re.compile(r'<limit lower="([-0-9.eE]+)" upper="([-0-9.eE]+)"')


def main(apply):
    sp = spans()
    text = URDF.read_text()
    rows = []
    for urdf_name, lerobot_name, cal_file in MAP:
        i = text.find(f'<joint name="{urdf_name}"')
        if i < 0:
            sys.exit(f'joint {urdf_name} not found')
        j = text.find('</joint>', i)
        block = text[i:j]
        m = LIMIT_RE.search(block)
        if not m:
            sys.exit(f'no <limit> in {urdf_name}')
        lo, hi = float(m.group(1)), float(m.group(2))
        mid = (lo + hi) / 2.0
        span_deg = sp[(cal_file, lerobot_name)]
        span = math.radians(span_deg)
        nlo, nhi = mid - span / 2.0, mid + span / 2.0
        old_span_deg = math.degrees(hi - lo)
        rows.append((urdf_name, cal_file, span_deg, old_span_deg, nlo, nhi))
        new_limit = f'<limit lower="{nlo:.6f}" upper="{nhi:.6f}"'
        text = text[:i] + block.replace(m.group(0), new_limit) + text[j:]
    if apply:
        URDF.write_text(text)
    w = max(len(r[0]) for r in rows)
    print(f'{"joint":{w}s}  cal      measured  old_span  new lower / upper   mid')
    for name, cf, sd, old, nlo, nhi in rows:
        print(f'{name:{w}s}  {cf:8s} {sd:7.1f}°  {old:7.2f}°  {nlo:+.6f} {nhi:+.6f}  {(nlo+nhi)/2:+.4f}')
    print('written' if apply else 'dry-run')


if __name__ == '__main__':
    main('--apply' in sys.argv)
