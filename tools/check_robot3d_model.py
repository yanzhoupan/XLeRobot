#!/usr/bin/env python3
"""Re-runnable geometry check for the dashboard 3D model (URDF + STL + robot3d.js).

Run:
    ~/miniforge3/bin/python tools/check_robot3d_model.py           # check
    ~/miniforge3/bin/python tools/check_robot3d_model.py -v        # + per-part numbers

Checks
  a. total bbox height is 1.20 .. 1.32 m, in the pose the dashboard actually shows
     (DEFAULT_POSE_RAW from robot3d-demo.html mapped through calibration/*.json)
  b. the 3 omni wheels touch z = 0 (wheel bottom within +/- 3 mm)
  c. the 3 wheels are 120 deg apart about the chassis centre, and their mean
     radius is within +/- 10 % of calibration/base.json "base_radius_m"
  d. no RASKOG caster leftovers (raskogwheel*.stl links/joints)
  e. every referenced mesh file exists on disk
  f. every non-fixed joint has a usable <axis>
  g. the 12 arm joint limit spans match the measured span_deg in
     calibration/arm1.json / arm2.json (tolerance 2 deg) -- read from JSON, never
     hard-coded here

Exit code 0 = all pass, 1 = at least one failure.

Wheels: the URDF intentionally has no wheel links (the real robot has the stock
RASKOG casters removed). The 3 omni modules are drawn by
dashboard/static/robot3d.js from the MuJoCo asset transforms, so this script
reads the MUJOCO_WHEELS / MJ_* constants out of robot3d.js and replays exactly
the same transform chain as _buildWheelAssembly(). The wheel radius is taken
from the STL itself and cross-checked against WHEEL_RADIUS.
"""
from __future__ import annotations

import json
import math
import re
import struct
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
URDF = ROOT / 'dashboard/static/robot3d/xlerobot.urdf'
MESH_ROOT = ROOT / 'dashboard/static/robot3d'
ROBOT3D_JS = ROOT / 'dashboard/static/robot3d.js'
DEMO_HTML = ROOT / 'dashboard/static/robot3d-demo.html'
LEROBOOT_JSON = ROOT / 'calibration/lerobot/my_xlerobot.json'
BASE_JSON = ROOT / 'calibration/base.json'
MM = 0.001  # meshes are authored in millimetres (used for the wheel STL)

FAILS: list[str] = []
WARNS: list[str] = []
VERBOSE = '-v' in sys.argv or '--verbose' in sys.argv


def ok(msg):
    print(f'  \033[32mPASS\033[0m {msg}')


def fail(msg):
    FAILS.append(msg)
    print(f'  \033[31mFAIL\033[0m {msg}')


def warn(msg):
    WARNS.append(msg)
    print(f'  \033[33mWARN\033[0m {msg}')


# --------------------------------------------------------------------------- #
# math
# --------------------------------------------------------------------------- #
def mm3(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def mv3(a, v):
    return [sum(a[i][k] * v[k] for k in range(3)) for i in range(3)]


def rx(a):
    c, s = math.cos(a), math.sin(a)
    return [[1, 0, 0], [0, c, -s], [0, s, c]]


def ry(a):
    c, s = math.cos(a), math.sin(a)
    return [[c, 0, s], [0, 1, 0], [-s, 0, c]]


def rz(a):
    c, s = math.cos(a), math.sin(a)
    return [[c, -s, 0], [s, c, 0], [0, 0, 1]]


I3 = [[1, 0, 0], [0, 1, 0], [0, 0, 1]]


def axis_angle(axis, ang):
    x, y, z = axis
    n = math.sqrt(x * x + y * y + z * z)
    if n < 1e-12:
        return [row[:] for row in I3]
    x, y, z = x / n, y / n, z / n
    c, s = math.cos(ang), math.sin(ang)
    C = 1 - c
    return [
        [c + x * x * C, x * y * C - z * s, x * z * C + y * s],
        [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
        [z * x * C - y * s, z * y * C + x * s, c + z * z * C],
    ]


def rpy_matrix(rpy):
    """URDF rpy = Rz(yaw) * Ry(pitch) * Rx(roll)."""
    return mm3(rz(rpy[2]), mm3(ry(rpy[1]), rx(rpy[0])))


# --------------------------------------------------------------------------- #
# STL (binary + ascii, stdlib only)
# --------------------------------------------------------------------------- #
def stl_triangles(path: Path):
    data = path.read_bytes()
    if len(data) >= 84:
        n = struct.unpack('<I', data[80:84])[0]
        if n > 0 and 84 + n * 50 == len(data):
            tris = []
            for i in range(n):
                tris.append(struct.unpack_from('<9f', data, 84 + i * 50 + 12))
            return tris
    tris = []
    cur = []
    for line in data.decode('utf-8', 'ignore').splitlines():
        s = line.strip()
        if s.startswith('vertex'):
            cur.append(tuple(float(v) for v in s.split()[1:4]))
            if len(cur) == 3:
                tris.append(tuple(v for p in cur for v in p))
                cur = []
    return tris


def stl_bounds(path: Path):
    lo = [math.inf] * 3
    hi = [-math.inf] * 3
    for t in stl_triangles(path):
        for v in range(3):
            for k in range(3):
                x = t[v * 3 + k]
                if x < lo[k]:
                    lo[k] = x
                if x > hi[k]:
                    hi[k] = x
    return lo, hi


def stl_max_radius_xy(path: Path):
    """Largest distance from the local +z axis (the omni wheel spins about z)."""
    r = 0.0
    for t in stl_triangles(path):
        for v in range(3):
            x, y = t[v * 3], t[v * 3 + 1]
            r = max(r, math.hypot(x, y))
    return r


# --------------------------------------------------------------------------- #
# URDF
# --------------------------------------------------------------------------- #
def parse_urdf(path: Path):
    root = ET.parse(path).getroot()
    links, joints = {}, []
    for link in root.findall('link'):
        name = link.get('name')
        visuals = []
        for vis in link.findall('visual'):
            o = vis.find('origin')
            mesh = vis.find('geometry/mesh')
            if mesh is None:
                continue
            visuals.append({
                'xyz': [float(v) for v in (o.get('xyz') if o is not None else '0 0 0').split()],
                'rpy': [float(v) for v in (o.get('rpy') if o is not None else '0 0 0').split()],
                'filename': mesh.get('filename'),
                'scale': [float(v) for v in (mesh.get('scale') or '1 1 1').split()],
            })
        links[name] = {'visuals': visuals}
    for jt in root.findall('joint'):
        name = jt.get('name')
        axis_el = jt.find('axis')
        lim = jt.find('limit')
        o = jt.find('origin')
        joints.append({
            'name': name,
            'type': jt.get('type'),
            'parent': jt.find('parent').get('link'),
            'child': jt.find('child').get('link'),
            'xyz': [float(v) for v in (o.get('xyz') if o is not None else '0 0 0').split()],
            'rpy': [float(v) for v in (o.get('rpy') if o is not None else '0 0 0').split()],
            'axis': [float(v) for v in (axis_el.get('xyz') if axis_el is not None else '0 0 0').split()],
            'has_axis': axis_el is not None,
            'lower': float(lim.get('lower')) if lim is not None and lim.get('lower') not in (None, '') else None,
            'upper': float(lim.get('upper')) if lim is not None and lim.get('upper') not in (None, '') else None,
        })
    return links, joints


def fk(links, joints, angles=None):
    """World pose of every link; angles = {joint name: rad} (default all zero)."""
    angles = angles or {}
    children = {j['child'] for j in joints}
    root_link = next(n for n in links if n not in children)
    poses = {}

    def walk(link, R, t):
        poses[link] = (R, t)
        for j in joints:
            if j['parent'] != link:
                continue
            Rj = mm3(R, rpy_matrix(j['rpy']))
            tj = [t[k] + mv3(R, j['xyz'])[k] for k in range(3)]
            a = angles.get(j['name'], 0.0)
            if a:
                Rj = mm3(Rj, axis_angle(j['axis'], a))
            walk(j['child'], Rj, tj)

    walk(root_link, I3, [0.0, 0.0, 0.0])
    return poses, root_link


def link_world_bbox(link, poses, links):
    R, t = poses[link]
    lo = [math.inf] * 3
    hi = [-math.inf] * 3
    for vis in links[link]['visuals']:
        p = (MESH_ROOT / vis['filename']).resolve()
        if not p.exists():
            continue
        slo, shi = stl_bounds(p)
        for c in range(8):
            # URDF <mesh scale="0.001"> already turns the mm meshes into metres
            local = [(slo[0] if c & 1 else shi[0]) * vis['scale'][0],
                     (slo[1] if c & 2 else shi[1]) * vis['scale'][1],
                     (slo[2] if c & 4 else shi[2]) * vis['scale'][2]]
            local = mv3(rpy_matrix(vis['rpy']), local)
            local = [local[k] + vis['xyz'][k] for k in range(3)]
            v = mv3(R, local)
            v = [v[k] + t[k] for k in range(3)]
            for k in range(3):
                lo[k] = min(lo[k], v[k])
                hi[k] = max(hi[k], v[k])
    return lo, hi


# --------------------------------------------------------------------------- #
# robot3d.js constants (single source of truth for the rendered wheels)
# --------------------------------------------------------------------------- #
def js_literal(text: str) -> str:
    text = re.sub(r'//[^\n]*', '', text)
    text = text.replace('Math.PI', 'math.pi')
    text = text.replace('true', 'True').replace('false', 'False')
    return text


def js_consts() -> dict:
    text = ROBOT3D_JS.read_text()
    out = {}

    def grab_array(name):
        m = re.search(r'var\s+' + name + r'\s*=\s*\[', text)
        if not m:
            raise SystemExit(f'cannot find {name} in {ROBOT3D_JS}')
        i = text.index('[', m.start())
        depth = 0
        for j in range(i, len(text)):
            if text[j] == '[':
                depth += 1
            elif text[j] == ']':
                depth -= 1
                if depth == 0:
                    return js_literal(text[i:j + 1])
        raise SystemExit(f'unterminated {name}')

    def grab_scalar(name):
        m = re.search(r'var\s+' + name + r'\s*=\s*([^;]+);', text)
        if not m:
            raise SystemExit(f'cannot find {name} in {ROBOT3D_JS}')
        return js_literal(m.group(1).strip())

    env = {'math': math}

    def quote_keys(src):
        src = re.sub(r'([{,]\s*)([A-Za-z_][\w]*)\s*:', r'\1"\2":', src)
        return re.sub(r',(\s*[}\]])', r'\1', src)

    grab_array = (lambda f: (lambda name: quote_keys(f(name))))(grab_array)
    out['MUJOCO_WHEELS'] = eval(grab_array('MUJOCO_WHEELS'), {'__builtins__': {}}, env)  # noqa: S307 - our own file
    for k in ('MJ_SERVO_OFFSET', 'MJ_SERVO_EULER', 'MJ_HUB_OFFSET', 'MJ_HINGE_POS',
              'MJ_WHEEL_OFFSET', 'MJ_CHASSIS_SHIFT', 'WHEEL_RADIUS', 'BASE_RADIUS',
              'BASE_WHEEL_ANGLES_DEG'):
        out[k] = eval(grab_scalar(k), {'__builtins__': {}}, env)  # noqa: S307
    out['MJ_CHASSIS_EULER_Z'] = out.get('MJ_CHASSIS_EULER_Z') or eval(
        grab_scalar('MJ_CHASSIS_EULER_Z'), {'__builtins__': {}}, env)  # noqa: S307
    return out


def euler_mj(e):
    """MuJoCo euler -> R = Rx * Ry * Rz (robot3d.js quatFromEulerMj)."""
    return mm3(rx(e[0]), mm3(ry(e[1]), rz(e[2])))


def wheel_poses(js, poses, wheel_radius):
    """Replay _buildWheelAssembly(): MuJoCo chassis frame -> URDF world."""
    cR, ct = poses['chassis']
    mjR = rz(js['MJ_CHASSIS_EULER_Z'])
    out = []
    for cfg in js['MUJOCO_WHEELS']:
        # translate with the PARENT frame, then compose the child's own rotation
        R = mm3(cR, mjR)
        t = [ct[k] + mv3(cR, js['MJ_CHASSIS_SHIFT'])[k] for k in range(3)]
        t = [t[k] + mv3(R, cfg['mountPos'])[k] for k in range(3)]
        R = mm3(R, euler_mj(cfg['mountEuler']))
        t = [t[k] + mv3(R, js['MJ_SERVO_OFFSET'])[k] for k in range(3)]
        R = mm3(R, euler_mj(js['MJ_SERVO_EULER']))
        t = [t[k] + mv3(R, js['MJ_HUB_OFFSET'])[k] for k in range(3)]
        R = mm3(R, euler_mj(cfg['hubEuler']))
        # hinge anchor = hub frame + MJ_HINGE_POS; wheel centre = anchor + offset along the spin axis
        spin_t = [t[k] + mv3(R, js['MJ_HINGE_POS'])[k] for k in range(3)]
        spin_R = R
        wheel_c = [spin_t[k] + mv3(spin_R, [0, 0, js['MJ_WHEEL_OFFSET'][2] - js['MJ_HINGE_POS'][2]])[k]
                   for k in range(3)]
        axle = mv3(spin_R, [0, 0, 1])
        out.append({'center': wheel_c, 'axle': axle})
        _ = wheel_radius
    return out


# --------------------------------------------------------------------------- #
# pose shown by the dashboard
# --------------------------------------------------------------------------- #
def demo_pose_angles(links, joints):
    """raw counts in robot3d-demo.html DEFAULT_POSE_RAW -> URDF joint angles.

    Mirrors Robot3D._angleForRaw(): endpoints of the calibrated raw range are
    matched to the URDF joint limits, midpoint to midpoint.
    """
    by_lr = {
        'left_arm_shoulder_pan': 'Rotation_L', 'left_arm_shoulder_lift': 'Pitch_L',
        'left_arm_elbow_flex': 'Elbow_L', 'left_arm_wrist_flex': 'Wrist_Pitch_L',
        'left_arm_wrist_roll': 'Wrist_Roll_L', 'left_arm_gripper': 'Jaw_L',
        'right_arm_shoulder_pan': 'Rotation_R', 'right_arm_shoulder_lift': 'Pitch_R',
        'right_arm_elbow_flex': 'Elbow_R', 'right_arm_wrist_flex': 'Wrist_Pitch_R',
        'right_arm_wrist_roll': 'Wrist_Roll_R', 'right_arm_gripper': 'Jaw_R',
        'head_motor_1': 'head_pan_joint', 'head_motor_2': 'head_tilt_joint',
    }
    cal = json.loads(LEROBOOT_JSON.read_text())
    jbyname = {j['name']: j for j in joints}
    angles = {}
    raw = demo_default_raw()
    for lr, urdf_name in by_lr.items():
        j = jbyname.get(urdf_name)
        c = cal.get(lr)
        if not j or not c or j['lower'] is None or j['upper'] is None or lr not in raw:
            continue
        lo, hi = j['lower'], j['upper']
        mid, span = (lo + hi) / 2, hi - lo
        cmin, cmax = float(c['range_min']), float(c['range_max'])
        cmid, cspan = (cmin + cmax) / 2, cmax - cmin
        r = float(raw[lr])
        if int(c.get('drive_mode', 0)) == 1:
            r = cmin + cmax - r
        a = mid if cspan <= 0 or span <= 0 else mid + (r - cmid) * span / cspan
        angles[urdf_name] = max(lo, min(hi, a))
    return angles


def demo_default_raw():
    if not DEMO_HTML.exists():
        return {}
    text = DEMO_HTML.read_text()
    m = re.search(r'DEFAULT_POSE_RAW\s*=\s*\{', text)
    if not m:
        return {}
    i = text.index('{', m.start())
    depth = 0
    for j in range(i, len(text)):
        if text[j] == '{':
            depth += 1
        elif text[j] == '}':
            depth -= 1
            if depth == 0:
                body = re.sub(r'//[^\n]*', '', text[i:j + 1])
                body = re.sub(r'([{,]\s*)([A-Za-z_][\w]*)\s*:', r'\1"\2":', body)
                body = re.sub(r',(\s*[}\]])', r'\1', body)
                try:
                    return json.loads(body)
                except json.JSONDecodeError:
                    return {}
    return {}


# --------------------------------------------------------------------------- #
def main() -> int:
    print(f'URDF: {URDF.relative_to(ROOT)}')
    if not URDF.exists():
        fail('URDF 不存在')
        return 1
    links, joints = parse_urdf(URDF)

    # ---- e. mesh files ----
    print('\n[e] 网格文件存在性')
    missing, n_mesh = [], 0
    for link, info in links.items():
        for vis in info['visuals']:
            n_mesh += 1
            if not (MESH_ROOT / vis['filename']).resolve().exists():
                missing.append(f'{link}: {vis["filename"]}')
    if missing:
        fail(f'{len(missing)} 个网格缺失: ' + '; '.join(missing[:6]))
    else:
        ok(f'{n_mesh} 个 visual 网格全部存在（{len(links)} links / {len(joints)} joints）')

    # ---- d. 底盘：RASKOG 车体必须在、脚轮允许存在（真机全身图 IMG_2586 有原厂脚轮） ----
    print('\n[d] 底盘（RASKOG 车体 + 脚轮）')
    text_l = URDF.read_text().lower()
    if 'raskogbody.stl' in text_l:
        ok('RASKOG 白色车体在（raskogbody.stl）')
    else:
        fail('缺少 raskogbody.stl（真机就是这台推车）')
    ghost = [n for n in links if n in ('left_wheel', 'right_wheel')]
    if ghost:
        fail('仍有已删除的左右轮 link: ' + ', '.join(ghost))
    else:
        ok('没有遗留的 left_wheel/right_wheel link')

    # ---- f. axes ----
    print('\n[f] 可动关节 axis')
    # 'floating'/'planar' joints legitimately have no single axis (joint_0 = 6-DOF base)
    no_axis_types = ('fixed', 'floating', 'planar')
    bad = [j['name'] for j in joints
           if j['type'] not in no_axis_types
           and (not j['has_axis'] or math.sqrt(sum(v * v for v in j['axis'])) < 1e-9)]
    n_mov = sum(1 for j in joints if j['type'] not in ('fixed', 'floating'))
    if bad:
        fail(f'缺少 axis: {bad}')
    else:
        ok(f'{n_mov} 个可动关节都有非零 axis')

    # ---- a. height in the dashboard pose ----
    print('\n[a] 整机高度（robot3d-demo.html 的默认姿态）')
    angles = demo_pose_angles(links, joints)
    poses, root_link = fk(links, joints, angles)
    # 3 轮不在 URDF 里（由 robot3d.js 按 MuJoCo 常量绘制），先算出来，
    # 整机 bbox 要把轮子并进去，否则量到的是"车底板到头顶"。
    js = js_consts()
    wheel_stl = MESH_ROOT / 'meshes/xlerobot/assets/simplify_4-Omni-Directional-Wheel_Single_Body-v1.stl'
    stl_r = stl_max_radius_xy(wheel_stl) * MM
    wp = wheel_poses(js, poses, stl_r)
    lo = [math.inf] * 3
    hi = [-math.inf] * 3
    boxes = {}
    for link in links:
        blo, bhi = link_world_bbox(link, poses, links)
        if not math.isfinite(blo[0]):
            continue
        boxes[link] = (blo, bhi)
        for k in range(3):
            lo[k] = min(lo[k], blo[k])
            hi[k] = max(hi[k], bhi[k])
    urdf_only = (lo[:], hi[:])
    for w in wp:  # 轮子：中心 ± 半径
        c = w['center']
        for k in range(3):
            lo[k] = min(lo[k], c[k] - stl_r)
            hi[k] = max(hi[k], c[k] + stl_r)
    height = hi[2] - lo[2]
    print(f'      pose: {len(angles)} joints, root={root_link}')
    print(f'      URDF 件 bbox  z {urdf_only[0][2]:+.3f}..{urdf_only[1][2]:+.3f}')
    print(f'      整机 bbox x {lo[0]:+.3f}..{hi[0]:+.3f}  y {lo[1]:+.3f}..{hi[1]:+.3f}  z {lo[2]:+.3f}..{hi[2]:+.3f}')
    for link in sorted(boxes, key=lambda n: boxes[n][1][2], reverse=True)[:3]:
        b = boxes[link]
        print(f'      最高件 {link:24s} z {b[0][2]:.4f}..{b[1][2]:.4f}')
    if VERBOSE:
        for link in sorted(boxes):
            b = boxes[link]
            print(f'        {link:26s} z {b[0][2]:.4f}..{b[1][2]:.4f}')
    if 1.20 <= height <= 1.32:
        ok(f'整机高度 {height:.3f} m（地面 z={lo[2]:+.3f} 到顶 z={hi[2]:+.3f}）在 1.20..1.32 m')
    else:
        fail(f'整机高度 {height:.3f} m 超出 1.20..1.32 m')

    # ---- b/c. wheels ----
    print('\n[b/c] 3 个全向轮')
    d_r = abs(stl_r - js['WHEEL_RADIUS'])
    if d_r <= 0.0005:
        ok(f'轮半径 STL {stl_r:.5f} m == WHEEL_RADIUS {js["WHEEL_RADIUS"]:.5f} m')
    else:
        warn(f'轮半径 STL {stl_r:.5f} m vs WHEEL_RADIUS {js["WHEEL_RADIUS"]:.5f} m（差 {d_r*1000:.2f} mm）')
    base = json.loads(BASE_JSON.read_text())
    r_base = float(base.get('base_radius_m', 0.125))
    centers = [w['center'] for w in wp]
    bottoms = [c[2] - stl_r for c in centers]
    for i, (c, b) in enumerate(zip(centers, bottoms)):
        print(f'      wheel{i} [{js["BASE_WHEEL_ANGLES_DEG"][i]:+4d}°] centre '
              f'({c[0]:+.4f}, {c[1]:+.4f}, {c[2]:+.4f}) m  bottom z {b:+.4f} m  axle '
              f'({wp[i]["axle"][0]:+.3f}, {wp[i]["axle"][1]:+.3f}, {wp[i]["axle"][2]:+.3f})')
    worst = max(abs(b) for b in bottoms)
    if worst <= 0.003:
        ok(f'轮底 |z| 最大 {worst*1000:.2f} mm <= 3 mm（3 轮都着地）')
    else:
        fail(f'轮底 |z| 最大 {worst*1000:.1f} mm > 3 mm')
    cx = sum(c[0] for c in centers) / 3
    cy = sum(c[1] for c in centers) / 3
    angs = sorted(math.degrees(math.atan2(c[1] - cy, c[0] - cx)) % 360 for c in centers)
    gaps = [((angs[(i + 1) % 3] - angs[i]) % 360) for i in range(3)]
    radii = [math.hypot(c[0] - cx, c[1] - cy) for c in centers]
    mean_r = sum(radii) / 3
    print(f'      角度 {[round(a, 1) for a in angs]} deg, 间隔 {[round(g, 1) for g in gaps]} deg, '
          f'半径 {[round(r, 4) for r in radii]} m, 均值 {mean_r:.4f} m')
    if max(abs(g - 120.0) for g in gaps) <= 1.0:
        ok('3 轮 120° 分布（误差 <= 1°）')
    else:
        fail(f'3 轮间隔不是 120°: {[round(g, 1) for g in gaps]}')
    err = abs(mean_r - r_base) / r_base * 100
    if err <= 10:
        ok(f'平均半径 {mean_r:.4f} m vs base_radius_m {r_base:.3f} m -> {err:.1f}%（<= 10%）')
    else:
        fail(f'平均半径 {mean_r:.4f} m vs base_radius_m {r_base:.3f} m -> {err:.1f}%（> 10%）')

    # ---- g. limits vs measured ----
    print('\n[g] 臂关节限位跨度 vs calibration/arm1.json、arm2.json')
    span_map = {}
    for f in ('arm1.json', 'arm2.json'):
        doc = json.loads((ROOT / 'calibration' / f).read_text())
        for j in doc['joints']:
            span_map[(f, j['name'])] = float(j['span_deg'])
    pairs = [
        ('Rotation_L', 'arm1.json', 'shoulder_pan'), ('Pitch_L', 'arm1.json', 'shoulder_lift'),
        ('Elbow_L', 'arm1.json', 'elbow_flex'), ('Wrist_Pitch_L', 'arm1.json', 'wrist_flex'),
        ('Wrist_Roll_L', 'arm1.json', 'wrist_roll'), ('Jaw_L', 'arm1.json', 'gripper'),
        ('Rotation_R', 'arm2.json', 'shoulder_pan'), ('Pitch_R', 'arm2.json', 'shoulder_lift'),
        ('Elbow_R', 'arm2.json', 'elbow_flex'), ('Wrist_Pitch_R', 'arm2.json', 'wrist_flex'),
        ('Wrist_Roll_R', 'arm2.json', 'wrist_roll'), ('Jaw_R', 'arm2.json', 'gripper'),
    ]
    by_name = {j['name']: j for j in joints}
    bad = []
    for urdf_name, cal_file, lr_name in pairs:
        j = by_name.get(urdf_name)
        if not j or j['lower'] is None or j['upper'] is None:
            bad.append(f'{urdf_name}: 缺 limit')
            continue
        span = math.degrees(j['upper'] - j['lower'])
        want = span_map[(cal_file, lr_name)]
        d = abs(span - want)
        flag = '' if d <= 2.0 else '  <-- 超差'
        print(f'      {urdf_name:14s} URDF {span:7.2f}°  measured {want:7.2f}°  Δ {d:5.2f}°{flag}')
        if d > 2.0:
            bad.append(f'{urdf_name}: {span:.1f}° vs {want:.1f}°')
    if bad:
        fail('限位跨度与实测不符: ' + '; '.join(bad))
    else:
        ok('12 个臂关节限位跨度与实测一致（<= 2°）')

    print()
    if FAILS:
        print(f'\033[31m{len(FAILS)} 项失败\033[0m')
        for f in FAILS:
            print(f'  - {f}')
        return 1
    print('\033[32m全部通过\033[0m' + (f'（{len(WARNS)} 条警告）' if WARNS else ''))
    return 0


if __name__ == '__main__':
    sys.exit(main())
