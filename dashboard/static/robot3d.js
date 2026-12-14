/*!
 * robot3d.js — XLeRobot URDF + STL 3D 姿态查看器
 * ------------------------------------------------------------------
 * 依赖：three.js UMD (r160)，不依赖任何 addons（OrbitControls/STLLoader 均自写）。
 *
 * 用法（契约见 dashboard/CALIBRATION_3D_PLAN.md 第 2 节）：
 *
 *   <script src="/static/vendor/three.min.js"></script>
 *   <script src="/static/robot3d.js"></script>
 *   <script>
 *     const viewer = new Robot3D({ container: el, baseUrl: "/static/robot3d" });
 *     await viewer.init();
 *     viewer.setJoints({ left_arm_elbow_flex: 1533, ... }); // LeRobot raw 值
 *     viewer.selectJoint("left_arm_elbow_flex");             // 高亮 + 活动范围弧
 *     viewer.onSelect((name) => { ... });                    // 点击模型里的关节回调
 *     viewer.resize();
 *   </script>
 *
 * 额外 API（非契约，方便 UI/调试）：
 *   viewer.getAngle(name) -> 弧度 | null
 *   viewer.getSelection() -> LeRobot 关节名 | null
 *   viewer.resetView() / viewer.clearSelection() / viewer.dispose()
 *   viewer.focusJoint(name, {instant}) -> 平滑/立即聚焦某关节
 *   viewer.setFraming('upper'|'full') / viewer.getFraming() / viewer.autoFocus = false
 *   new Robot3D({container, baseUrl, framing:'upper', autoFocus:true})
 *
 * v2（QA §6 修复）：
 * - 默认取景改为“上半身”（双臂+头部 bbox），resetView() 回到该视角；setFraming('full') 可看整机
 * - 选中高亮增强：选中件亮橙 + 强 emissive + x-ray 覆盖层（被遮挡也能看到），其余连杆降饱和压暗
 * - 活动范围弧改为粗 tube + 端点刻度 + 锥形指针（原 1px 虚线在 557x378 画布不可见）
 * - 新增 focusJoint(name,{instant}) 与 autoFocus（默认开；用户手动 orbit 后不再自动抢焦点）
 *
 * v2.1（task-14）：补 3 轮全向底盘（MuJoCo 资产：全向轮 + ST3215 舵机 + 轮毂 + 电机支架）
 * - 3 轮 120° 分布于车盘下方、轮底贴地；URDF 没有对应 visual，故直接挂在 URDF chassis 坐标系
 * - API：setWheelSpeeds([w150,w-90,w30]) / getWheelSpeeds() / setBaseVelocity(vx,vy,omega)
 *        / setWheelAngles([a1,a2,a3])（调试截图用）/ getBaseGeometry()
 * - 映射：MuJoCo chassis（世界 z=0.035, Rz+90°）→ URDF chassis（世界 z=0.38, 无旋转），
 *         p_urdf = Rz(90°)·p_mj + (0,0,-0.345)，euler 按 MuJoCo XYZ 内旋 Rx·Ry·Rz 还原
 *   Robot3D.DEFAULT_CALIBRATION / Robot3D.LEROBOT_TO_URDF
 *
 * 说明：
 * - URDF 里关节名是 CAD 名（Rotation_L/Pitch_L/...），本模块负责映射到 LeRobot 名。
 * - raw→角度使用“端点匹配法”：angle = urdf_mid + (raw - cal_mid) * urdf_span / cal_span
 * - 轮子关节是 continuous，仅作装饰（base_back_wheel 在 URDF 中没有对应关节）。
 * ------------------------------------------------------------------
 */
(function (global) {
  'use strict';

  var THREE = global.THREE;

  /* ================================================================
   * 1. 名称映射 & 内置标定 fallback
   * ================================================================ */

  // LeRobot 关节名 -> URDF 关节名
  var LEROBOT_TO_URDF = {
    left_arm_shoulder_pan: 'Rotation_L',
    left_arm_shoulder_lift: 'Pitch_L',
    left_arm_elbow_flex: 'Elbow_L',
    left_arm_wrist_flex: 'Wrist_Pitch_L',
    left_arm_wrist_roll: 'Wrist_Roll_L',
    left_arm_gripper: 'Jaw_L',

    right_arm_shoulder_pan: 'Rotation_R',
    right_arm_shoulder_lift: 'Pitch_R',
    right_arm_elbow_flex: 'Elbow_R',
    right_arm_wrist_flex: 'Wrist_Pitch_R',
    right_arm_wrist_roll: 'Wrist_Roll_R',
    right_arm_gripper: 'Jaw_R',

    head_motor_1: 'head_pan_joint',
    head_motor_2: 'head_tilt_joint',

    // 轮子：3 个全向轮模块的自转不是 URDF joint（URDF 里没有轮子 link），
    // robot3d.js 在 _buildWheelAssembly() 里按 MuJoCo 资产搭出来，并注册 3 个
    // 同名虚拟关节（omni_wheel_*_spin），所以这里可以安全映射；顺序与
    // calibration/base.json 的 angles_deg [150, -90, 30] 一致。
    base_left_wheel: 'omni_wheel_150_spin',
    base_back_wheel: 'omni_wheel_m90_spin',
    base_right_wheel: 'omni_wheel_30_spin'
  };

  // URDF 关节名 -> LeRobot 关节名（反查）
  var URDF_TO_LEROBOT = {};
  Object.keys(LEROBOT_TO_URDF).forEach(function (lr) {
    var u = LEROBOT_TO_URDF[lr];
    if (u) URDF_TO_LEROBOT[u] = lr;
  });

  // 与 calibration/lerobot/my_xlerobot.json 保持一致的 fallback（demo / 独立使用）
  var DEFAULT_CALIBRATION = {
    left_arm_shoulder_pan: { id: 1, drive_mode: 0, homing_offset: -1100, range_min: 0, range_max: 2680 },
    left_arm_shoulder_lift: { id: 2, drive_mode: 0, homing_offset: -1466, range_min: 30, range_max: 2430 },
    left_arm_elbow_flex: { id: 3, drive_mode: 0, homing_offset: -864, range_min: 0, range_max: 2221 },
    left_arm_wrist_flex: { id: 4, drive_mode: 0, homing_offset: -1372, range_min: 45, range_max: 2380 },
    left_arm_wrist_roll: { id: 5, drive_mode: 0, homing_offset: 651, range_min: 60, range_max: 3800 },
    left_arm_gripper: { id: 6, drive_mode: 0, homing_offset: -327, range_min: 25, range_max: 1486 },
    head_motor_1: { id: 7, drive_mode: 0, homing_offset: -1613, range_min: 209, range_max: 3069 },
    head_motor_2: { id: 8, drive_mode: 0, homing_offset: 1794, range_min: 400, range_max: 2820 },

    right_arm_shoulder_pan: { id: 1, drive_mode: 0, homing_offset: -1390, range_min: 33, range_max: 2778 },
    right_arm_shoulder_lift: { id: 2, drive_mode: 0, homing_offset: -1758, range_min: 28, range_max: 2375 },
    right_arm_elbow_flex: { id: 3, drive_mode: 0, homing_offset: 642, range_min: 50, range_max: 2285 },
    right_arm_wrist_flex: { id: 4, drive_mode: 0, homing_offset: -1445, range_min: 100, range_max: 2527 },
    right_arm_wrist_roll: { id: 5, drive_mode: 0, homing_offset: -661, range_min: 60, range_max: 3900 },
    right_arm_gripper: { id: 6, drive_mode: 0, homing_offset: -1112, range_min: 12, range_max: 1487 },

    base_left_wheel: { id: 7, drive_mode: 0, homing_offset: 0, range_min: 0, range_max: 4095 },
    base_back_wheel: { id: 8, drive_mode: 0, homing_offset: 0, range_min: 0, range_max: 4095 },
    base_right_wheel: { id: 9, drive_mode: 0, homing_offset: 0, range_min: 0, range_max: 4095 }
  };

  // 活动范围弧半径（米，关节自身坐标系）。比 v1 明显加大，保证 557x378 画布可辨认。
  var ARC_RADIUS = {
    Rotation_L: 0.16, Pitch_L: 0.15, Elbow_L: 0.14,
    Wrist_Pitch_L: 0.12, Wrist_Roll_L: 0.10, Jaw_L: 0.075,
    Rotation_R: 0.16, Pitch_R: 0.15, Elbow_R: 0.14,
    Wrist_Pitch_R: 0.12, Wrist_Roll_R: 0.10, Jaw_R: 0.075,
    head_pan_joint: 0.055, head_tilt_joint: 0.045
  };

  // 聚焦（focusJoint）时的相机距离（米）；建关节/部件尺寸给值。
  var FOCUS_DIST = {
    Rotation_L: 0.78, Pitch_L: 0.72, Elbow_L: 0.64,
    Wrist_Pitch_L: 0.52, Wrist_Roll_L: 0.46, Jaw_L: 0.40,
    Rotation_R: 0.78, Pitch_R: 0.72, Elbow_R: 0.64,
    Wrist_Pitch_R: 0.52, Wrist_Roll_R: 0.46, Jaw_R: 0.40,
    head_pan_joint: 0.70, head_tilt_joint: 0.58
  };

  // “上半身”取景包含的 link（双臂 + 头部 + 肩座；不含 RASKOG 底盘下部）
  var UPPER_BODY_PREFIXES = [
    'Base', 'Rotation_Pitch', 'Upper_Arm', 'Lower_Arm',
    'Wrist_Pitch_Roll', 'Fixed_Jaw', 'Moving_Jaw',
    'Right_Arm_Camera', 'Left_Arm_Camera',
    'top_base_link', 'head_'
  ];
  function isUpperBodyLink(name) {
    if (!name) return false;
    for (var i = 0; i < UPPER_BODY_PREFIXES.length; i++) {
      var p = UPPER_BODY_PREFIXES[i];
      if (name === p || name.indexOf(p + '_') === 0) return true;
    }
    return false;
  }

  // ---------------- 3 轮全向底盘（MuJoCo 资产） ----------------
  // 资产：simulation/mujoco/assets/*.stl（毫米制），已复制到 robot3d/meshes/xlerobot/assets/
  var WHEEL_ASSET_DIR = 'meshes/xlerobot/assets/';
  var WHEEL_FILES = {
    wheel: WHEEL_ASSET_DIR + 'simplify_4-Omni-Directional-Wheel_Single_Body-v1.stl',
    servo: WHEEL_ASSET_DIR + 'ST3215_Servo_Motor-v1.stl',
    hub: WHEEL_ASSET_DIR + '3_8-Hex-Bore-Plastic-VersaHub-217-5828-v2.stl',
    mount: WHEEL_ASSET_DIR + 'drive_motor_mount-v4.stl'
  };
  var WHEEL_RADIUS = 0.050786;    // 全向轮半径（模型实测 50.786 mm）
  var BASE_RADIUS = 0.125;        // calibration/base.json: base_radius
  // calibration/base.json: angles [150, -90, 30]°（URDF chassis 系，从 +x 逆时针）
  var BASE_WHEEL_ANGLES_DEG = [150, -90, 30];

  // MuJoCo xlerobot.xml 中 3 组轮组的 pos/euler（米/弧度；euler 为 MuJoCo 默认 XYZ 内旋）
  // 对应 body: drive_motor_mount-v4-1/2/3 → ST3215 → VersaHub → Omni wheel
  var MUJOCO_WHEELS = [
    {   // drive_motor_mount-v4-1（对应 base.json 150°）
      mountPos: [-0.06763728633687423, 0.06284878357844971, 0.002],
      mountEuler: [0, 0, 2.617993877991494],
      hubEuler: [-Math.PI / 2, 0, Math.PI / 2],
      wheelEuler: [-Math.PI, 0, -Math.PI / 12]
    },
    {   // drive_motor_mount-v4-3（对应 base.json -90°）
      mountPos: [-0.020610000007450578, -0.09, 0.002],
      mountEuler: [0, 0, -Math.PI / 2],
      hubEuler: [-Math.PI / 2, 0, Math.PI],
      wheelEuler: [-Math.PI, 0, -Math.PI / 12]
    },
    {   // drive_motor_mount-v4-2（对应 base.json 30°）
      mountPos: [0.08824728634432479, 0.027151216421550314, 0.002],
      mountEuler: [0, 0, 0.5235987755982997],
      hubEuler: [-Math.PI / 2, 0, 0],
      wheelEuler: [-Math.PI, 0, 7 * Math.PI / 12]
    }
  ];
  var MJ_SERVO_OFFSET = [0.0096, -0.00489, 0.01436];
  var MJ_SERVO_EULER = [0, 0, -Math.PI / 2];
  var MJ_HUB_OFFSET = [-0.0255, 0.0111875, 0];
  var MJ_HINGE_POS = [0, 0, -0.0015875];
  var MJ_WHEEL_OFFSET = [0, 0, 0.0174625];
  // MuJoCo chassis（世界 z=0.035，绕 z +90°）→ URDF chassis（世界 z=0.38，无旋转）
  // 同步 RASKOG 车体相对上装前移 -0.180 m（使空篮子在双臂前方 -X、轮组居中在车体正下方）
  var MJ_CHASSIS_SHIFT = [-0.180, 0, -0.345];
  var MJ_CHASSIS_EULER_Z = Math.PI / 2;

  // 高亮配色：选中件亮橙（强 emissive），其余件降饱和压暗
  var COLOR_HIGHLIGHT = 0xff8a24;
  var COLOR_HIGHLIGHT_EMISSIVE = 0xff5a00;
  var COLOR_DIM = 0x2b3440;
  var ARC_COLOR = 0xffb64a;
  var ARC_TICK_COLOR = 0xffe0a8;
  var NEEDLE_COLOR = 0x35d6ff;

  /* ================================================================
   * 2. 小工具
   * ================================================================ */

  function isNum(v) { return typeof v === 'number' && isFinite(v); }
  function clamp(v, lo, hi) { return v < lo ? lo : (v > hi ? hi : v); }

  function parseNums(str) {
    if (!str) return null;
    var parts = String(str).trim().split(/\s+/);
    var out = [];
    for (var i = 0; i < parts.length; i++) {
      var v = parseFloat(parts[i]);
      if (!isFinite(v)) return null;
      out.push(v);
    }
    return out;
  }

  function vec3(str, def) {
    var a = parseNums(str);
    if (!a || a.length < 3) return def.slice();
    return [a[0], a[1], a[2]];
  }

  // MuJoCo euler（默认 XYZ 内旋顺序）→ 四元数：R = Rx(rx) * Ry(ry) * Rz(rz)
  function quatFromEulerMj(e) {
    var qx = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), e[0] || 0);
    var qy = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), e[1] || 0);
    var qz = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), e[2] || 0);
    return qx.multiply(qy).multiply(qz); // q = qx * qy * qz
  }

  // URDF rpy = Rz(yaw) * Ry(pitch) * Rx(roll)
  function quatFromRpy(rpy) {
    var qx = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), rpy[0]);
    var qy = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), rpy[1]);
    var qz = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), rpy[2]);
    return qz.multiply(qy).multiply(qx); // q = qz * qy * qx
  }

  function isMovableType(t) { return t === 'revolute' || t === 'continuous'; }

  // 用圆柱表示一段“粗线”/箭头（WebGL 线宽固定 1px，粗线一律用几何体）
  function makeRod(a, b, radius, material) {
    var dir = new THREE.Vector3().subVectors(b, a);
    var len = Math.max(dir.length(), 1e-6);
    dir.normalize();
    var geom = new THREE.CylinderGeometry(radius, radius, len, 8, 1, false);
    var mesh = new THREE.Mesh(geom, material);
    mesh.position.copy(a).addScaledVector(dir, len * 0.5);
    mesh.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dir);
    mesh.frustumCulled = false;
    return mesh;
  }

  function joinUrl(base, rel) {
    if (/^https?:\/\//i.test(rel)) return rel;
    return String(base).replace(/\/+$/, '') + '/' + String(rel).replace(/^\/+/, '');
  }

  function fetchOk(url) {
    return fetch(url, { credentials: 'same-origin', cache: 'no-cache' }).then(function (res) {
      if (!res.ok) throw new Error('请求失败 ' + res.status + ' ' + res.statusText + ' @ ' + url);
      return res;
    });
  }

  /* ================================================================
   * 3. STL 解析（二进制为主，兼容 ASCII）
   * ================================================================ */

  function stlToGeometry(buffer) {
    var view = new DataView(buffer);
    // 二进制 STL：80 字节 header + uint32 三角形数 + n*50 字节
    if (buffer.byteLength >= 84) {
      var count = view.getUint32(80, true);
      if (count > 0 && buffer.byteLength === 84 + count * 50) {
        return binaryStlToGeometry(view, count);
      }
    }
    // ASCII fallback（"solid ... facet normal ... vertex ..."）
    if (buffer.byteLength > 0) {
      var text = new TextDecoder ? new TextDecoder('utf-8').decode(buffer) : '';
      if (text && /facet\s+normal/i.test(text)) return asciiStlToGeometry(text);
    }
    throw new Error('无法识别的 STL 格式（既不是合法二进制，也不是 ASCII）');
  }

  function binaryStlToGeometry(view, count) {
    var positions = new Float32Array(count * 9);
    var offset = 84;
    var p = 0;
    for (var i = 0; i < count; i++) {
      offset += 12; // 跳过 facet normal
      for (var v = 0; v < 3; v++) {
        positions[p++] = view.getFloat32(offset, true);
        positions[p++] = view.getFloat32(offset + 4, true);
        positions[p++] = view.getFloat32(offset + 8, true);
        offset += 12;
      }
      offset += 2; // 跳过 attribute byte count
    }
    var geom = new THREE.BufferGeometry();
    geom.setAttribute('position', new THREE.BufferAttribute(positions, 3));
    geom.computeVertexNormals(); // 非索引 + per-vertex => 面法线（flat shading）
    return geom;
  }

  function asciiStlToGeometry(text) {
    var values = [];
    var re = /vertex\s+([-+0-9.eE]+)\s+([-+0-9.eE]+)\s+([-+0-9.eE]+)/g;
    var m;
    while ((m = re.exec(text)) !== null) {
      values.push(parseFloat(m[1]), parseFloat(m[2]), parseFloat(m[3]));
    }
    if (values.length < 9) throw new Error('ASCII STL 中没有解析到三角形');
    var positions = new Float32Array(values.length - (values.length % 9));
    for (var i = 0; i < positions.length; i++) positions[i] = values[i];
    var geom = new THREE.BufferGeometry();
    geom.setAttribute('position', new THREE.BufferAttribute(positions, 3));
    geom.computeVertexNormals();
    return geom;
  }

  /* ================================================================
   * 4. URDF 解析
   * ================================================================ */

  function parseURDF(xmlText) {
    var parser = new DOMParser();
    var doc = parser.parseFromString(xmlText, 'application/xml');
    var parserError = doc.getElementsByTagName('parsererror')[0];
    if (parserError) throw new Error('URDF XML 解析失败：' + parserError.textContent);

    var links = {};
    var linkEls = doc.getElementsByTagName('link');
    for (var i = 0; i < linkEls.length; i++) {
      var linkEl = linkEls[i];
      var name = linkEl.getAttribute('name');
      if (!name) continue;
      var visuals = [];
      var visualEls = linkEl.getElementsByTagName('visual');
      for (var v = 0; v < visualEls.length; v++) {
        var visualEl = visualEls[v];
        var meshEl = visualEl.getElementsByTagName('mesh')[0];
        if (!meshEl) continue; // 只渲染 mesh；box/sphere 等 collision-only 几何忽略
        var originEl = null;
        for (var c = 0; c < visualEl.children.length; c++) {
          if (visualEl.children[c].tagName === 'origin') { originEl = visualEl.children[c]; break; }
        }
        var color = [0.62, 0.66, 0.72, 1.0];
        var colorEl = visualEl.getElementsByTagName('color')[0];
        if (colorEl && colorEl.getAttribute('rgba')) {
          var rgba = parseNums(colorEl.getAttribute('rgba'));
          if (rgba && rgba.length >= 3) color = [rgba[0], rgba[1], rgba[2], rgba.length > 3 ? rgba[3] : 1];
        }
        visuals.push({
          filename: meshEl.getAttribute('filename'),
          scale: vec3(meshEl.getAttribute('scale'), [1, 1, 1]),
          origin: {
            xyz: vec3(originEl && originEl.getAttribute('xyz'), [0, 0, 0]),
            rpy: vec3(originEl && originEl.getAttribute('rpy'), [0, 0, 0])
          },
          color: color
        });
      }
      links[name] = { name: name, visuals: visuals, parentJoint: null };
    }

    var joints = [];
    var jointEls = doc.getElementsByTagName('joint');
    for (var j = 0; j < jointEls.length; j++) {
      var jointEl = jointEls[j];
      var jname = jointEl.getAttribute('name');
      if (!jname) continue;
      var originEl2 = null;
      var axisEl = null;
      var limitEl = null;
      for (var c2 = 0; c2 < jointEl.children.length; c2++) {
        var tag = jointEl.children[c2].tagName;
        if (tag === 'origin') originEl2 = jointEl.children[c2];
        else if (tag === 'axis') axisEl = jointEl.children[c2];
        else if (tag === 'limit') limitEl = jointEl.children[c2];
      }
      var parentEl = jointEl.getElementsByTagName('parent')[0];
      var childEl = jointEl.getElementsByTagName('child')[0];
      if (!parentEl || !childEl) continue;
      var type = jointEl.getAttribute('type') || 'fixed';
      var lower = limitEl ? parseFloat(limitEl.getAttribute('lower')) : NaN;
      var upper = limitEl ? parseFloat(limitEl.getAttribute('upper')) : NaN;
      if (type === 'continuous') { lower = -Math.PI; upper = Math.PI; }
      // URDF 的 <axis> 用 xyz 属性（不是 axis）；旧代码读错导致所有关节都退化成 [1,0,0]。
      var axis = vec3(axisEl && (axisEl.getAttribute('xyz') || axisEl.getAttribute('axis')), [1, 0, 0]);
      joints.push({
        name: jname,
        type: type,
        parent: parentEl.getAttribute('link'),
        child: childEl.getAttribute('link'),
        origin: {
          xyz: vec3(originEl2 && originEl2.getAttribute('xyz'), [0, 0, 0]),
          rpy: vec3(originEl2 && originEl2.getAttribute('rpy'), [0, 0, 0])
        },
        axis: axis,
        lower: lower,
        upper: upper,
        movable: isMovableType(type),
        lrName: URDF_TO_LEROBOT[jname] || null
      });
    }

    // 建立 parentJoint 反查 + 找 root link
    var childLinks = {};
    joints.forEach(function (jt) {
      childLinks[jt.child] = true;
      if (links[jt.child]) links[jt.child].parentJoint = jt;
    });
    var rootLink = null;
    Object.keys(links).forEach(function (ln) { if (!childLinks[ln]) rootLink = ln; });
    if (!rootLink) throw new Error('URDF 中找不到根 link');

    return { links: links, joints: joints, rootLink: rootLink };
  }

  /* ================================================================
   * 5. Robot3D
   * ================================================================ */

  function Robot3D(opts) {
    opts = opts || {};
    var container = opts.container;
    if (typeof container === 'string') container = document.querySelector(container);
    if (!container) throw new Error('Robot3D: 需要 opts.container（DOM 元素或选择器）');
    if (!THREE) throw new Error('Robot3D: 未找到 THREE，请先加载 three.min.js');

    this.container = container;
    this.baseUrl = opts.baseUrl || defaultBaseUrl();
    this._trim = {};
    if (Robot3D._viewers && Robot3D._viewers.indexOf(this) < 0) Robot3D._viewers.push(this);
    this.calibration = {};
    Object.keys(DEFAULT_CALIBRATION).forEach(function (k) {
      var c = DEFAULT_CALIBRATION[k];
      this.calibration[k] = {
        drive_mode: c.drive_mode || 0,
        range_min: c.range_min,
        range_max: c.range_max
      };
    }, this);

    this._ready = false;
    this._initPromise = null;
    this._selectCallbacks = [];
    this._pendingJoints = null;
    this._pendingStatus = null;
    this._jointStatus = null;
    this._meshStatus = {};
    this._warned = {};
    this._warnings = [];

    // 3 轮全向底盘状态
    this._wheels = [];
    this._wheelSpeeds = [0, 0, 0];
    this._wheelAnim = 0;
    this._wheelLastTime = 0;

    // 取景模式：'upper'（默认，双臂+头部取景）/ 'full'（整机）
    this._framing = (opts.framing === 'full' || opts.framing === 'base') ? opts.framing : 'upper';
    // 选中关节时是否自动聚焦（用户手动 orbit 后不再抢焦点）
    this.autoFocus = opts.autoFocus === undefined ? true : !!opts.autoFocus;
    this._manualOrbit = false;
    this._focusAnim = null;
    this._selectionGhosts = [];
    this._ghostMat = null;
    this._homeTheta = -0.55;
    this._homePhi = 1.04;
    this._upperBox = null;
    this._upperCenter = null;
    this._upperRadius = 0;
    this._hadRealSize = false;
    // 默认姿态：null = 标定 range 中点；也可传 {lerobotName: raw}
    this._defaultPose = opts.defaultPose && typeof opts.defaultPose === 'object'
      ? Object.assign({}, opts.defaultPose) : null;
    this._defaultRawValues = null;

    // 场景对象（init 时创建）
    this.scene = null;
    this.camera = null;
    this.renderer = null;
    this._rafId = 0;
    this._needResize = true;

    // 模型结构
    this._urdf = null;
    this._linkNodes = {};
    this._linkParentJoint = {};
    this._joints = [];        // 全部关节（含 fixed）
    this._movableJoints = []; // 可动关节
    this._jointByName = {};
    this._pickMeshes = [];
    this._modelRoot = null;
    this._geometryCache = {};
    this._bbox = null;
    this._assemblyCache = {};
    this._selected = null;
    this._selectedMeshes = [];

    // orbit 状态
    this._target = new THREE.Vector3(0, 0.5, 0);
    this._dist = 2;
    this._theta = 0.68;
    this._phi = 1.14;
    this._minDist = 0.2;
    this._maxDist = 8;
    this._pointers = {};
    this._drag = null;
    this._pinch = null;
    this._raycaster = new THREE.Raycaster();
    this._ndc = new THREE.Vector2();

    // 事件绑定（保留引用便于 dispose）
    this._bound = {
      pointerdown: this._onPointerDown.bind(this),
      pointermove: this._onPointerMove.bind(this),
      pointerup: this._onPointerUp.bind(this),
      pointercancel: this._onPointerUp.bind(this),
      wheel: this._onWheel.bind(this),
      contextmenu: function (e) { e.preventDefault(); },
      keydown: null
    };
  }

  function defaultBaseUrl() {
    // 默认按脚本自身位置推导，兼容 /static/robot3d.js 与 /robot3d.js 两种部署
    try {
      var script = document.currentScript;
      if (script && script.src) {
        return script.src.replace(/\/[^/]*$/, '') + '/robot3d';
      }
    } catch (e) { /* ignore */ }
    return '/static/robot3d';
  }

  /* ---------------- 5.1 init ---------------- */

  Robot3D.prototype.init = function (opts) {
    var self = this;
    opts = opts || {};
    if (opts.baseUrl) this.baseUrl = opts.baseUrl;
    if (opts.container) {
      var c = typeof opts.container === 'string' ? document.querySelector(opts.container) : opts.container;
      if (c) this.container = c;
    }
    if (opts.onProgress) this._onProgress = opts.onProgress;
    if (opts.autoFocus !== undefined) this.autoFocus = !!opts.autoFocus;
    if (opts.defaultPose && typeof opts.defaultPose === 'object') {
      this._defaultPose = Object.assign({}, opts.defaultPose);
    }
    if (opts.framing === 'full' || opts.framing === 'upper' || opts.framing === 'base') this._framing = opts.framing;
    if (opts.calibration) {
      // 允许传对象（{name:{range_min,range_max,...}}）或 JSON 文件 URL
      if (typeof opts.calibration === 'string') {
        this._initPromise = (this._initPromise || Promise.resolve())
          .then(function () { return fetchOk(opts.calibration).then(function (r) { return r.json(); }); })
          .then(function (data) { self._mergeCalibration(data); return self._initAsync(); });
        return this._initPromise;
      }
      this._mergeCalibration(opts.calibration);
    }
    if (!this._initPromise) this._initPromise = this._initAsync();
    return this._initPromise;
  };

  Robot3D.prototype._mergeCalibration = function (data) {
    if (!data || typeof data !== 'object') return;
    var self = this;
    Object.keys(data).forEach(function (name) {
      var src = data[name];
      if (!src || typeof src !== 'object') return;
      var rangeMin = src.range_min;
      var rangeMax = src.range_max;
      if (!isNum(rangeMin) && src.range && src.range.length >= 2) {
        rangeMin = src.range[0]; rangeMax = src.range[1];
      }
      if (!isNum(rangeMin) && isNum(src.min)) { rangeMin = src.min; rangeMax = src.max; }
      var merged = self.calibration[name] || {};
      self.calibration[name] = {
        drive_mode: isNum(Number(src.drive_mode)) ? Number(src.drive_mode) : (merged.drive_mode || 0),
        range_min: isNum(rangeMin) ? rangeMin : (merged.range_min !== undefined ? merged.range_min : 0),
        range_max: isNum(rangeMax) ? rangeMax : (merged.range_max !== undefined ? merged.range_max : 4095)
      };
    });
  };

  Robot3D.prototype._initAsync = function () {
    var self = this;
    if (this._ready) return Promise.resolve(this);
    if (!THREE) return Promise.reject(new Error('Robot3D: THREE 未加载'));

    this._progress(0, 1, '加载 URDF');
    return fetchOk(joinUrl(this.baseUrl, 'xlerobot.urdf'))
      .then(function (res) { return res.text(); })
      .then(function (text) {
        self._urdf = parseURDF(text);
        var meshNames = [];
        Object.keys(self._urdf.links).forEach(function (ln) {
          self._urdf.links[ln].visuals.forEach(function (v) {
            if (v.filename && meshNames.indexOf(v.filename) < 0) meshNames.push(v.filename);
          });
        });
        // 追加 3 轮全向底盘资产（URDF 里没有，来自 MuJoCo）
        Object.keys(WHEEL_FILES).forEach(function (k) {
          var f = WHEEL_FILES[k];
          if (meshNames.indexOf(f) < 0) meshNames.push(f);
        });
        self._meshNames = meshNames;
        self._progress(0, meshNames.length, '解析 URDF：' + meshNames.length + ' 个网格（含底盘轮组）');

        var loaded = 0;
        var failures = [];
        return Promise.all(meshNames.map(function (filename) {
          return fetchOk(joinUrl(self.baseUrl, filename))
            .then(function (res) { return res.arrayBuffer(); })
            .then(function (buf) {
              self._geometryCache[filename] = stlToGeometry(buf);
            })
            .catch(function (err) {
              failures.push(filename + ': ' + err.message);
            })
            .then(function () {
              loaded++;
              self._progress(loaded, meshNames.length, '加载网格 ' + loaded + '/' + meshNames.length);
            });
        })).then(function () {
          if (failures.length) {
            self._warnings.push.apply(self._warnings, failures);
            if (failures.length === meshNames.length) {
              throw new Error('全部 STL 加载失败：\n' + failures.join('\n'));
            }
            if (global.console && console.warn) {
              console.warn('[Robot3D] 部分网格加载失败（已跳过）：\n' + failures.join('\n'));
            }
          }
          // 目视对齐表：在 _buildScene() 之前加载，确保默认姿态和 bbox 取景从首帧就生效
          try {
            self._trim = {};
            var savedTrim = Robot3D.loadTrim();
            Object.keys(savedTrim).forEach(function (k) { self._trim[k] = savedTrim[k]; });
          } catch (_) { self._trim = self._trim || {}; }
          self._buildScene();
          self._ready = true;
          self._syncAllArcTrims();
          self._progress(1, 1, '就绪');
          if (self._pendingJoints) {
            var pending = self._pendingJoints;
            self._pendingJoints = null;
            self.setJoints(pending);
          }
          if (self._pendingStatus) {
            var pendingStatus = self._pendingStatus;
            self._pendingStatus = null;
            self.setJointStatus(pendingStatus);
          }
          // 默认姿态应用后重算取景（上半身 bbox 依赖当前姿态）并同步渲染首帧
          self._computeFitBoxes();
          self._fitCamera();
          self.renderNow();
          return self;
        });
      });
  };

  Robot3D.prototype._progress = function (loaded, total, message) {
    if (typeof this._onProgress === 'function') {
      try { this._onProgress(loaded, total, message); } catch (e) { /* ignore */ }
    }
  };

  /* ---------------- 5.2 场景搭建 ---------------- */

  Robot3D.prototype._buildScene = function () {
    var self = this;
    var urdf = this._urdf;

    // --- scene / camera / renderer ---
    this.scene = new THREE.Scene();
    var fov = 40;
    this.camera = new THREE.PerspectiveCamera(fov, 1, 0.01, 100);
    this._fov = fov;

    var renderer = new THREE.WebGLRenderer({
      antialias: true,
      alpha: true,
      powerPreference: 'high-performance'
    });
    renderer.setClearColor(0x000000, 0);
    renderer.setPixelRatio(Math.min(global.devicePixelRatio || 1, 1.5));
    renderer.outputColorSpace = THREE.SRGBColorSpace;
    renderer.domElement.style.display = 'block';
    renderer.domElement.style.width = '100%';
    renderer.domElement.style.height = '100%';
    renderer.domElement.style.touchAction = 'none';
    renderer.domElement.setAttribute('aria-label', 'XLeRobot 3D 姿态视图');
    this.container.appendChild(renderer.domElement);
    this.renderer = renderer;

    // --- 灯光（r160 默认物理光照，强度按需调大） ---
    var hemi = new THREE.HemisphereLight(0xcfe0ff, 0x1a2233, 1.5);
    this.scene.add(hemi);
    var key = new THREE.DirectionalLight(0xffffff, 2.4);
    key.position.set(2.8, 4.2, 2.2);
    this.scene.add(key);
    var fill = new THREE.DirectionalLight(0x86b6ff, 1.0);
    fill.position.set(-3.0, 1.8, -2.2);
    this.scene.add(fill);
    var rim = new THREE.DirectionalLight(0xffd9a8, 0.8);
    rim.position.set(-1.0, 2.4, -3.2);
    this.scene.add(rim);
    this.scene.add(new THREE.AmbientLight(0xffffff, 0.35));

    // --- 构建 link 节点 ---
    var linkNames = Object.keys(urdf.links);
    linkNames.forEach(function (ln) {
      var g = new THREE.Group();
      g.name = ln;
      g.userData.isLinkNode = true;
      g.userData.linkName = ln;
      self._linkNodes[ln] = g;
    });

    // --- visual mesh ---
    var meshCount = 0;
    linkNames.forEach(function (ln) {
      var node = self._linkNodes[ln];
      urdf.links[ln].visuals.forEach(function (vis) {
        var geom = vis.filename ? self._geometryCache[vis.filename] : null;
        if (!geom) return;
        var mat = new THREE.MeshPhongMaterial({
          color: new THREE.Color(vis.color[0], vis.color[1], vis.color[2]),
          flatShading: true,
          shininess: 26,
          specular: 0x1b1b1b
        });
        var mesh = new THREE.Mesh(geom, mat);
        mesh.position.fromArray(vis.origin.xyz);
        mesh.quaternion.copy(quatFromRpy(vis.origin.rpy));
        mesh.scale.fromArray(vis.scale);
        mesh.userData.linkName = ln;
        mesh.userData.baseColor = mat.color.clone();
        mesh.userData.isRobotMesh = true;
        node.add(mesh);
        self._pickMeshes.push(mesh);
        meshCount++;
      });
    });

    // --- 关节节点 ---
    urdf.joints.forEach(function (jt) {
      var parentNode = self._linkNodes[jt.parent];
      var childNode = self._linkNodes[jt.child];
      if (!parentNode || !childNode) {
        self._warnings.push('关节 ' + jt.name + ' 的 parent/child link 不存在，已跳过');
        return;
      }
      // transformNode：固定承载 joint origin（xyz/rpy）
      var transformNode = new THREE.Group();
      transformNode.name = jt.name + '__origin';
      transformNode.position.fromArray(jt.origin.xyz);
      transformNode.quaternion.copy(quatFromRpy(jt.origin.rpy));
      parentNode.add(transformNode);

      // jointNode：只承载绕 axis 的动态旋转
      var jointNode = new THREE.Group();
      jointNode.name = jt.name;
      transformNode.add(jointNode);
      jointNode.add(childNode);

      var axis = new THREE.Vector3(jt.axis[0], jt.axis[1], jt.axis[2]);
      if (axis.lengthSq() < 1e-12) axis.set(1, 0, 0);
      axis.normalize();

      var rec = {
        name: jt.name,
        type: jt.type,
        parentLink: jt.parent,
        childLink: jt.child,
        origin: jt.origin,
        axis: axis,
        lower: jt.lower,
        upper: jt.upper,
        movable: jt.movable,
        lrName: jt.lrName,
        transformNode: transformNode,
        jointNode: jointNode,
        current: 0,
        arc: null
      };
      self._joints.push(rec);
      self._jointByName[rec.name] = rec;
      self._linkParentJoint[jt.child] = rec;
      if (rec.movable) self._movableJoints.push(rec);
    });

    // --- 根节点（URDF 是 Z-up，转成 three 的 Y-up） ---
    var modelRoot = new THREE.Group();
    modelRoot.name = 'xlerobot_model';
    modelRoot.rotation.x = -Math.PI / 2;
    modelRoot.add(this._linkNodes[urdf.rootLink]);
    this.scene.add(modelRoot);
    this._modelRoot = modelRoot;

    // --- 活动范围弧 ---
    this._movableJoints.forEach(function (rec) {
      rec.arc = self._buildRangeArc(rec);
      if (rec.arc) rec.transformNode.add(rec.arc.group);
    });

    // --- 3 轮全向底盘（挂到 URDF chassis 坐标系）---
    this._buildWheelAssembly();

    // --- 计算 bbox / 地面 / 相机 ---
    this._computeFitBoxes();
    var box = this._bbox;
    var size = new THREE.Vector3();
    box.getSize(size);
    this._floorY = box.min.y;

    var gridSize = Math.max(1.2, Math.ceil(Math.max(size.x, size.z) * 2.2 * 10) / 10);
    var grid = new THREE.GridHelper(gridSize, 24, 0x3c5680, 0x24334d);
    grid.position.y = this._floorY + 0.001;
    grid.material.transparent = true;
    grid.material.opacity = 0.7;
    this.scene.add(grid);
    this._grid = grid;

    var floor = new THREE.Mesh(
      new THREE.CircleGeometry(gridSize * 0.62, 64),
      new THREE.MeshBasicMaterial({ color: 0x0c1526, transparent: true, opacity: 0.55 })
    );
    floor.rotation.x = -Math.PI / 2;
    floor.position.y = this._floorY - 0.002;
    floor.renderOrder = -1;
    this.scene.add(floor);
    this._floor = floor;

    // --- 默认姿态：标定 range 中点（= URDF 限位中点） ---
    this._applyDefaultPose();

    // --- 相机取景 ---
    this._center = box.getCenter(new THREE.Vector3());
    this._center.y = box.min.y + size.y * 0.55;
    var radius = 0.5 * Math.max(size.length(), 0.8);
    this._modelRadius = radius;
    this._minDist = Math.max(0.12, Math.min(radius * 0.25, this._upperRadius * 0.45));
    this._maxDist = Math.max(1.5, radius * 7);
    this._dist = radius * 2.6;
    this._theta = this._homeTheta;
    this._phi = this._homePhi;
    this._target.copy(this._upperCenter);
    this._home = { theta: this._homeTheta, phi: this._homePhi, dist: this._dist, target: this._upperCenter.clone() };

    // --- 事件 & 尺寸 ---
    this._attachControls();
    this._observeResize();
    this.resize();
    this._scheduleRender();

    this._stats = {
      links: linkNames.length,
      joints: this._joints.length,
      movableJoints: this._movableJoints.length,
      meshes: this._pickMeshes.length,
      triangles: this._pickMeshes.reduce(function (n, m) {
        return n + (m.geometry.attributes.position ? m.geometry.attributes.position.count / 3 : 0);
      }, 0)
    };
  };

  /* ---------------- 5.3 raw → 角度 ---------------- */

  Robot3D.prototype._calibrationFor = function (lrName) {
    return lrName ? this.calibration[lrName] : null;
  };

  /**
   * 动态更新标定范围（例如标定完成、range 变化后）。会用最近一次 setJoints 的 raw 值重算姿态。
   * 非契约 API，方便 ui-dev 联动。
   */
  Robot3D.prototype.setCalibration = function (data) {
    this._mergeCalibration(data);
    if (this._ready && this._lastRaw) this.setJoints(this._lastRaw);
    return this;
  };

  Robot3D.prototype._angleForRaw = function (rec, raw) {
    var lo = rec.lower;
    var hi = rec.upper;
    if (!isNum(lo) || !isNum(hi)) { lo = -Math.PI; hi = Math.PI; }
    var urdfMid = (lo + hi) / 2;
    var urdfSpan = hi - lo;

    var cal = this._calibrationFor(rec.lrName);
    if (!cal || !isNum(cal.range_min) || !isNum(cal.range_max)) {
      // 没有标定数据时退化为 raw 0..4095 线性映射到 URDF 限位
      var span = urdfSpan || 2 * Math.PI;
      var clampedFallback = clamp(urdfMid + (raw - 2047.5) * span / 4095, lo, hi);
      return this._applyTrim(rec.lrName, clampedFallback, lo, hi);
    }
    var calMin = cal.range_min;
    var calMax = cal.range_max;
    var calMid = (calMin + calMax) / 2;
    var calSpan = calMax - calMin;
    var rawAdj = Number(cal.drive_mode) === 1 ? (calMin + calMax - raw) : raw;
    var angle = (calSpan <= 0 || urdfSpan <= 0)
      ? urdfMid
      : urdfMid + (rawAdj - calMid) * urdfSpan / calSpan;
    // 先把标定行程钳在 URDF 限位 [lo, hi] 内，再叠加 trim.deg 零点偏移；
    // 绝不能在 _applyTrim 之后再 clamp 到 [lo, hi]，否则 ±90°/±180° 偏移会被截断锁死。
    var clamped = clamp(angle, lo, hi);
    return this._applyTrim(rec.lrName, clamped, lo, hi);
  };

  /* ---------------- 5.4b 目视对齐（trim） ----------------
   * URDF 的零位来自 CAD，舵机标定的零位来自装机实测，两者不是同一个基准：
   * 有的关节整体偏一个固定角度，有的干脆转反。这里给每个关节留两个自由度
   * （固定角度偏移 + 是否反向），在 3D 里调、存 localStorage，调好后可导出固化。
   * 输入 {lerobotName: {deg:number, invert:bool}}；缺省 = 不偏移、不反向。
   */
  Robot3D.prototype._applyTrim = function (lrName, angle, lo, hi) {
    if (!lrName) return angle;
    var trim = (this._trim && this._trim[lrName]) || null;
    if (!trim) return angle;
    var out = angle;
    if (trim.invert) out = (lo + hi) - out;   // 绕限位中点镜像 = 转动方向反过来
    if (isNum(trim.deg)) out += trim.deg * Math.PI / 180;
    return out;
  };

  /** 设置/合并目视对齐表；返回生效后的完整表。会影响所有已创建的 viewer。 */
  Robot3D.prototype.setJointTrim = function (map) {
    if (!map || typeof map !== 'object') return this.getJointTrim();
    if (!this._trim) this._trim = {};
    var self = this;
    Object.keys(map).forEach(function (name) {
      var t = map[name];
      if (t === null || t === undefined) { delete self._trim[name]; return; }
      var cur = self._trim[name] || { deg: 0, invert: false };
      if (isNum(t.deg)) cur.deg = Math.round(t.deg * 10) / 10;
      if (typeof t.invert === 'boolean') cur.invert = t.invert;
      if (!cur.deg && !cur.invert) delete self._trim[name];
      else self._trim[name] = cur;
    });
    Robot3D.setGlobalTrim(this._trim);      // 广播给其它 viewer 并持久化
    return this.getJointTrim();
  };

  Robot3D.prototype.getJointTrim = function () {
    var copy = {};
    var src = this._trim || {};
    Object.keys(src).forEach(function (k) { copy[k] = { deg: src[k].deg, invert: !!src[k].invert }; });
    return copy;
  };

  Robot3D.prototype._trimRadFor = function (lrName) {
    if (!lrName || !this._trim || !this._trim[lrName]) return 0;
    var deg = this._trim[lrName].deg;
    return isNum(deg) ? deg * Math.PI / 180 : 0;
  };

  Robot3D.prototype._syncArcTrim = function (rec) {
    if (!rec || !rec.arc || !rec.arc.group) return;
    var trimRad = this._trimRadFor(rec.lrName);
    rec.arc.trimRad = trimRad;
    rec.arc.group.quaternion.setFromAxisAngle(rec.axis, trimRad);
    this._updateArcNeedle(rec.arc, rec.current);
  };

  Robot3D.prototype._syncAllArcTrims = function () {
    var self = this;
    (this._movableJoints || []).forEach(function (rec) {
      self._syncArcTrim(rec);
    });
  };

  /** 把对齐表应用到某个 viewer（不改全局）。 */
  Robot3D.prototype._applyTrimTable = function (table) {
    this._trim = {};
    var src = table || {};
    var self = this;
    Object.keys(src).forEach(function (k) {
      var t = src[k] || {};
      if (!isNum(t.deg) && typeof t.invert !== 'boolean') return;
      self._trim[k] = { deg: isNum(t.deg) ? t.deg : 0, invert: !!t.invert };
    });
    this._syncAllArcTrims();
    if (this._lastRaw) this.setJoints(this._lastRaw);
    return this;
  };

  Robot3D.prototype._applyDefaultPose = function () {
    var self = this;
    var values = {};
    this._movableJoints.forEach(function (rec) {
      if (!rec.lrName) return;
      var custom = self._defaultPose && self._defaultPose[rec.lrName];
      if (isNum(custom)) { values[rec.lrName] = custom; return; }
      var cal = self._calibrationFor(rec.lrName);
      if (!cal || !isNum(cal.range_min) || !isNum(cal.range_max)) return;
      values[rec.lrName] = (cal.range_min + cal.range_max) / 2;
    });
    this._defaultRawValues = Object.assign({}, values);
    this.setJoints(values);
  };

  /** 返回默认姿态 raw 值 {lerobotName: raw}（demo/UI 初始化滑条用） */
  Robot3D.prototype.getDefaultPose = function () {
    return Object.assign({}, this._defaultRawValues || {});
  };

  /** 用当前姿态重算 bbox 并重新取景（非契约，pose 变化后需要时可以调用） */
  Robot3D.prototype.refit = function () {
    this._computeFitBoxes();
    this._fitCamera();
    this._scheduleRender();
    return this;
  };

  /** 构建 3 轮全向底盘：drive_motor_mount + ST3215 舵机 + 轮毂 + 全向轮 */
  Robot3D.prototype._buildWheelAssembly = function () {
    var self = this;
    var chassisNode = this._linkNodes && this._linkNodes['chassis'];
    if (!chassisNode) return;
    var geoms = this._geometryCache || {};
    var haveAll = true;
    Object.keys(WHEEL_FILES).forEach(function (k) {
      if (!geoms[WHEEL_FILES[k]]) haveAll = false;
    });
    if (!haveAll) {
      this._warnings.push('底盘轮组资产缺失，已跳过 3 轮全向底盘渲染');
      if (global.console && console.warn) {
        console.warn('[Robot3D] 底盘轮组资产缺失，已跳过（' + JSON.stringify(WHEEL_FILES) + '）');
      }
      return;
    }

    // MuJoCo chassis 系 → URDF chassis 系：Rz(+90°) 后平移 (0,0,-0.345)
    var mjFrame = new THREE.Group();
    mjFrame.name = 'omni_base_mj_frame';
    mjFrame.position.fromArray(MJ_CHASSIS_SHIFT);
    mjFrame.quaternion.setFromAxisAngle(new THREE.Vector3(0, 0, 1), MJ_CHASSIS_EULER_Z);
    chassisNode.add(mjFrame);

    function makeMesh(fileKey, name) {
      var geom = geoms[WHEEL_FILES[fileKey]];
      var mat = new THREE.MeshPhongMaterial({
        color: new THREE.Color(0x1c1c1c),
        flatShading: true,
        shininess: 34,
        specular: 0x2a2a2a
      });
      var mesh = new THREE.Mesh(geom, mat);
      mesh.name = name;
      // MuJoCo 资产是毫米制（XML 里 scale=0.001），three 里统一缩到米
      mesh.scale.setScalar(0.001);
      mesh.userData.linkName = 'chassis';
      mesh.userData.baseColor = mat.color.clone();
      mesh.userData.isWheel = true;
      self._pickMeshes.push(mesh);
      return mesh;
    }

    var wheels = [];
    MUJOCO_WHEELS.forEach(function (cfg, idx) {
      var mountGroup = new THREE.Group();
      mountGroup.name = 'omni_mount_' + idx;
      mountGroup.position.fromArray(cfg.mountPos);
      mountGroup.quaternion.copy(quatFromEulerMj(cfg.mountEuler));
      mjFrame.add(mountGroup);

      var mountMesh = makeMesh('mount', 'omni_mount_mesh_' + idx);
      mountGroup.add(mountMesh);

      var servoGroup = new THREE.Group();
      servoGroup.name = 'omni_servo_' + idx;
      servoGroup.position.fromArray(MJ_SERVO_OFFSET);
      servoGroup.quaternion.copy(quatFromEulerMj(MJ_SERVO_EULER));
      mountGroup.add(servoGroup);

      var servoMesh = makeMesh('servo', 'omni_servo_mesh_' + idx);
      servoGroup.add(servoMesh);

      var hubGroup = new THREE.Group();
      hubGroup.name = 'omni_hub_' + idx;
      hubGroup.position.fromArray(MJ_HUB_OFFSET);
      hubGroup.quaternion.copy(quatFromEulerMj(cfg.hubEuler));
      servoGroup.add(hubGroup);

      var hubMesh = makeMesh('hub', 'omni_hub_mesh_' + idx);
      hubGroup.add(hubMesh);

      // 轮子绕轮毂局部 z 轴自转（MuJoCo hinge axis≈z，anchor=hinge pos）
      var spinGroup = new THREE.Group();
      spinGroup.name = 'omni_wheel_spin_' + idx;
      spinGroup.position.fromArray(MJ_HINGE_POS);
      hubGroup.add(spinGroup);

      var wheelGroup = new THREE.Group();
      wheelGroup.name = 'omni_wheel_' + idx;
      wheelGroup.position.set(0, 0, MJ_WHEEL_OFFSET[2] - MJ_HINGE_POS[2]);
      wheelGroup.quaternion.copy(quatFromEulerMj(cfg.wheelEuler));
      spinGroup.add(wheelGroup);

      var wheelMesh = makeMesh('wheel', 'omni_wheel_mesh_' + idx);
      wheelGroup.add(wheelMesh);

      wheels.push({
        index: idx,
        angleDeg: BASE_WHEEL_ANGLES_DEG[idx],
        spinNode: spinGroup,
        wheelNode: wheelGroup,
        speed: 0,
        angle: 0
      });
    });

    this._wheels = wheels;
    this._wheelSpeeds = [0, 0, 0];
    this._wheelAssemblyFrame = mjFrame;

    // 把 3 个轮子的自转注册成"虚拟关节"：这样 LEROBOT_TO_URDF 里的
    // base_left_wheel / base_back_wheel / base_right_wheel 有真实落点，
    // setJoints()/getAngle()/selectJoint() 走同一套代码，不会告警。
    // 它们不进 _movableJoints：getJointAngles() 仍然只返回 16 个臂/头关节，
    // 不改变对外契约（标定上报只关心那 16 个）。
    var WHEEL_SPIN_JOINTS = ['omni_wheel_150_spin', 'omni_wheel_m90_spin', 'omni_wheel_30_spin'];
    var WHEEL_LR_NAMES = ['base_left_wheel', 'base_back_wheel', 'base_right_wheel'];
    wheels.forEach(function (w, i) {
      var rec = {
        name: WHEEL_SPIN_JOINTS[i],
        type: 'continuous',
        parentLink: 'chassis',
        childLink: null,
        origin: { xyz: [0, 0, 0], rpy: [0, 0, 0] },
        axis: new THREE.Vector3(0, 0, 1),
        // raw 0..4095 线性映射到一整圈，与舵机连续旋转一致
        lower: -Math.PI,
        upper: Math.PI,
        movable: true,
        virtual: true,
        lrName: WHEEL_LR_NAMES[i],
        transformNode: w.spinNode,
        jointNode: w.spinNode,
        current: 0,
        arc: null
      };
      self._jointByName[rec.name] = rec;
      w.jointRec = rec;
    });
  };

  /** 重新计算整机 / 上半身 fit bbox（姿态变化后可重算，默认取景用上半身） */
  Robot3D.prototype._computeFitBoxes = function () {
    if (!this.scene || !this._pickMeshes || !this._pickMeshes.length) return;
    var self = this;
    this.scene.updateMatrixWorld(true);

    var full = new THREE.Box3();
    this._pickMeshes.forEach(function (m) { full.expandByObject(m); });
    if (full.isEmpty()) {
      full.set(new THREE.Vector3(-0.5, 0, -0.5), new THREE.Vector3(0.5, 1.2, 0.5));
    }
    this._bbox = full;

    var upper = new THREE.Box3();
    this._pickMeshes.forEach(function (m) {
      if (isUpperBodyLink(m.userData.linkName)) upper.expandByObject(m);
    });
    if (upper.isEmpty()) upper.copy(full);

    this._upperBox = upper;
    this._upperCenter = upper.getCenter(new THREE.Vector3());
    var upperSize = upper.getSize(new THREE.Vector3());
    this._upperRadius = 0.5 * Math.max(upperSize.length(), 0.25);

    // 默认取景盒：上半身 + 车盘顶部（向下扩 ~17cm），四周留 2cm 防贴边裁切
    var fit = upper.clone();
    fit.min.y -= 0.06;
    fit.min.x -= 0.02; fit.max.x += 0.02;
    fit.min.z -= 0.02; fit.max.z += 0.02;
    this._upperFitBox = fit;
    var fitSize = fit.getSize(new THREE.Vector3());
    this._upperFitCenter = fit.getCenter(new THREE.Vector3());
    this._upperFitRadius = 0.5 * Math.max(fitSize.length(), 0.3);

    // “底盘/轮组”取景盒：以 3 个全向轮为中心，向上扩到车盘底部、向外留余量
    var wheelBox = new THREE.Box3();
    (this._pickMeshes || []).forEach(function (m) {
      if (m.userData && m.userData.isWheel) wheelBox.expandByObject(m);
    });
    if (wheelBox.isEmpty()) wheelBox.copy(full);
    var base = wheelBox.clone();
    var baseSize = base.getSize(new THREE.Vector3());
    base.min.y -= 0.02;
    base.max.y += 0.24; // 带一点车盘底部/托盘，便于理解装配关系
    base.min.x -= Math.max(0.1, baseSize.x * 0.25);
    base.max.x += Math.max(0.1, baseSize.x * 0.25);
    base.min.z -= Math.max(0.1, baseSize.z * 0.25);
    base.max.z += Math.max(0.1, baseSize.z * 0.25);
    this._baseBox = base;
    this._baseCenter = base.getCenter(new THREE.Vector3());
    return this;
  };

  /** 把 Box3 投影到屏幕，返回宽度/高度占视口的比例（0..1） */
  Robot3D.prototype._projectBoxFraction = function (box) {
    var minX = Infinity, minY = Infinity, maxX = -Infinity, maxY = -Infinity;
    var v = new THREE.Vector3();
    for (var i = 0; i < 8; i++) {
      v.set(
        (i & 1) ? box.max.x : box.min.x,
        (i & 2) ? box.max.y : box.min.y,
        (i & 4) ? box.max.z : box.min.z
      );
      v.project(this.camera);
      minX = Math.min(minX, v.x); maxX = Math.max(maxX, v.x);
      minY = Math.min(minY, v.y); maxY = Math.max(maxY, v.y);
    }
    return {
      w: clamp((maxX - minX) / 2, 0, 4),
      h: clamp((maxY - minY) / 2, 0, 4)
    };
  };

  /* ---------------- 5.4 活动范围弧 ---------------- */

  Robot3D.prototype._buildRangeArc = function (rec) {
    var radius = ARC_RADIUS[rec.name] || 0.09;
    var lo = rec.lower;
    var hi = rec.upper;
    if (!isNum(lo) || !isNum(hi) || lo === hi) { lo = -Math.PI; hi = Math.PI; }

    // 构造与 axis 垂直的正交基 u,v：绕 axis 旋转 t 后方向 = u*cos(t) + v*sin(t)
    var axis = rec.axis;
    var u = new THREE.Vector3(1, 0, 0);
    if (Math.abs(axis.dot(u)) > 0.9) u.set(0, 1, 0);
    u.crossVectors(axis, u).normalize();
    var v = new THREE.Vector3().crossVectors(axis, u).normalize();

    var group = new THREE.Group();
    group.name = rec.name + '__range';
    group.visible = false;

    var isContinuous = rec.type === 'continuous' || Math.abs(hi - lo) > Math.PI * 2 - 1e-3;
    var segments = isContinuous ? 96 : Math.max(48, Math.round((hi - lo) / (2 * Math.PI) * 96));
    var tubeR = clamp(radius * 0.028, 0.0022, 0.0055);

    var pts = [];
    for (var i = 0; i <= segments; i++) {
      var t = lo + (hi - lo) * (i / segments);
      pts.push(new THREE.Vector3()
        .addScaledVector(u, Math.cos(t) * radius)
        .addScaledVector(v, Math.sin(t) * radius));
    }

    // 粗 tube 弧（替代 1px 虚线，557px 画布上依然清晰）
    var tubeMat = new THREE.MeshBasicMaterial({
      color: ARC_COLOR, transparent: true, opacity: 0.55,
      depthTest: false, depthWrite: false
    });
    var curve = new THREE.CatmullRomCurve3(pts);
    var tubeGeom = new THREE.TubeGeometry(curve, Math.max(40, segments), tubeR, 8, false);
    var tube = new THREE.Mesh(tubeGeom, tubeMat);
    tube.renderOrder = 20;
    tube.frustumCulled = false;
    group.add(tube);

    // 起止端点球 + 粗刻度棒
    var capMat = new THREE.MeshBasicMaterial({
      color: ARC_TICK_COLOR, transparent: true, opacity: 0.6,
      depthTest: false, depthWrite: false
    });
    [lo, hi].forEach(function (t) {
      var dir = new THREE.Vector3().addScaledVector(u, Math.cos(t)).addScaledVector(v, Math.sin(t));
      var cap = new THREE.Mesh(new THREE.SphereGeometry(tubeR * 1.7, 8, 6), capMat);
      cap.position.copy(dir).multiplyScalar(radius);
      cap.renderOrder = 21;
      cap.frustumCulled = false;
      group.add(cap);
      var tick = makeRod(
        dir.clone().multiplyScalar(radius * 0.82),
        dir.clone().multiplyScalar(radius * 1.2),
        tubeR * 0.8, capMat
      );
      tick.renderOrder = 21;
      group.add(tick);
    });

    // 当前角度：一个小圆点落在弧上，不再用大箭头/长针（避免遮挡和误读）
    var needleMat = new THREE.MeshBasicMaterial({
      color: NEEDLE_COLOR, transparent: true, opacity: 0.9,
      depthTest: false, depthWrite: false
    });
    var needleGroup = new THREE.Group();
    var dot = new THREE.Mesh(new THREE.SphereGeometry(Math.max(tubeR * 1.8, 0.004), 10, 8), needleMat);
    dot.renderOrder = 22;
    dot.frustumCulled = false;
    needleGroup.add(dot);
    needleGroup.frustumCulled = false;
    group.add(needleGroup);

    var arc = {
      group: group, u: u, v: v, radius: radius, lo: lo, hi: hi,
      tube: tube, needleGroup: needleGroup, xAxis: new THREE.Vector3(1, 0, 0)
    };
    this._updateArcNeedle(arc, rec.current);
    return arc;
  };

  Robot3D.prototype._updateArcNeedle = function (arc, angle) {
    if (!arc || !arc.needleGroup) return;
    var localAngle = angle - (isNum(arc.trimRad) ? arc.trimRad : 0);
    var dir = arc.u.clone()
      .multiplyScalar(Math.cos(localAngle))
      .addScaledVector(arc.v, Math.sin(localAngle))
      .normalize();
    arc.needleGroup.position.copy(dir).multiplyScalar(arc.radius);
    arc.needleGroup.quaternion.set(0, 0, 0, 1);
  };

  /* ---------------- 5.5 公共 API ---------------- */

  /**
   * 设置关节角。输入 LeRobot raw 值（0..4095），也接受 URDF 关节名作为 key。
   * @param {Object} values {lerobot_name: raw}
   * @returns {number} 实际应用的关节数
   */
  Robot3D.prototype.setJoints = function (values) {
    if (!values || typeof values !== 'object') return 0;
    if (!this._ready) {
      this._pendingJoints = this._pendingJoints || {};
      var self0 = this;
      Object.keys(values).forEach(function (k) { self0._pendingJoints[k] = values[k]; });
      return 0;
    }
    var self = this;
    var applied = 0;
    Object.keys(values).forEach(function (key) {
      var raw = values[key];
      if (!isNum(raw)) return;
      var rec = self._resolveJoint(key);
      if (!rec) {
        // base_back_wheel 等“明确标注无 URDF 关节”的项静默跳过；完全未知的名字才 warn
        var knownButUnmapped = Object.prototype.hasOwnProperty.call(LEROBOT_TO_URDF, key) &&
          LEROBOT_TO_URDF[key] === null;
        if (!knownButUnmapped && !self._jointByName[key] && !self._warned[key] &&
            global.console && console.warn) {
          self._warned[key] = true;
          console.warn('[Robot3D] setJoints: 未知关节 "' + key + '"，已忽略');
        }
        return;
      }
      var angle = self._angleForRaw(rec, raw);
      if (rec.lrName) {
        if (!self._lastRaw) self._lastRaw = {};
        self._lastRaw[rec.lrName] = raw;
      }
      rec.current = angle;
      rec.jointNode.quaternion.setFromAxisAngle(rec.axis, angle);
      if (self._selected === rec && rec.arc) self._updateArcNeedle(rec.arc, angle);
      applied++;
    });
    if (applied > 0) this._scheduleRender();
    return applied;
  };

  Robot3D.prototype._resolveJoint = function (name) {
    if (!name) return null;
    if (this._jointByName[name]) return this._jointByName[name];
    var urdfName = LEROBOT_TO_URDF[name];
    if (urdfName === null) return null; // 明确标注无对应 URDF 关节
    if (urdfName && this._jointByName[urdfName]) return this._jointByName[urdfName];
    return null;
  };

  /**
   * 选中关节（高亮连杆 + 显示活动范围弧）。接受 LeRobot 名或 URDF 名。
   * @returns {boolean}
   */
  Robot3D.prototype.selectJoint = function (name) {
    if (name === null || name === undefined || name === '') {
      this.clearSelection();
      this._scheduleRender();
      return false;
    }
    var rec = this._resolveJoint(name);
    if (!rec || !rec.movable) {
      var knownButUnmapped = Object.prototype.hasOwnProperty.call(LEROBOT_TO_URDF, name) &&
        LEROBOT_TO_URDF[name] === null;
      if (!knownButUnmapped && global.console && console.warn) {
        console.warn('[Robot3D] selectJoint: 无法选中 "' + name + '"');
      }
      return false;
    }
    if (this._selected === rec) {
      if (rec.arc) rec.arc.group.visible = true;
      return true;
    }
    this.clearSelection();
    this._selected = rec;

    // 高亮选中件 + 将其余连杆降饱和压暗（对比更强）
    var meshes = this._collectAssemblyMeshes(rec.name);
    this._selectedMeshes = meshes;
    this._applySelectionMaterials(meshes);
    // x-ray ghost 会让已选中关节在姿态更新后留下“残影”，标定场景改用纯高亮
    this._hideSelectionGhost();

    if (rec.arc) {
      rec.arc.group.visible = true;
      this._updateArcNeedle(rec.arc, rec.current);
    }
    // 自动聚焦（用户手动 orbit 之后不再抢焦点）
    if (this.autoFocus && !this._manualOrbit) {
      this.focusJoint(rec.lrName || rec.name);
    }
    this._scheduleRender();
    return true;
  };

  /**
   * 按标定状态给关节连杆上材质：
   *   calibrated -> 实心；draft -> 半透明琥珀；unknown -> 轻微去饱和的实心灰（不透明）。
   * 输入 {lerobotName: 'calibrated'|'draft'|'unknown'}。
   */
  Robot3D.prototype.setJointStatus = function (statusById) {
    if (!this._ready) {
      this._pendingStatus = statusById || {};
      return this;
    }
    this._jointStatus = statusById || {};
    this._rebuildStatusMeshMap();
    if (this._selectedMeshes && this._selectedMeshes.length) {
      this._applySelectionMaterials(this._selectedMeshes);
    } else {
      this._restoreMaterials();
    }
    this._scheduleRender();
    return this;
  };

  Robot3D.prototype._rebuildStatusMeshMap = function () {
    var self = this;
    this._meshStatus = {};
    var byName = this._jointStatus || {};
    this._movableJoints.forEach(function (rec) {
      if (!rec.lrName) return;
      var status = byName[rec.lrName];
      if (!status) return;
      self._collectAssemblyMeshes(rec.name).forEach(function (mesh) {
        self._meshStatus[mesh.uuid] = status;
      });
    });
  };

  Robot3D.prototype._statusOf = function (mesh) {
    return (this._meshStatus && this._meshStatus[mesh.uuid]) || "calibrated";
  };

  Robot3D.prototype._applyMaterialForMesh = function (mesh, selected) {
    var mat = mesh.material;
    var base = mesh.userData.baseColor;
    if (!mat || !base) return;
    if (selected) {
      mat.transparent = false;
      mat.depthWrite = true;
      mat.opacity = 1;
      mat.color.copy(base).lerp(new THREE.Color(COLOR_HIGHLIGHT), 0.7);
      mat.emissive.setHex(COLOR_HIGHLIGHT_EMISSIVE);
      mat.emissiveIntensity = 1.0;
      mat.needsUpdate = true;
      return;
    }
    var status = this._statusOf(mesh);
    mat.emissive.setHex(0x000000);
    mat.emissiveIntensity = 1;
    if (status === "draft") {
      mat.transparent = true;
      mat.depthWrite = false;
      mat.opacity = 0.85;
      mat.color.copy(base).lerp(new THREE.Color(0x8a6a2a), 0.22);
    } else if (status === "unknown") {
      // 未标定不等于"看不见"：保持不透明（实机是哑光件），只做轻微去饱和，
      // 避免整机发灰发透、看不出形状。
      mat.transparent = false;
      mat.depthWrite = true;
      mat.opacity = 1;
      mat.color.copy(base).lerp(new THREE.Color(0x8e99a6), 0.18);
    } else {
      mat.transparent = false;
      mat.depthWrite = true;
      mat.opacity = 1;
      mat.color.copy(base);
    }
    mat.needsUpdate = true;
  };

  /** 选中高亮：选中件亮橙 + 强 emissive；其余件按标定状态显示，实心的压暗以突出选中 */
  Robot3D.prototype._applySelectionMaterials = function (selectedMeshes) {
    if (!THREE) return;
    var selSet = {};
    (selectedMeshes || []).forEach(function (m) { selSet[m.uuid] = true; });
    var dim = new THREE.Color(COLOR_DIM);
    var self = this;
    this._pickMeshes.forEach(function (mesh) {
      if (selSet[mesh.uuid]) {
        self._applyMaterialForMesh(mesh, true);
        return;
      }
      self._applyMaterialForMesh(mesh, false);
      if (self._statusOf(mesh) === "calibrated") {
        mesh.material.color.lerp(dim, 0.5).multiplyScalar(0.82);
      }
    });
  };

  Robot3D.prototype._restoreMaterials = function () {
    var self = this;
    this._pickMeshes.forEach(function (mesh) {
      self._applyMaterialForMesh(mesh, false);
    });
  };

  /** 选中件的 x-ray 覆盖层：depthTest=false，被遮挡时也可见（橙色半透明） */
  Robot3D.prototype._showSelectionGhost = function (meshes) {
    if (!THREE) return;
    this._hideSelectionGhost();
    var ghostMat = new THREE.MeshBasicMaterial({
      color: COLOR_HIGHLIGHT,
      transparent: true,
      opacity: 0.42,
      depthTest: false,
      depthWrite: false,
      side: THREE.DoubleSide
    });
    this._ghostMat = ghostMat;
    var ghosts = this._selectionGhosts;
    meshes.forEach(function (mesh) {
      var ghost = new THREE.Mesh(mesh.geometry, ghostMat);
      ghost.position.copy(mesh.position);
      ghost.quaternion.copy(mesh.quaternion);
      ghost.scale.copy(mesh.scale);
      ghost.renderOrder = 18;
      ghost.frustumCulled = false;
      ghost.userData.isSelectionGhost = true;
      if (mesh.parent) mesh.parent.add(ghost);
      ghosts.push(ghost);
    });
  };

  Robot3D.prototype._hideSelectionGhost = function () {
    this._selectionGhosts.forEach(function (g) {
      if (g.parent) g.parent.remove(g);
    });
    this._selectionGhosts = [];
    if (this._ghostMat) {
      this._ghostMat.dispose();
      this._ghostMat = null;
    }
  };

  Robot3D.prototype.clearSelection = function () {
    if (this._selectedMeshes && this._selectedMeshes.length) this._restoreMaterials();
    this._hideSelectionGhost();
    this._selectedMeshes = [];
    if (this._selected && this._selected.arc) this._selected.arc.group.visible = false;
    this._selected = null;
  };

  /* ---------------- 5.4b 聚焦 / 取景 ---------------- */

  /** 取消正在进行的平滑聚焦动画 */
  Robot3D.prototype._cancelFocusAnim = function () {
    if (this._focusAnim) {
      if (global.cancelAnimationFrame) global.cancelAnimationFrame(this._focusAnim);
      this._focusAnim = null;
    }
  };

  /**
   * 聚焦某个关节（平滑移动相机 target/dist）。接受 LeRobot 名或 URDF 名。
   * @param {string} name
   * @param {{instant?:boolean, duration?:number}} [opts]
   * @returns {boolean}
   */
  Robot3D.prototype.focusJoint = function (name, opts) {
    opts = opts || {};
    if (!this._ready) return false;
    var rec = this._resolveJoint(name);
    if (!rec) return false;

    this.camera.updateMatrixWorld();
    this.scene.updateMatrixWorld(true);
    var target = new THREE.Vector3();
    rec.transformNode.getWorldPosition(target);
    target.y += 0.015; // 略上移，让关节/连杆更居中

    var dist = FOCUS_DIST[rec.name] || 0.55;
    dist = clamp(dist, this._minDist, this._maxDist);

    this._cancelFocusAnim();
    if (opts.instant) {
      this._target.copy(target);
      this._dist = dist;
      this._updateCamera();
      if (opts.render !== false) this.renderNow();
      return true;
    }

    var fromTarget = this._target.clone();
    var fromDist = this._dist;
    // 用帧数而不是时钟做动画：headless/虚拟时钟环境下也能确定终止
    var duration = isNum(opts.duration) ? opts.duration : 420;
    var totalFrames = clamp(Math.round(duration / 16.7), 8, 60);
    var frame = 0;
    var self = this;

    function step() {
      if (!self._focusAnim) return;
      frame++;
      var t = clamp(frame / totalFrames, 0, 1);
      var e = t < 0.5 ? 4 * t * t * t : 1 - Math.pow(-2 * t + 2, 3) / 2;
      self._target.lerpVectors(fromTarget, target, e);
      self._dist = fromDist + (dist - fromDist) * e;
      self._updateCamera();
      self._scheduleRender();
      if (t < 1) {
        self._focusAnim = global.requestAnimationFrame(step);
      } else {
        self._focusAnim = null;
      }
    }
    if (!global.requestAnimationFrame) {
      this._target.copy(target);
      this._dist = dist;
      this._updateCamera();
      this._scheduleRender();
      return true;
    }
    this._focusAnim = global.requestAnimationFrame(step);
    return true;
  };

  /** 开关“选中自动聚焦” */
  Robot3D.prototype.setAutoFocus = function (on) {
    this.autoFocus = !!on;
    return this;
  };

  /** 当前取景模式：'upper'（默认，双臂+头部）| 'full'（整机） */
  Robot3D.prototype.getFraming = function () {
    return this._framing;
  };

  /** 切换取景模式并重新 fit（会重置到该模式的默认视角） */
  Robot3D.prototype.setFraming = function (mode) {
    if (mode !== 'upper' && mode !== 'full' && mode !== 'base') return this;
    this._framing = mode;
    this._cancelFocusAnim();
    this._manualOrbit = false;
    this._computeFitBoxes();
    this._fitCamera();
    this._scheduleRender();
    return this;
  };

  Robot3D.prototype._collectAssemblyMeshes = function (jointName) {
    if (this._assemblyCache[jointName]) return this._assemblyCache[jointName];
    var rec = this._jointByName[jointName];
    if (!rec) return [];
    var urdf = this._urdf;
    var out = [];
    var seen = {};
    var self = this;
    (function walk(linkName) {
      if (seen[linkName]) return;
      seen[linkName] = true;
      var node = self._linkNodes[linkName];
      if (!node) return;
      node.children.forEach(function (child) {
        if (child.isMesh && child.userData.linkName === linkName) out.push(child);
      });
      urdf.joints.forEach(function (jt) {
        if (jt.parent === linkName && !isMovableType(jt.type)) walk(jt.child);
      });
    })(rec.childLink);
    this._assemblyCache[jointName] = out;
    return out;
  };

  /** 注册点击拾取回调：cb(lerobotName) */
  Robot3D.prototype.onSelect = function (cb) {
    if (typeof cb === 'function') this._selectCallbacks.push(cb);
    return this;
  };

  Robot3D.prototype._emitSelect = function (name) {
    this._selectCallbacks.forEach(function (cb) {
      try { cb(name); } catch (err) {
        if (global.console && console.error) console.error('[Robot3D] onSelect 回调异常', err);
      }
    });
  };

  /** 当前选中关节的 LeRobot 名（无则 null） */
  Robot3D.prototype.getSelection = function () {
    return this._selected ? this._selected.lrName : null;
  };

  /** 某关节当前角度（弧度），参数可为 LeRobot 名或 URDF 名 */
  Robot3D.prototype.getAngle = function (name) {
    var rec = this._resolveJoint(name);
    return rec ? rec.current : null;
  };

  /** 所有可动关节的当前角度 {lerobotName: rad} */
  Robot3D.prototype.getJointAngles = function () {
    var out = {};
    this._movableJoints.forEach(function (rec) {
      if (rec.lrName) out[rec.lrName] = rec.current;
    });
    return out;
  };

  /* ---------------- 5.5b 3 轮全向底盘 API ---------------- */

  Robot3D.prototype._applyWheelAngles = function () {
    if (!this._wheels || !this._wheels.length || !THREE) return;
    var axis = new THREE.Vector3(0, 0, 1);
    this._wheels.forEach(function (w) {
      w.spinNode.quaternion.setFromAxisAngle(axis, w.angle);
      if (w.jointRec) w.jointRec.current = w.angle;
    });
  };

  Robot3D.prototype._ensureWheelAnim = function () {
    if (this._wheelAnim || !global.requestAnimationFrame) return;
    var self = this;
    var last = (global.performance && global.performance.now) ? global.performance.now() : Date.now();
    function tick() {
      self._wheelAnim = 0;
      if (!self.renderer) return;
      var now = (global.performance && global.performance.now) ? global.performance.now() : Date.now();
      var dt = Math.min(0.1, Math.max(0, (now - last) / 1000));
      last = now;
      var moving = false;
      (self._wheels || []).forEach(function (w) {
        if (Math.abs(w.speed) > 1e-6) {
          w.angle = (w.angle + w.speed * dt) % (Math.PI * 2);
          moving = true;
        }
      });
      if (!moving) return;
      self._applyWheelAngles();
      self._scheduleRender();
      self._wheelAnim = global.requestAnimationFrame(tick);
    }
    this._wheelAnim = global.requestAnimationFrame(tick);
  };

  /**
   * 设置 3 个全向轮的角速度（rad/s，仅视觉旋转，默认 0）。
   * 输入顺序与 calibration/base.json 的 angles [150,-90,30]° 一致。
   */
  Robot3D.prototype.setWheelSpeeds = function (speeds) {
    if (!this._wheels || !this._wheels.length) return [0, 0, 0];
    var out = [];
    for (var i = 0; i < this._wheels.length; i++) {
      var v = speeds && isNum(Number(speeds[i])) ? Number(speeds[i]) : 0;
      this._wheels[i].speed = v;
      out.push(v);
    }
    this._wheelSpeeds = out;
    if (out.some(function (x) { return Math.abs(x) > 1e-6; })) this._ensureWheelAnim();
    this._scheduleRender();
    return out.slice();
  };

  /** 当前 3 个轮子的角速度（rad/s） */
  Robot3D.prototype.getWheelSpeeds = function () {
    return this._wheelSpeeds ? this._wheelSpeeds.slice() : [0, 0, 0];
  };

  /** 直接设置 3 个轮子的静态角度（rad，调试/截图用；非契约） */
  Robot3D.prototype.setWheelAngles = function (angles) {
    if (!this._wheels || !this._wheels.length) return [0, 0, 0];
    var out = [];
    for (var i = 0; i < this._wheels.length; i++) {
      var a = angles && isNum(Number(angles[i])) ? Number(angles[i]) : 0;
      this._wheels[i].angle = a;
      out.push(a);
    }
    this._applyWheelAngles();
    this._scheduleRender();
    return out.slice();
  };

  /** 全向底盘几何信息（仿真侧可用来做运动学） */
  Robot3D.prototype.getBaseGeometry = function () {
    return {
      wheelRadius: WHEEL_RADIUS,
      baseRadius: BASE_RADIUS,
      wheelAnglesDeg: BASE_WHEEL_ANGLES_DEG.slice()
    };
  };

  /**
   * 按底盘速度换算 3 轮角速度（视觉用）。
   * 3 轮全向轮在角度 θ 处，切向方向 t = (-sinθ, cosθ)：
   *   轮面速度 u = vx*tx + vy*ty + omega*baseRadius
   *   轮角速度 = u / wheelRadius
   * @param {number} vx m/s（URDF chassis +x）
   * @param {number} vy m/s（URDF chassis +y）
   * @param {number} omega rad/s（绕 +z）
   */
  Robot3D.prototype.setBaseVelocity = function (vx, vy, omega) {
    var vX = isNum(Number(vx)) ? Number(vx) : 0;
    var vY = isNum(Number(vy)) ? Number(vy) : 0;
    var w = isNum(Number(omega)) ? Number(omega) : 0;
    var speeds = BASE_WHEEL_ANGLES_DEG.map(function (deg) {
      var th = deg * Math.PI / 180;
      var tx = -Math.sin(th);
      var ty = Math.cos(th);
      var u = vX * tx + vY * ty + w * BASE_RADIUS;
      return u / WHEEL_RADIUS;
    });
    this.setWheelSpeeds(speeds);
    return speeds;
  };

  Robot3D.prototype.getStats = function () {
    var s = this._stats || {};
    var out = {
      ready: this._ready,
      baseUrl: this.baseUrl,
      warnings: this._warnings.slice(),
      calibration: this.calibration,
      framing: this._framing,
      autoFocus: !!this.autoFocus,
      dist: this._dist,
      target: this._target.toArray(),
      minDist: this._minDist,
      maxDist: this._maxDist,
      upperRadius: this._upperRadius,
      modelRadius: this._modelRadius,
      wheels: (this._wheels || []).length,
      wheelSpeeds: this.getWheelSpeeds(),
      wheelRadius: WHEEL_RADIUS,
      baseRadius: BASE_RADIUS,
      wheelAnglesDeg: BASE_WHEEL_ANGLES_DEG.slice(),
      wheelTriangles: (this._pickMeshes || []).reduce(function (n, m) {
        return n + (m.userData && m.userData.isWheel && m.geometry.attributes.position
          ? m.geometry.attributes.position.count / 3 : 0);
      }, 0)
    };
    Object.keys(s).forEach(function (k) { out[k] = s[k]; });
    if (this._bbox) {
      out.bbox = {
        min: this._bbox.min.toArray(),
        max: this._bbox.max.toArray()
      };
    }
    return out;
  };

  /** 设置相机视角（非契约，调试/截图用）：{theta, phi, dist} 弧度/米 */
  Robot3D.prototype.setView = function (view) {
    if (!view) return;
    this._cancelFocusAnim();
    if (isNum(view.theta)) this._theta = view.theta;
    if (isNum(view.phi)) this._phi = clamp(view.phi, 0.08, Math.PI - 0.08);
    if (isNum(view.dist)) this._dist = clamp(view.dist, this._minDist, this._maxDist);
    if (view.target && view.target.length >= 3) this._target.fromArray(view.target);
    this._updateCamera();
    this._scheduleRender();
  };

  /** 重置相机视角（回到当前取景模式的默认视角） */
  Robot3D.prototype.resetView = function () {
    this._cancelFocusAnim();
    this._manualOrbit = false;
    if (this._home) {
      this._theta = this._home.theta;
      this._phi = this._home.phi;
      this._dist = this._home.dist;
      this._target.copy(this._home.target);
    } else {
      this._fitCamera();
    }
    this._updateCamera();
    this._scheduleRender();
    return this;
  };

  /* ---------------- 5.6 相机 / orbit ---------------- */

  Robot3D.prototype.resize = function () {
    if (!this.renderer || !this.camera) { this._needResize = true; return; }
    var el = this.container;
    var w = el.clientWidth || el.getBoundingClientRect().width || 800;
    var h = el.clientHeight || el.getBoundingClientRect().height || 600;
    w = Math.max(1, Math.round(w));
    h = Math.max(1, Math.round(h));
    var real = (el.clientWidth > 1 && el.clientHeight > 1);
    var firstValid = real && !this._hadRealSize;
    if (!this._lastWidth || w !== this._lastWidth || h !== this._lastHeight) {
      this.renderer.setSize(w, h, false);
      this.camera.aspect = w / h;
      this.camera.updateProjectionMatrix();
      this._lastWidth = w;
      this._lastHeight = h;
      this._scheduleRender();
    }
    if (firstValid) {
      this._computeFitBoxes();
      this._fitCamera();
      this._hadRealSize = true;
    }
    this._needResize = false;
  };

  Robot3D.prototype._fitCamera = function () {
    if (!this.camera || !this._modelRadius || !this._upperRadius) return;
    // 先切到该取景模式的默认机位，再做投影迭代（否则用上一个模式的角度算距离会不一致）
    var modeAngles = this._framing === 'base'
      ? { theta: -0.65, phi: 1.34 }
      : this._framing === 'full'
        ? { theta: -1.25, phi: 1.05 }
        : { theta: this._homeTheta, phi: this._homePhi };
    this._theta = modeAngles.theta;
    this._phi = modeAngles.phi;
    var useUpper = this._framing === 'upper';
    var vFov = this._fov * Math.PI / 180;
    var tanHalf = Math.tan(vFov / 2);

    var useBase = this._framing === 'base';
    if (!useUpper) {
      if (useBase && this._baseBox) {
        // 底盘取景：按轮组包围球 fit
        var radius = 0.5 * this._baseBox.getSize(new THREE.Vector3()).length();
        var center = this._baseCenter || this._center;
        var fitH = radius / tanHalf;
        var fitW = radius / (tanHalf * Math.max(0.2, this.camera.aspect));
        this._dist = clamp(Math.max(fitH, fitW) * 0.92, this._minDist, this._maxDist);
        this._target.copy(center);
      } else {
        // 整机取景：按整机 bbox 投影迭代，目标高度占比 ~78%、宽度 <=92%，不裁切
        var boxFull = this._bbox || this._upperBox;
        var centerFull = boxFull.getCenter(new THREE.Vector3());
        var sphereRFull = 0.5 * boxFull.getSize(new THREE.Vector3()).length();
        var targetHFull = 0.78;
        var targetWFull = 0.92;
        this._dist = clamp(sphereRFull / tanHalf / targetHFull, this._minDist, this._maxDist);
        for (var iterFull = 0; iterFull < 6; iterFull++) {
          this._target.copy(centerFull);
          this._updateCamera();
          var fracFull = this._projectBoxFraction(boxFull);
          var factorFull = Math.max(fracFull.h / targetHFull, fracFull.w / targetWFull);
          if (!isFinite(factorFull) || factorFull <= 0) break;
          this._dist = clamp(this._dist * factorFull, this._minDist, this._maxDist);
          if (Math.abs(factorFull - 1) < 0.01) break;
        }
        this._target.copy(centerFull);
      }
    } else {
      // 上半身取景：按 bbox 投影迭代，目标高度占比 ~58%、宽度 <=88%（完整不裁切）
      var box = this._upperFitBox || this._upperBox;
      var center = box.getCenter(new THREE.Vector3());
      var sphereR = 0.5 * box.getSize(new THREE.Vector3()).length();
      var targetH = 0.64;
      var targetW = 0.88;
      this._dist = clamp(sphereR / tanHalf / targetH, this._minDist, this._maxDist);
      for (var iter = 0; iter < 6; iter++) {
        this._target.copy(center);
        this._updateCamera();
        var frac = this._projectBoxFraction(box);
        var factor = Math.max(frac.h / targetH, frac.w / targetW);
        if (!isFinite(factor) || factor <= 0) break;
        this._dist = clamp(this._dist * factor, this._minDist, this._maxDist);
        if (Math.abs(factor - 1) < 0.01) break;
      }
      this._target.copy(center);
      // 画面重心略上移：底部只保留车盘顶部，避免小车喧宾夺主
      this._target.y += 0.035;
    }
    this._home = {
      theta: modeAngles.theta,
      phi: modeAngles.phi,
      dist: this._dist,
      target: this._target.clone()
    };
    this._updateCamera();
  };

  Robot3D.prototype._updateCamera = function () {
    if (!this.camera) return;
    var sinPhi = Math.sin(this._phi);
    this.camera.position.set(
      this._target.x + this._dist * sinPhi * Math.sin(this._theta),
      this._target.y + this._dist * Math.cos(this._phi),
      this._target.z + this._dist * sinPhi * Math.cos(this._theta)
    );
    this.camera.lookAt(this._target);
    this.camera.updateMatrixWorld();
  };

  /** 立即同步渲染一帧（非契约，init 首帧 / UI 强制刷新可用） */
  Robot3D.prototype.renderNow = function () {
    if (!this.renderer || !this.scene || !this.camera) return;
    this.camera.updateMatrixWorld();
    this.scene.updateMatrixWorld(true);
    this.renderer.render(this.scene, this.camera);
  };

  Robot3D.prototype._scheduleRender = function () {
    var self = this;
    if (this._rafId || !this.renderer) return;
    this._rafId = global.requestAnimationFrame(function () {
      self._rafId = 0;
      if (self.renderer && self.scene && self.camera) {
        self.renderer.render(self.scene, self.camera);
      }
    });
  };

  Robot3D.prototype._attachControls = function () {
    var canvas = this.renderer.domElement;
    canvas.addEventListener('pointerdown', this._bound.pointerdown);
    canvas.addEventListener('pointermove', this._bound.pointermove);
    canvas.addEventListener('pointerup', this._bound.pointerup);
    canvas.addEventListener('pointercancel', this._bound.pointercancel);
    canvas.addEventListener('wheel', this._bound.wheel, { passive: false });
    canvas.addEventListener('contextmenu', this._bound.contextmenu);
  };

  Robot3D.prototype._observeResize = function () {
    var self = this;
    if (global.ResizeObserver) {
      this._resizeObserver = new ResizeObserver(function () { self.resize(); });
      this._resizeObserver.observe(this.container);
    } else {
      this._bound.windowResize = function () { self.resize(); };
      global.addEventListener('resize', this._bound.windowResize);
    }
  };

  Robot3D.prototype._onWheel = function (e) {
    e.preventDefault();
    this._manualOrbit = true;
    this._cancelFocusAnim();
    var delta = e.deltaMode === 1 ? e.deltaY * 16 : e.deltaY;
    var factor = Math.exp(delta * 0.0012);
    this._dist = clamp(this._dist * factor, this._minDist, this._maxDist);
    this._updateCamera();
    this._scheduleRender();
  };

  Robot3D.prototype._onPointerDown = function (e) {
    if (e.button !== undefined && e.button > 2) return;
    this._cancelFocusAnim();
    var canvas = this.renderer.domElement;
    try { canvas.setPointerCapture(e.pointerId); } catch (err) { /* ignore */ }
    this._pointers[e.pointerId] = { x: e.clientX, y: e.clientY, button: e.button || 0 };
    var count = Object.keys(this._pointers).length;
    if (count === 1) {
      this._drag = {
        moved: 0,
        mode: (e.button === 2 || e.shiftKey) ? 'pan' : 'rotate',
        lastX: e.clientX,
        lastY: e.clientY
      };
    } else if (count === 2) {
      var ids = Object.keys(this._pointers);
      var a = this._pointers[ids[0]];
      var b = this._pointers[ids[1]];
      this._pinch = {
        dist: Math.hypot(a.x - b.x, a.y - b.y),
        midX: (a.x + b.x) / 2,
        midY: (a.y + b.y) / 2
      };
      this._drag = null;
    }
  };

  Robot3D.prototype._onPointerMove = function (e) {
    var p = this._pointers[e.pointerId];
    if (!p) return;
    p.x = e.clientX;
    p.y = e.clientY;
    var count = Object.keys(this._pointers).length;
    if (count >= 2 && this._pinch) {
      var ids = Object.keys(this._pointers);
      var a = this._pointers[ids[0]];
      var b = this._pointers[ids[1]];
      var dist = Math.max(1, Math.hypot(a.x - b.x, a.y - b.y));
      var midX = (a.x + b.x) / 2;
      var midY = (a.y + b.y) / 2;
      this._manualOrbit = true;
      this._cancelFocusAnim();
      if (this._pinch.dist > 0) {
        this._dist = clamp(this._dist * (this._pinch.dist / dist), this._minDist, this._maxDist);
      }
      this._panBy(midX - this._pinch.midX, midY - this._pinch.midY);
      this._pinch.dist = dist;
      this._pinch.midX = midX;
      this._pinch.midY = midY;
      this._updateCamera();
      this._scheduleRender();
      return;
    }
    if (!this._drag) return;
    var dx = e.clientX - this._drag.lastX;
    var dy = e.clientY - this._drag.lastY;
    this._drag.lastX = e.clientX;
    this._drag.lastY = e.clientY;
    this._drag.moved += Math.abs(dx) + Math.abs(dy);
    if (this._drag.moved > 1) {
      this._manualOrbit = true;
      this._cancelFocusAnim();
    }
    if (this._drag.mode === 'pan') {
      this._panBy(dx, dy);
    } else {
      this._theta -= dx * 0.0075;
      this._phi = clamp(this._phi - dy * 0.0075, 0.08, Math.PI - 0.08);
    }
    this._updateCamera();
    this._scheduleRender();
  };

  Robot3D.prototype._panBy = function (dx, dy) {
    if (!this.renderer) return;
    var h = this._lastHeight || 600;
    var scale = this._dist * 2 * Math.tan((this._fov * Math.PI / 180) / 2) / h;
    var right = new THREE.Vector3().setFromMatrixColumn(this.camera.matrixWorld, 0);
    var up = new THREE.Vector3().setFromMatrixColumn(this.camera.matrixWorld, 1);
    this._target.addScaledVector(right, -dx * scale);
    this._target.addScaledVector(up, dy * scale);
  };

  Robot3D.prototype._onPointerUp = function (e) {
    var p = this._pointers[e.pointerId];
    var countBefore = Object.keys(this._pointers).length;
    delete this._pointers[e.pointerId];
    if (this.renderer) {
      try { this.renderer.domElement.releasePointerCapture(e.pointerId); } catch (err) { /* ignore */ }
    }
    if (countBefore < 2) this._pinch = null;
    // 单击（左键、几乎没拖动）才做拾取
    if (e.type !== 'pointercancel' && p && countBefore === 1 && this._drag && this._drag.moved < 6 &&
        (p.button === 0 || p.button === undefined)) {
      this._pickAt(e.clientX, e.clientY);
    }
    if (countBefore <= 1) this._drag = null;
  };

  Robot3D.prototype._pickAt = function (clientX, clientY) {
    if (!this.renderer || !this.camera) return;
    var canvas = this.renderer.domElement;
    var rect = canvas.getBoundingClientRect();
    if (rect.width <= 0 || rect.height <= 0) return;
    this._ndc.set(
      ((clientX - rect.left) / rect.width) * 2 - 1,
      -((clientY - rect.top) / rect.height) * 2 + 1
    );
    // 刷新相机矩阵（窗口尺寸/视角变化后也可立即拾取）
    this.camera.updateMatrixWorld();
    this._raycaster.setFromCamera(this._ndc, this.camera);
    var hits = this._raycaster.intersectObjects(this._pickMeshes, false);
    if (!hits.length) return;
    var linkName = hits[0].object.userData.linkName;
    var rec = this._linkParentJoint[linkName];
    var guard = 0;
    while (rec && guard++ < 64) {
      if (rec.movable && rec.lrName) {
        this.selectJoint(rec.lrName);
        this._emitSelect(rec.lrName);
        return;
      }
      linkName = rec.parentLink;
      rec = this._linkParentJoint[linkName];
    }
  };


  /* ---------------- 5.7 清理 ---------------- */

  Robot3D.prototype.dispose = function () {
    this._cancelFocusAnim();
    this._hideSelectionGhost();
    if (this._wheelAnim) {
      if (global.cancelAnimationFrame) global.cancelAnimationFrame(this._wheelAnim);
      this._wheelAnim = 0;
    }
    if (this._rafId) {
      global.cancelAnimationFrame(this._rafId);
      this._rafId = 0;
    }
    if (this._resizeObserver) {
      this._resizeObserver.disconnect();
      this._resizeObserver = null;
    }
    if (this._bound.windowResize) global.removeEventListener('resize', this._bound.windowResize);
    if (this.renderer) {
      var canvas = this.renderer.domElement;
      canvas.removeEventListener('pointerdown', this._bound.pointerdown);
      canvas.removeEventListener('pointermove', this._bound.pointermove);
      canvas.removeEventListener('pointerup', this._bound.pointerup);
      canvas.removeEventListener('pointercancel', this._bound.pointercancel);
      canvas.removeEventListener('wheel', this._bound.wheel);
      canvas.removeEventListener('contextmenu', this._bound.contextmenu);
      if (canvas.parentNode) canvas.parentNode.removeChild(canvas);
      this.renderer.dispose();
      this.renderer = null;
    }
    this._pickMeshes.forEach(function (m) { if (m.material && m.material.dispose) m.material.dispose(); });
    Object.keys(this._geometryCache).forEach(function (k) {
      var g = this._geometryCache[k];
      if (g && g.dispose) g.dispose();
    }, this);
    var idx = Robot3D._viewers.indexOf(this);
    if (idx >= 0) Robot3D._viewers.splice(idx, 1);
    this._ready = false;
    this._initPromise = null;
  };

  /* ================================================================
   * 6. 导出
   * ================================================================ */

  Robot3D.LEROBOT_TO_URDF = LEROBOT_TO_URDF;
  Robot3D.URDF_TO_LEROBOT = URDF_TO_LEROBOT;
  Robot3D.DEFAULT_CALIBRATION = DEFAULT_CALIBRATION;
  Robot3D.version = '2.2.0';

  /* ---- 目视对齐表：全局单例，跨 viewer / 跨刷新 ---- */
  Robot3D._viewers = [];
  Robot3D.TRIM_KEY = 'xlerobot.robot3d.trim.v3';
  Robot3D._trimTable = null;

  /* 出厂默认对齐（按真机照片 IMG_2585/IMG_2586 + arm_kinematics / urdf_kin 实测推导）：
   * 1. 肩部回转（pan）：URDF 零位两臂向车体两侧平伸（左臂 -Y、右臂 +Y），实机 50% 朝正前（-X）；
   *    且实机 pan 增大时两臂俯视均为顺时针，与 URDF (0,0,-1) 轴一致，故仅加 ±90° 零点偏移。
   * 2. 肩部抬升（lift）：实机 0%（home）上臂向后平折、100% 向前下方伸展；
   *    URDF 方向相反（lo=-15° 向前下、hi=+196° 向后平折），只需反转（invert:true），不需偏移。
   * 3. 肘部 / 腕部俯仰 / 腕部回转 / 夹爪：肩部方向修正后，URDF 与真机方向和零位完全一致。
   * 4. 头部：pan 零位朝正前（-X）；tilt 实机 home 73% 略向下看约 20°。
   * 用户自己的调整（localStorage）会覆盖这里的默认值。 */
  Robot3D.DEFAULT_TRIM = {
    left_arm_shoulder_pan: { deg: 90, invert: false },
    right_arm_shoulder_pan: { deg: -90, invert: false },
    left_arm_shoulder_lift: { deg: 0, invert: true },
    right_arm_shoulder_lift: { deg: 0, invert: true },
    head_motor_1: { deg: 0, invert: false },
    head_motor_2: { deg: 30, invert: true }
  };

  function trimStorage() {
    try { return global.localStorage || null; } catch (_) { return null; }
  }

  /** 读取持久化的对齐表（不会自动应用）。 */
  Robot3D.loadTrim = function () {
    if (Robot3D._trimTable) return Robot3D._trimTable;
    var table = {};
    var store = trimStorage();
    if (store) {
      try {
        var raw = store.getItem(Robot3D.TRIM_KEY);
        if (raw) {
          var parsed = JSON.parse(raw);
          if (parsed && typeof parsed === 'object') {
            Object.keys(parsed).forEach(function (k) {
              var t = parsed[k] || {};
              if (isNum(t.deg) || typeof t.invert === 'boolean') {
                table[k] = { deg: isNum(t.deg) ? Number(t.deg) : 0, invert: !!t.invert };
              }
            });
          }
        }
      } catch (_) { /* 坏数据就当没有 */ }
    }
    // 默认值打底，用户覆盖叠加在上面
    var merged = {};
    Object.keys(Robot3D.DEFAULT_TRIM).forEach(function (k) {
      merged[k] = { deg: Robot3D.DEFAULT_TRIM[k].deg, invert: !!Robot3D.DEFAULT_TRIM[k].invert };
    });
    Object.keys(table).forEach(function (k) { merged[k] = table[k]; });
    Robot3D._trimTable = merged;
    return merged;
  };

  /** 当前全局对齐表（副本）。 */
  Robot3D.getGlobalTrim = function () {
    var src = Robot3D.loadTrim();
    var copy = {};
    Object.keys(src).forEach(function (k) { copy[k] = { deg: src[k].deg, invert: !!src[k].invert }; });
    return copy;
  };

  /** 设置全局对齐表：持久化（只存与默认值的差异）+ 立即应用到所有 viewer。 */
  Robot3D.setGlobalTrim = function (table) {
    Robot3D._trimTable = table || {};
    // 只把与默认值不同的项写进 localStorage，这样以后改默认值仍然生效
    var overrides = {};
    Object.keys(Robot3D._trimTable).forEach(function (k) {
      var t = Robot3D._trimTable[k] || {};
      var d = Robot3D.DEFAULT_TRIM[k];
      var deg = isNum(t.deg) ? t.deg : 0;
      var inv = !!t.invert;
      if (d && d.deg === deg && !!d.invert === inv) return;
      if (!deg && !inv && !d) return;
      overrides[k] = { deg: deg, invert: inv };
    });
    var store = trimStorage();
    if (store) {
      try {
        if (Object.keys(overrides).length) store.setItem(Robot3D.TRIM_KEY, JSON.stringify(overrides));
        else store.removeItem(Robot3D.TRIM_KEY);
      } catch (_) { /* 隐私模式/配额满：内存生效即可 */ }
    }
    Robot3D._viewers.forEach(function (v) {
      try { v._applyTrimTable(Robot3D._trimTable); } catch (_) { /* ignore */ }
    });
    return Robot3D.getGlobalTrim();
  };

  /** 恢复出厂默认对齐（清掉用户覆盖）。 */
  Robot3D.resetTrim = function () {
    var d = {};
    Object.keys(Robot3D.DEFAULT_TRIM).forEach(function (k) {
      d[k] = { deg: Robot3D.DEFAULT_TRIM[k].deg, invert: !!Robot3D.DEFAULT_TRIM[k].invert };
    });
    return Robot3D.setGlobalTrim(d);
  };

  global.Robot3D = Robot3D;

})(typeof window !== 'undefined' ? window : this);
