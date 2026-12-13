/*!
 * livepose.js — 把机器人真实关节姿态（raw 0..4095）实时喂给 Robot3D。
 * ------------------------------------------------------------------
 * 用法：
 *   const pose = window.LivePose.attach(viewer, {
 *     enabled: () => true,   // 可选：返回 false 时暂停驱动（标定板已连接时让 cal 快照优先）
 *     status: true,          // 可选：把所有关节材质设成 calibrated（实心）；标定页传 false
 *     readOnly: true,        // 可选：只读，点击模型不会选中关节/显示行程弧
 *     lerp: 0.25,            // 可选：每帧向目标插值的比例
 *     onState: (info) => {}, // 可选：{joints, count, ts, connected}
 *   });
 *   pose.detach();           // 幂等；同一 viewer 重复 attach 返回同一个实例
 *
 * 数据源：复用 window.__xlWs 的单例 WebSocket（不另开连接）。没有 __xlWs 时
 * 降级为每 2s 轮询 /api/state。
 *
 * 标定：第一次收到 state（以及之后 lo/hi 变化）时，用 joints 的 lo/hi 调
 * viewer.setCalibration({name:{range_min,range_max,drive_mode:0}})，避免
 * Robot3D 退回写死的旧 DEFAULT_CALIBRATION 把角度算偏。
 *
 * 渲染节流：10Hz 的 state 先落到目标值，requestAnimationFrame 里按 lerp 逐帧
 * 逼近，收敛后停止 RAF；页面不可见 / 容器被隐藏时暂停，恢复后直接对齐。
 *
 * 调试入口（只用于 headless 验证）：
 *   window.__livePoseDebug.pushTest({left_arm_elbow_flex: 1600})            // 或 [{name,raw}]
 *   window.__livePoseDebug.pushTest([{name:'...', raw: 1600, lo: 40, hi: 2243}]) // 带标定区间
 *   window.__livePoseDebug.lastJoints / lastApplied / lastCalibration / appliedFrames / source
 */
(function (global) {
  "use strict";

  var doc = global.document;
  var DEFAULT_LERP = 0.25;
  var EPS = 0.5;            // raw counts：小于它就算到位
  var POLL_MS = 2000;
  var hasOwn = Object.prototype.hasOwnProperty;

  var instances = [];
  var byViewer = typeof global.WeakMap === "function" ? new global.WeakMap() : null;
  var subscribed = false;
  var waitedForLoad = false;
  var pollTimer = 0;
  var rafId = 0;

  var debug = global.__livePoseDebug = {
    source: "idle",          // "ws" | "poll" | "idle"
    lastJoints: null,        // 最近一次收到的 {name: raw}
    lastJointsAt: 0,         // Date.now()
    lastStateAt: 0,          // 最近一次收到任意 state（joints 可能为空）
    lastConnected: null,     // state.connected（undefined = 还没收到过）
    lastApplied: null,       // 最近一次真正喂给 setJoints 的 {name: raw(int)}
    lastFrameAt: 0,          // Date.now()，最近一次 setJoints
    appliedFrames: 0,
    lastCalibration: null,   // 最近一次 setCalibration 用的 {name:{range_min,range_max}}
    instances: 0,
    error: null
  };

  function warn(text) {
    try { if (global.console && console.warn) console.warn("[LivePose] " + text); } catch (_) {}
  }
  function isNum(v) { return typeof v === "number" && isFinite(v); }
  function nowMs() { return Date.now(); }
  function lookup(map, key) { return map && hasOwn.call(map, key) ? map[key] : undefined; }

  /* ------------------------------------------------------------ 数据订阅 */
  function ensureSubscription() {
    if (subscribed) return;
    var ws = global.__xlWs;
    if (ws && typeof ws.onMessage === "function") {
      subscribed = true;
      ws.onMessage(onWsMessage);
      debug.source = "ws";
      return;
    }
    // 脚本先后顺序可能让 attach 早于 monitor 脚本：等 load 后再判一次，避免误降级。
    if (!waitedForLoad && doc && doc.readyState !== "complete") {
      waitedForLoad = true;
      global.addEventListener("load", ensureSubscription, { once: true });
      return;
    }
    subscribed = true;
    debug.source = "poll";
    var poll = function () {
      if (!instances.length) return;
      try {
        global.fetch("/api/state", { cache: "no-store" })
          .then(function (res) { return res.ok ? res.json() : null; })
          .then(function (st) { if (st) feed(st); })
          .catch(function () {});
      } catch (_) { /* ignore */ }
    };
    pollTimer = global.setInterval(poll, POLL_MS);
    poll();
  }

  function onWsMessage(msg) {
    if (!msg || msg.type !== "state") return;
    // 后端 /ws 把 state 字段平铺在消息里；hello 里则嵌在 msg.state。
    feed(msg.state && Array.isArray(msg.state.joints) ? msg.state : msg);
  }

  function normalize(list) {
    var raw = {}, count = 0, i, item;
    for (i = 0; i < list.length; i += 1) {
      item = list[i];
      if (!item || typeof item.name !== "string" || !isNum(item.raw)) continue;
      raw[item.name] = item.raw;
      count += 1;
    }
    return count ? raw : null;
  }

  /**
   * 用 state.joints 里的 lo/hi 组装 Robot3D.setCalibration 需要的区间。
   * 不喂这份数据时 Robot3D 会退回写死的 DEFAULT_CALIBRATION（wrist_roll / gripper
   * 的零偏和行程是过期的），角度就会算偏。
   */
  function calibrationFromJoints(list) {
    var cal = {}, signature = [], i, joint, lo, hi;
    for (i = 0; i < list.length; i += 1) {
      joint = list[i];
      if (!joint || typeof joint.name !== "string") continue;
      lo = joint.lo;
      hi = joint.hi;
      if (!isNum(lo) || !isNum(hi) || !(hi > lo)) continue;
      cal[joint.name] = {
        range_min: lo,
        range_max: hi,
        drive_mode: isNum(joint.drive_mode) ? joint.drive_mode : 0
      };
      signature.push(joint.name + ":" + lo + "-" + hi + ":" + cal[joint.name].drive_mode);
    }
    if (!signature.length) return null;
    return { calibration: cal, signature: signature.join("|") };
  }

  function feed(stateObj) {
    if (!stateObj || !Array.isArray(stateObj.joints)) return;
    debug.lastStateAt = nowMs();
    if (typeof stateObj.connected === "boolean") debug.lastConnected = stateObj.connected;
    var calInfo = calibrationFromJoints(stateObj.joints);
    var raw = normalize(stateObj.joints);
    if (!raw) {
      // joints 为空（未连硬件）：保持上一帧姿态，别把模型清空；
      // 角标由监视页根据 lastConnected 显示“未连接 · 示意姿态”。
      for (var c = 0; c < instances.length; c += 1) notify(instances[c], null);
      return;
    }
    debug.lastJoints = raw;
    debug.lastJointsAt = nowMs();
    if (calInfo) debug.lastCalibration = calInfo.calibration;
    for (var i = 0; i < instances.length; i += 1) {
      var inst = instances[i];
      // 标定区间变了（首次 / 重新标定 / 切 robot_id）就重喂一次，再 setJoints。
      // 只在实例启用时改标定：标定页板子连上后由 calibration.js 的 cal 快照接管。
      if (enabled(inst) && calInfo && calInfo.signature !== inst.calSig &&
          typeof inst.viewer.setCalibration === "function") {
        try {
          inst.viewer.setCalibration(calInfo.calibration);
          inst.calSig = calInfo.signature;
        } catch (err) {
          if (!inst.calWarned) {
            inst.calWarned = true;
            warn("setCalibration 失败：" + (err && err.message ? err.message : err));
          }
        }
      }
      for (var name in raw) {
        if (hasOwn.call(raw, name)) inst.target[name] = raw[name];
      }
      inst.hasData = true;
      notify(inst, Object.keys(raw).length, stateObj.ts);
    }
    wake();
  }

  function notify(inst, count, ts) {
    if (typeof inst.opts.onState !== "function") return;
    try {
      inst.opts.onState({
        joints: debug.lastJoints,
        count: count,
        ts: ts,
        connected: debug.lastConnected
      });
    } catch (_) { /* ignore */ }
  }

  /* ------------------------------------------------------------ 插值 + 渲染 */
  function wake() {
    if (rafId || !instances.length) return;
    if (doc.hidden) return;  // 页面不可见：等 visibilitychange 再恢复
    rafId = global.requestAnimationFrame(tick);
  }

  function containerVisible(inst) {
    var el = inst.viewer && inst.viewer.container;
    if (!el) return false;
    if (doc.hidden) return false;
    return !!(el.offsetParent || (el.getClientRects && el.getClientRects().length));
  }

  function enabled(inst) {
    var flag = inst.opts.enabled;
    try {
      return typeof flag === "function" ? !!flag() : flag !== false;
    } catch (_) { return true; }
  }

  // 只读面板：Robot3D 内部点击会 selectJoint，这里把它清掉（含行程弧）。
  function clearSelection(inst) {
    var viewer = inst.viewer;
    if (typeof viewer.getSelection !== "function" || typeof viewer.clearSelection !== "function") return;
    try {
      if (viewer.getSelection()) viewer.clearSelection();
    } catch (_) { /* ignore */ }
  }

  function tick() {
    rafId = 0;
    var pending = false;
    for (var i = 0; i < instances.length; i += 1) {
      var inst = instances[i];
      if (inst.detached) continue;
      var visible = containerVisible(inst);
      if (visible && !inst.wasVisible) inst.resume = true;  // 重新出现：直接对齐，别从旧姿态爬过去
      inst.wasVisible = visible;
      if (!visible) continue;

      if (inst.readOnly) clearSelection(inst);

      if (!inst.hasData || !enabled(inst)) {
        if (inst.hasData) inst.resume = true;  // 重新启用时直接对齐到最新目标
        inst.active = false;
        continue;
      }
      inst.active = true;
      if (inst.resume) {
        for (var k in inst.target) {
          if (hasOwn.call(inst.target, k)) inst.current[k] = inst.target[k];
        }
        inst.resume = false;
      }

      var out = {}, signature = [], moving = false, name, target, current, delta;
      for (name in inst.target) {
        if (!hasOwn.call(inst.target, name)) continue;
        target = inst.target[name];
        current = lookup(inst.current, name);
        if (!isNum(current)) current = target;
        delta = target - current;
        if (Math.abs(delta) > EPS) {
          current += delta * inst.alpha;
          moving = true;
        } else {
          current = target;
        }
        inst.current[name] = current;
        out[name] = Math.round(current);
        signature.push(name + "=" + out[name]);
      }
      if (moving) pending = true;

      var sig = signature.join("|");
      if (sig && sig !== inst.lastSig) {
        try {
          if (typeof inst.viewer.setJoints === "function") {
            inst.viewer.setJoints(out);
            inst.lastSig = sig;
            inst.active = true;
            debug.lastApplied = out;
            debug.lastFrameAt = nowMs();
            debug.appliedFrames += 1;
          }
        } catch (err) {
          if (!inst.warned) {
            inst.warned = true;
            debug.error = String(err && err.message ? err.message : err);
            warn("setJoints 失败：" + debug.error);
          }
        }
      }
    }
    if (pending) wake();
  }

  /* ------------------------------------------------------------ 材质状态 */
  function applyStatus(inst) {
    var viewer = inst.viewer;
    if (typeof viewer.setJointStatus !== "function") return;
    var map = {}, mapping;
    try { mapping = global.Robot3D && global.Robot3D.LEROBOT_TO_URDF; } catch (_) { mapping = null; }
    if (mapping) {
      for (var name in mapping) {
        if (hasOwn.call(mapping, name) && mapping[name]) map[name] = "calibrated";
      }
    }
    if (!Object.keys(map).length) {
      for (var k = 0; k < instances.length; k += 1) {
        for (var key in instances[k].target) {
          if (hasOwn.call(instances[k].target, key)) map[key] = "calibrated";
        }
      }
    }
    if (!Object.keys(map).length) return;
    try { viewer.setJointStatus(map); } catch (err) { warn("setJointStatus 失败：" + err); }
  }

  /* ------------------------------------------------------------ 生命周期 */
  function detach(inst) {
    if (!inst || inst.detached) return;
    inst.detached = true;
    inst.active = false;
    var i = instances.indexOf(inst);
    if (i >= 0) instances.splice(i, 1);
    if (byViewer && inst.viewer) {
      try { byViewer.delete(inst.viewer); } catch (_) {}
    }
    if (inst.clickHandler && inst.viewer && inst.viewer.container) {
      try { inst.viewer.container.removeEventListener("pointerup", inst.clickHandler); } catch (_) {}
      inst.clickHandler = null;
    }
    debug.instances = instances.length;
    if (!instances.length) {
      if (rafId) { try { global.cancelAnimationFrame(rafId); } catch (_) {} rafId = 0; }
      if (pollTimer) { global.clearInterval(pollTimer); pollTimer = 0; }
    }
  }

  function inertHandle(reason) {
    debug.error = reason;
    return {
      detach: function () {},
      isActive: function () { return false; },
      getJoints: function () { return {}; },
      viewer: null
    };
  }

  function attach(viewer, options) {
    if (!viewer || typeof viewer.setJoints !== "function") {
      warn("attach 需要一个 Robot3D 实例（缺少 setJoints）");
      return inertHandle("attach: invalid viewer");
    }
    if (byViewer && byViewer.has(viewer)) return byViewer.get(viewer);
    var opts = options || {};
    var inst = {
      viewer: viewer,
      opts: opts,
      label: opts.label || "viewer",
      target: Object.create(null),
      current: Object.create(null),
      alpha: isNum(opts.lerp) ? Math.min(1, Math.max(0.05, opts.lerp)) : DEFAULT_LERP,
      readOnly: opts.readOnly !== false,
      hasData: false,
      active: false,
      detached: false,
      wasVisible: false,
      resume: false,
      lastSig: "",
      calSig: "",
      warned: false,
      calWarned: false
    };
    inst.handle = {
      detach: function () { detach(inst); },
      isActive: function () { return !!inst.active; },
      getJoints: function () {
        var out = {};
        for (var name in inst.target) if (hasOwn.call(inst.target, name)) out[name] = inst.target[name];
        return out;
      },
      viewer: viewer
    };
    instances.push(inst);
    if (byViewer) {
      try { byViewer.set(viewer, inst.handle); } catch (_) {}
    }
    // 只读面板：Robot3D 内部单击就会 selectJoint（高亮 + 行程弧），
    // 数据静止时没有 tick 去清，所以直接在容器上补一个“点完就清”的兜底。
    if (inst.readOnly && viewer.container && viewer.container.addEventListener) {
      inst.clickHandler = function () {
        global.setTimeout(function () { clearSelection(inst); }, 0);
      };
      viewer.container.addEventListener("pointerup", inst.clickHandler);
    }
    debug.instances = instances.length;
    if (opts.status !== false) applyStatus(inst);
    ensureSubscription();
    return inst.handle;
  }

  /* ------------------------------------------------------------ 测试入口 */
  debug.pushTest = function (joints) {
    var list = [];
    if (Array.isArray(joints)) list = joints;
    else if (joints && typeof joints === "object") {
      for (var name in joints) {
        if (hasOwn.call(joints, name)) list.push({ name: name, raw: joints[name] });
      }
    }
    feed({ joints: list });
    return debug.lastJoints ? Object.keys(debug.lastJoints).length : 0;
  };
  debug.getInstances = function () {
    return instances.map(function (inst) {
      return {
        label: inst.label,
        active: inst.active,
        hasData: inst.hasData,
        alpha: inst.alpha,
        joints: inst.handle.getJoints(),
        applied: inst.lastSig
      };
    });
  };

  if (doc) {
    doc.addEventListener("visibilitychange", function () {
      if (!doc.hidden) wake();
    });
  }

  global.LivePose = {
    attach: attach,
    version: "1.0.0"
  };
})(typeof window !== "undefined" ? window : this);
