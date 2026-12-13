/* Arm natural-language console — v0 (parse + preview only).
 *
 * Self-injected UI: a 「指令」 button in the monitor topbar and a bottom drawer.
 * The parser implements the fixed Chinese command set in ARM_COMMANDS.md §1 and
 * emits the normalized JSON from §2.  If a v1 backend starts broadcasting
 * `state.arm`, the 执行 button enables and the drawer sends `arm.*` messages over
 * the page's existing socket (`window.__xlWs`); `arm.result` is rendered inline.
 *
 * Nothing in this file touches index.html / app.css and it never creates a
 * WebSocket of its own.
 */
(function () {
  "use strict";

  var RUN_HINT_V0 = "未连接手臂：当前只解析预览，不会下发";
  var HISTORY_LIMIT = 20;
  var GRIPPER_DEFAULT_MAX = 70;
  var RESULT_TIMEOUT_MS = 25000;

  var CN_DIGIT = {
    "零": 0, "〇": 0, "一": 1, "二": 2, "两": 2, "三": 3, "四": 4,
    "五": 5, "六": 6, "七": 7, "八": 8, "九": 9,
  };
  var NUMBER_RE = /^(\d+(?:\.\d+)?|[零〇一二两三四五六七八九十百]+(?:点[零〇一二两三四五六七八九十]+)?)/;
  var STOP_WORDS = ["停", "停止", "停住", "别动", "停下", "停一下"];
  var RESET_WORDS = ["复位", "归位", "回中位", "回中", "回原位", "归零"];

  /* ------------------------------------------------------------- numbers */
  function cnInt(token) {
    var section = 0;
    var num = 0;
    var seen = false;
    for (var i = 0; i < token.length; i += 1) {
      var ch = token.charAt(i);
      if (Object.prototype.hasOwnProperty.call(CN_DIGIT, ch)) {
        num = CN_DIGIT[ch];
        seen = true;
      } else if (ch === "十") {
        section += (num || 1) * 10;
        num = 0;
        seen = true;
      } else if (ch === "百") {
        section += (num || 1) * 100;
        num = 0;
        seen = true;
      } else {
        return NaN;
      }
    }
    return seen ? section + num : NaN;
  }

  function cnNumber(token) {
    if (token.indexOf("点") >= 0) {
      var parts = token.split("点");
      var whole = cnInt(parts[0] || "零");
      var frac = "";
      for (var i = 1; i < parts.length; i += 1) {
        for (var j = 0; j < parts[i].length; j += 1) {
          var digit = CN_DIGIT[parts[i].charAt(j)];
          if (digit === undefined) return NaN;
          frac += String(digit);
        }
      }
      if (!frac.length) return NaN;
      return parseFloat(String(whole) + "." + frac);
    }
    return cnInt(token);
  }

  function roundNum(value, digits) {
    var factor = Math.pow(10, digits);
    return Math.round((value + Number.EPSILON) * factor) / factor;
  }

  function fmtNum(value) {
    return String(roundNum(value, 2));
  }

  function signed(value, digits) {
    var num = Number(value) || 0;
    var text = Math.abs(num) < Math.pow(10, -digits) / 2 ? (0).toFixed(digits)
      : num.toFixed(digits);
    return (num > 0 ? "+" : "") + text;
  }

  /* -------------------------------------------------------- normalization */
  function normalizeText(text) {
    var out = String(text == null ? "" : text).trim();
    // full-width ASCII (０-９, ．, ＋, letters …) -> half-width
    out = out.replace(/[\uFF01-\uFF5E]/g, function (ch) {
      return String.fromCharCode(ch.charCodeAt(0) - 0xFEE0);
    });
    out = out.replace(/\u3000/g, " ");
    return out;
  }

  function compactText(text) {
    var out = normalizeText(text);
    out = out.replace(/[\s，,、；;]+/g, "");
    out = out.replace(/[。.!！?？~～]+$/g, "");
    out = out.replace(/^[「『“”"'（(【\[]+/, "").replace(/[」』“”"'）)】\]]+$/, "");
    out = out.replace(/^(请|帮我|麻烦|给我)+/, "");
    return out;
  }

  function stripLead(text, parts) {
    var out = text;
    for (var pass = 0; pass < 4; pass += 1) {
      var changed = false;
      for (var i = 0; i < parts.length; i += 1) {
        if (out.indexOf(parts[i]) === 0) {
          out = out.slice(parts[i].length);
          changed = true;
          break;
        }
      }
      if (!changed) break;
    }
    return out;
  }

  /* ------------------------------------------------------------- grammar */
  var MOVE_VERBS = [
    ["向前走", "x", 1], ["往前走", "x", 1], ["向前", "x", 1], ["前移", "x", 1],
    ["前进", "x", 1], ["往前", "x", 1],
    ["向后走", "x", -1], ["往后退", "x", -1], ["往后走", "x", -1], ["向后", "x", -1],
    ["后移", "x", -1], ["后退", "x", -1], ["往后", "x", -1],
    ["向左", "y", 1], ["左移", "y", 1], ["往左", "y", 1],
    ["向右", "y", -1], ["右移", "y", -1], ["往右", "y", -1],
    ["向上", "z", 1], ["上移", "z", 1], ["升高", "z", 1], ["抬升", "z", 1],
    ["上升", "z", 1], ["升起", "z", 1], ["往上", "z", 1],
    ["向下", "z", -1], ["下移", "z", -1], ["降低", "z", -1], ["下降", "z", -1],
    ["往下", "z", -1], ["降下", "z", -1],
  ];
  MOVE_VERBS.sort(function (a, b) { return b[0].length - a[0].length; });
  var MOVE_LEAD = ["移动", "平移", "大约", "大概", "走", "到", "至", "了", "约"];

  var GRIPPER_VERBS = [
    "打开到", "张开到", "张爪到", "开口到", "夹紧到", "闭合到",
    "打开", "张开", "张爪", "开爪", "开口", "松爪",
    "合爪", "闭合", "合上", "夹紧", "合拢", "闭爪",
  ];
  GRIPPER_VERBS.sort(function (a, b) { return b.length - a.length; });
  var GRIPPER_LEAD = ["到", "至", "为", "成"];

  var ROLL_VERBS = [["顺时针", 1], ["逆时针", -1]];
  var ROLL_LEAD = ["旋转", "转动", "转", "拧", "扭", "拨", "到", "至", "了"];

  function unitFor(tail, kind) {
    var unit = tail.toLowerCase();
    if (kind === "move") {
      if (!unit) return "";
      if (unit === "厘米" || unit === "公分" || unit === "cm" || unit === "㎝") return "cm";
      if (unit === "毫米" || unit === "mm" || unit === "㎜") return "mm";
      if (unit === "米" || unit === "m") return "m";
      return null;
    }
    if (kind === "gripper") {
      if (!unit) return "";
      if (unit === "毫米" || unit === "mm" || unit === "㎜") return "mm";
      if (unit === "厘米" || unit === "公分" || unit === "cm" || unit === "㎝") return "cm";
      if (unit === "米" || unit === "m") return "m";
      return null;
    }
    if (!unit || unit === "度" || unit === "°" || unit === "deg" ||
        unit === "degree" || unit === "degrees") {
      return "deg";
    }
    return null;
  }

  function toCanonical(value, unit, kind) {
    if (kind === "move") {
      if (unit === "mm") return value / 10;
      if (unit === "m") return value * 100;
      return value;
    }
    if (kind === "gripper") {
      if (unit === "cm") return value * 10;
      if (unit === "m") return value * 1000;
      return value;
    }
    return value;
  }

  function readNumber(rest, kind) {
    if (!rest) {
      return { error: "没看懂数值：试试「向前 5 厘米」" };
    }
    var match = NUMBER_RE.exec(rest);
    if (!match) {
      return { error: "没看懂数值：试试「向前 5 厘米」" };
    }
    var token = match[1];
    var value = /^\d/.test(token) ? parseFloat(token) : cnNumber(token);
    if (!isFinite(value)) {
      return { error: "没看懂数值「" + token + "」：试试阿拉伯数字或中文数字" };
    }
    var tail = rest.slice(token.length);
    tail = tail.replace(/(左右|上下|的样子)$/, "");
    var unit = unitFor(tail, kind);
    if (unit === null) {
      return { error: "没看懂单位「" + tail + "」：移动用厘米、夹爪用毫米、旋转用度" };
    }
    return { value: toCanonical(value, unit, kind), unit: unit };
  }

  function gripperMax() {
    if (armInfo) {
      var candidate = armInfo.gripper_max_mm;
      if (candidate === undefined) candidate = armInfo.gripperMaxMm;
      var parsed = Number(candidate);
      if (isFinite(parsed) && parsed > 0) return parsed;
    }
    return GRIPPER_DEFAULT_MAX;
  }

  function parseMove(rest, axis, sign, rawText) {
    var picked = readNumber(rest, "move");
    if (picked.error) return { ok: false, error: picked.error };
    var cm = picked.value;
    if (cm < 0.5 || cm > 10) {
      return { ok: false, error: "移动距离超出范围：0.5–10 厘米（收到 " + fmtNum(cm) + " 厘米）" };
    }
    var delta = { x: 0, y: 0, z: 0 };
    delta[axis] = roundNum(sign * cm / 100, 6);
    return { ok: true, cmd: { op: "move", frame: "base", delta: delta, text: rawText } };
  }

  function parseGripper(rest, rawText) {
    var picked = readNumber(rest, "gripper");
    if (picked.error) return { ok: false, error: picked.error };
    var width = picked.value;
    var max = gripperMax();
    if (width < 0 || width > max) {
      return { ok: false, error: "夹爪开口超出范围：0–" + fmtNum(max) + " 毫米（收到 " + fmtNum(width) + " 毫米）" };
    }
    return { ok: true, cmd: { op: "gripper", width_mm: roundNum(width, 2), text: rawText } };
  }

  function parseRoll(rest, sign, rawText) {
    var picked = readNumber(rest, "roll");
    if (picked.error) return { ok: false, error: picked.error };
    var deg = picked.value;
    if (deg < 1 || deg > 90) {
      return { ok: false, error: "旋转角度超出范围：1–90 度（收到 " + fmtNum(deg) + " 度）" };
    }
    return { ok: true, cmd: { op: "roll", delta_deg: roundNum(sign * deg, 2), text: rawText } };
  }

  /* 指令前缀里的「左臂 / 右臂」：剥掉后交给 parseCore，并记到 cmd.side。
     这样同一句话可以显式指定驱动哪条臂，而不用先切一个全局开关。 */
  function parseCommand(input) {
    var raw = String(input == null ? "" : input).trim();
    if (!raw) {
      return { ok: false, error: "请输入指令：比如「向前 5 厘米」" };
    }
    var compact = compactText(raw);
    if (!compact) {
      return { ok: false, error: "请输入指令：比如「向前 5 厘米」" };
    }
    var simple = compact.replace(/(吧|啊|呀|哦|嘛)+$/, "");

    var side = null;
    var m = simple.match(/^(左臂|左手|右臂|右手)/);
    if (m) {
      side = m[1].charAt(0) === "右" ? "right" : "left";
      simple = simple.slice(m[1].length).trim();
      if (!simple) {
        return { ok: false, error: "请在「左臂/右臂」后面写明动作，比如「右臂向前 5 厘米」" };
      }
    }

    var res = parseCore(raw, simple);
    if (res && res.ok && res.cmd && side) res.cmd.side = side;
    return res;
  }

  function parseCore(raw, simple) {
    if (STOP_WORDS.indexOf(simple) >= 0) {
      return { ok: true, cmd: { op: "stop", text: raw } };
    }
    if (RESET_WORDS.indexOf(simple) >= 0) {
      return { ok: true, cmd: { op: "reset", text: raw } };
    }

    for (var i = 0; i < MOVE_VERBS.length; i += 1) {
      var verb = MOVE_VERBS[i][0];
      if (simple.indexOf(verb) === 0) {
        var rest = stripLead(simple.slice(verb.length), MOVE_LEAD);
        return parseMove(rest, MOVE_VERBS[i][1], MOVE_VERBS[i][2], raw);
      }
    }

    for (var j = 0; j < GRIPPER_VERBS.length; j += 1) {
      var gripVerb = GRIPPER_VERBS[j];
      if (simple.indexOf(gripVerb) === 0) {
        var gripRest = stripLead(simple.slice(gripVerb.length), GRIPPER_LEAD);
        return parseGripper(gripRest, raw);
      }
    }

    for (var k = 0; k < ROLL_VERBS.length; k += 1) {
      var rollVerb = ROLL_VERBS[k][0];
      if (simple.indexOf(rollVerb) === 0) {
        var rollRest = stripLead(simple.slice(rollVerb.length), ROLL_LEAD);
        return parseRoll(rollRest, ROLL_VERBS[k][1], raw);
      }
    }

    return {
      ok: false,
      error: "没听懂「" + raw + "」，试试「向前 5 厘米」「张爪 60 毫米」「顺时针转 15 度」「停止」",
    };
  }

  /* ------------------------------------------------------------ page state */
  var hasArm = false;
  var armWhy = "";          // why execution is unavailable (connected/torque)
  var armInfo = null;
  var currentCmd = null;
  var pendingById = new Map();
  var history = [];
  var seq = 0;
  var hooked = false;
  var drawerOpen = false;
  var sideNow = "left";     // 当前默认驱动哪条臂
  var sideChip = null;      // 顶部那颗 左臂/右臂 胶囊

  function pendingList() {
    return Array.from(pendingById.values());
  }

  function armBusy() {
    return !!(armInfo && armInfo.busy === true);
  }

  function pendingBusy() {
    return pendingById.size > 0 || armBusy();
  }

  function wsOpen() {
    try {
      return !!(window.__xlWs && typeof window.__xlWs.isOpen === "function" &&
        window.__xlWs.isOpen());
    } catch (err) {
      return false;
    }
  }

  function nextCommandId() {
    seq += 1;
    return "c" + seq + "-" + Date.now().toString(36);
  }

  /* --------------------------------------------------------------- drawer */
  var drawer = null;
  var input = null;
  var preview = null;
  var runBtn = null;
  var hintEl = null;
  var modeEl = null;
  var chipsEl = null;
  var historyEl = null;
  var resultEl = null;

  function el(tag, className, text) {
    var node = document.createElement(tag);
    if (className) node.className = className;
    if (text !== undefined) node.textContent = text;
    return node;
  }

  var CHIP_LABELS = [
    "向前 5 厘米", "向后 5 厘米", "向上 5 厘米", "向下 5 厘米",
    "张爪 60 毫米", "合爪 20 毫米", "顺时针转 15 度", "逆时针转 15 度", "停止",
  ];

  function injectStyle() {
    if (document.getElementById("armConsoleStyles")) return;
    var style = document.createElement("style");
    style.id = "armConsoleStyles";
    style.textContent = [
      // 内联在侧栏里（不再是贴底浮层）：高度自适应，超过就内部滚动
      "#armConsoleDrawer{display:flex;flex-direction:column;height:auto;",
      "flex:1 1 auto;max-height:none;min-height:0;",
      "border-bottom:1px solid var(--line,#e4e7eb);",
      "background:var(--surface,#fff);color:var(--text,#12181f);font-size:12px;overflow:hidden;}",
      "#armConsoleDrawer[hidden]{display:none!important;}",
      "html.tab-calibration #armConsoleDrawer{display:none!important;}",

      ".armc-title>span:first-child,.armc-title small{display:none;}",
      ".armc-head-hint{display:none;}",
      ".armc-head{flex:0 0 auto;display:flex;align-items:center;gap:7px;flex-wrap:wrap;",
      "padding:9px 13px;border-bottom:1px solid var(--line,#e4e7eb);background:var(--surface,#fff);}",
      ".armc-title{display:flex;align-items:center;gap:8px;font-size:12px;font-weight:600;",
      "letter-spacing:.02em;color:var(--text,#12181f);white-space:nowrap;}",
      ".armc-title small{font-size:10.5px;font-weight:500;color:var(--text-3,#8b95a1);letter-spacing:.02em;}",
      ".armc-arm{display:inline-flex;align-items:center;height:21px;padding:0 7px;border-radius:999px;",
      ".armc-arm-right{background:var(--accent-soft,#e8f3f1);border-color:#9fd3cc;",
      "color:var(--accent-ink,#0b5f59);font-weight:600;}",
      "#armConsoleSide{height:24px;padding:0 10px;font-size:11.5px;font-weight:600;}",
      ".armc-side-tag{display:inline-flex;align-items:center;height:18px;padding:0 6px;",
      "border-radius:5px;font-size:10.5px;font-weight:600;letter-spacing:.02em;",
      "background:var(--surface-2,#fafbfc);border:1px solid var(--line,#e4e7eb);",
      "color:var(--text-2,#58636f);}",
      ".armc-side-tag.right{background:var(--accent-soft,#e8f3f1);border-color:#9fd3cc;",
      "color:var(--accent-ink,#0b5f59);}",
      "  border:1px solid var(--line,#e4e7eb);background:var(--surface-2,#fafbfc);",
      "  font-size:10.5px;font-weight:500;color:var(--text-2,#58636f);}",
      ".armc-mode{display:inline-flex;align-items:center;gap:5px;height:21px;padding:0 8px;",
      "border:1px solid var(--line,#e4e7eb);border-radius:6px;background:var(--surface-2,#fafbfc);",
      "font-size:10.5px;color:var(--text-3,#8b95a1);white-space:nowrap;}",
      ".armc-mode::before{content:'';width:5px;height:5px;border-radius:50%;background:var(--text-3,#8b95a1);}",
      ".armc-mode.ok{color:var(--accent-ink,#0b5f59);border-color:#b9ddd7;background:var(--accent-soft,#e8f3f1);}",
      ".armc-mode.ok::before{background:var(--ok,#15804a);}",
      ".armc-launch.active{background:var(--accent-soft,#e8f3f1);border-color:#9fd3cc;color:var(--accent-ink,#0b5f59);}",
      ".armc-head-tools{margin-left:auto;display:flex;align-items:center;gap:8px;",
      "min-width:0;flex-wrap:wrap;justify-content:flex-end;}",
      ".armc-head-hint{font-size:10.5px;color:var(--text-3,#8b95a1);max-width:420px;",
      "overflow:hidden;text-overflow:ellipsis;white-space:nowrap;}",

      ".armc-body{flex:1 1 auto;min-height:0;display:flex;flex-direction:column;gap:10px;",
      "padding:9px 11px 11px;overflow:hidden;}",
      ".armc-main{display:flex;flex-direction:column;gap:8px;min-width:0;flex:0 0 auto;}",
      ".armc-side{display:flex;flex-direction:column;min-width:0;flex:1 1 auto;min-height:0;",
      "border-top:1px solid var(--line,#e4e7eb);padding-top:8px;}",

      ".armc-field{display:flex;flex-direction:column;gap:4px;min-width:0;}",
      ".armc-field>span{font-size:10.5px;color:var(--text-3,#8b95a1);}",
      ".armc-input{width:100%;height:36px;padding:0 11px;border:1px solid var(--line-2,#d3d9df);",
      "border-radius:8px;background:var(--surface-2,#fafbfc);font-size:12.5px;color:var(--text,#12181f);}",
      ".armc-input:focus{outline:none;border-color:var(--accent,#0f766e);background:var(--surface,#fff);",
      "box-shadow:0 0 0 3px rgba(15,118,110,.12);}",
      ".armc-input::placeholder{color:var(--text-3,#8b95a1);}",

      ".armc-preview{border:1px solid var(--line,#e4e7eb);border-radius:8px;",
      "background:var(--surface-2,#fafbfc);padding:8px 9px;min-height:60px;",
      "display:flex;flex-direction:column;gap:5px;overflow:hidden;}",
      ".armc-preview-top{display:flex;align-items:baseline;gap:8px;min-width:0;flex-wrap:wrap;}",
      ".armc-op{display:inline-flex;align-items:center;height:20px;padding:0 7px;border-radius:5px;",
      "background:var(--accent-soft,#e8f3f1);color:var(--accent-ink,#0b5f59);",
      "font-family:var(--mono,monospace);font-size:10.5px;font-weight:600;letter-spacing:.02em;}",
      ".armc-preview-main{font-family:var(--mono,monospace);font-size:12px;color:var(--text,#12181f);",
      "font-variant-numeric:tabular-nums;overflow-wrap:anywhere;}",
      ".armc-preview-sub{font-size:10.5px;line-height:1.45;color:var(--text-3,#8b95a1);}",
      ".armc-json{margin:1px 0 0;padding:5px 7px;border-radius:6px;background:var(--surface-3,#f0f2f4);",
      "font-family:var(--mono,monospace);font-size:10px;line-height:1.45;color:var(--text-2,#58636f);",
      "white-space:pre-wrap;overflow-wrap:anywhere;max-height:36px;overflow:auto;display:none;}",
      ".armc-empty{font-size:11.5px;color:var(--text-3,#8b95a1);line-height:1.6;}",
      ".armc-empty b{display:block;font-weight:500;color:var(--text-2,#58636f);}",
      ".armc-error{font-size:11.5px;line-height:1.55;color:var(--danger,#c22b2b);}",

      ".armc-actions{display:flex;align-items:center;gap:8px;flex-wrap:wrap;}",
      ".armc-hint{flex:1 1 180px;min-width:0;font-size:10.5px;line-height:1.45;color:var(--text-3,#8b95a1);}",
      ".armc-hint.warn{color:var(--warn,#b26a04);}",
      ".armc-hint.ok{color:var(--ok,#15804a);}",
      ".armc-result{border:1px solid transparent;border-radius:6px;padding:6px 9px;",
      "font-size:11px;line-height:1.5;overflow-wrap:anywhere;}",
      ".armc-result[hidden]{display:none!important;}",
      ".armc-result.pending{background:var(--warn-soft,#fdf3e2);border-color:#ecd9b4;color:var(--warn,#b26a04);}",
      ".armc-result.ok{background:var(--ok-soft,#e9f6ee);border-color:#c5e6d3;color:var(--ok,#15804a);}",
      ".armc-result.warn{background:var(--warn-soft,#fdf3e2);border-color:#ecd9b4;color:var(--warn,#b26a04);}",
      ".armc-result.err{background:var(--danger-soft,#fdeceb);border-color:#f0cdc9;color:var(--danger,#c22b2b);}",
      ".armc-result.info{background:var(--surface-3,#f0f2f4);border-color:var(--line,#e4e7eb);color:var(--text-2,#58636f);}",

      ".armc-chips{display:flex;flex-wrap:wrap;gap:5px;align-items:center;}",
      ".armc-chips-label{font-size:10px;color:var(--text-3,#8b95a1);margin-right:2px;}",
      ".armc-chip{height:22px;padding:0 7px;border:1px solid var(--line,#e4e7eb);border-radius:6px;",
      "background:var(--surface,#fff);color:var(--text-2,#58636f);font-size:11px;line-height:1;",
      "white-space:nowrap;transition:background .12s,border-color .12s,color .12s;}",
      ".armc-chip:hover{background:var(--accent-soft,#e8f3f1);border-color:#b9ddd7;color:var(--accent-ink,#0b5f59);}",

      ".armc-side-head{flex:0 0 auto;display:flex;align-items:center;justify-content:space-between;",
      "gap:8px;padding-bottom:6px;border-bottom:1px solid var(--line,#e4e7eb);}",
      ".armc-side-head b{font-size:10.5px;font-weight:600;letter-spacing:.04em;color:var(--text-3,#8b95a1);}",
      ".armc-history{flex:1 1 auto;min-height:0;list-style:none;margin:0;padding:6px 2px 0 0;",
      "overflow-y:auto;display:flex;flex-direction:column;gap:4px;}",
      ".armc-hist{border:1px solid var(--line,#e4e7eb);border-radius:6px;background:var(--surface-2,#fafbfc);",
      "padding:5px 8px;min-width:0;}",
      ".armc-hist-text{display:block;font-size:11.5px;color:var(--text,#12181f);overflow:hidden;",
      "text-overflow:ellipsis;white-space:nowrap;}",
      ".armc-hist-meta{display:flex;align-items:center;justify-content:space-between;gap:6px;",
      "font-size:10px;color:var(--text-3,#8b95a1);margin-top:1px;}",
      ".armc-hist-code{display:block;font-family:var(--mono,monospace);font-size:9.5px;color:var(--text-3,#8b95a1);",
      "margin-top:1px;overflow:hidden;text-overflow:ellipsis;white-space:nowrap;}",
      ".armc-hist-detail{display:block;font-size:10px;line-height:1.45;color:var(--text-2,#58636f);",
      "margin-top:2px;overflow-wrap:anywhere;}",
      ".armc-hist-status{font-size:10px;}",
      ".armc-hist-status.ok{color:var(--ok,#15804a);}",
      ".armc-hist-status.bad{color:var(--danger,#c22b2b);}",
      ".armc-hist-status.warn{color:var(--warn,#b26a04);}",
      ".armc-history-empty{font-size:10.5px;color:var(--text-3,#8b95a1);padding:5px 2px;line-height:1.5;}",

      "@media (max-width:760px){",
      ".armc-head{padding:8px 10px;}",
      ".armc-head-hint{display:none;}",
      ".armc-body{grid-template-columns:minmax(0,1fr);gap:10px;padding:10px;overflow-y:auto;}",
      ".armc-main{overflow:visible;}",
      ".armc-side{border-left:0;border-top:1px solid var(--line,#e4e7eb);padding:8px 0 0;",
      "max-height:150px;}",
      ".armc-input{font-size:16px;height:38px;}",
      ".armc-title small{display:none;}",
      "}",
      /* ---- 侧栏紧凑化：去掉重复入口，把纵向长度压下来 ---- */
      // 折叠由外层 <details> 的标题负责，「收起」按钮是重复入口
      "#armConsoleClose{display:none;}",
      // 「取消」和折叠标题同义，留着只会让人犹豫点哪个
      "#armConsoleCancel{display:none;}",
      // 字段上方那行说明由 placeholder 承担，省掉一整行
      ".armc-field>span{display:none;}",
      // 常用指令改成横向滚动，不要换行堆三行
      ".armc-chips{flex-wrap:nowrap;overflow-x:auto;overflow-y:hidden;",
      "padding-bottom:2px;-webkit-overflow-scrolling:touch;}",
      ".armc-chips::-webkit-scrollbar{height:0;}",
      // 历史限高，避免把整个面板顶长
      ".armc-side{max-height:132px;overflow:hidden;}",
      ".armc-history{overflow-y:auto;max-height:104px;}",
      // 预览框收紧
      ".armc-preview{padding:6px 9px;}",
      ".armc-head{padding:7px 11px;}",
      ".armc-body{padding:8px 11px 10px;gap:7px;}",
    ].join("");
    document.head.appendChild(style);
  }

  function injectDrawer() {
    var section = el("section", "armc-drawer");
    section.id = "armConsoleDrawer";
    section.setAttribute("role", "dialog");
    section.setAttribute("aria-modal", "false");
    section.setAttribute("aria-label", "手部指令台");

    var head = el("div", "armc-head");
    var title = el("div", "armc-title");
    title.appendChild(el("span", "", "指令台"));
    title.appendChild(el("small", "", "手部自然语言 · 解析预览"));
    sideChip = el("span", "armc-arm", sideLabel());
    sideChip.id = "armConsoleSide";
    sideChip.title = "点击切换：左臂 / 右臂";
    sideChip.style.cursor = "pointer";
    sideChip.addEventListener("click", function () {
      sideNow = sideNow === "left" ? "right" : "left";
      renderSide();
      handleInput();          // 重新解析，让预览里的 side 跟着变
    });
    title.appendChild(sideChip);
    modeEl = el("span", "armc-mode", "仅预览");
    modeEl.id = "armConsoleMode";
    title.appendChild(modeEl);
    head.appendChild(title);

    var tools = el("div", "armc-head-tools");
    var headHint = el("span", "armc-head-hint", "输入中文指令，回车或点「执行」");
    headHint.id = "armConsoleHeadHint";
    tools.appendChild(headHint);
    var closeBtn = el("button", "btn tiny", "收起");
    closeBtn.type = "button";
    closeBtn.id = "armConsoleClose";
    closeBtn.title = "关闭指令台（ESC）";
    tools.appendChild(closeBtn);
    head.appendChild(tools);
    section.appendChild(head);

    var body = el("div", "armc-body");
    var main = el("div", "armc-main");

    var field = el("label", "armc-field");
    field.appendChild(el("span", "", "指令（中文数字 / 全角 / 单位可省略）"));
    input = document.createElement("input");
    input.id = "armConsoleInput";
    input.className = "armc-input";
    input.type = "text";
    input.autocomplete = "off";
    input.spellcheck = false;
    input.placeholder = "比如：向前 5 厘米";
    input.setAttribute("aria-label", "手部自然语言指令");
    field.appendChild(input);
    main.appendChild(field);

    preview = el("div", "armc-preview");
    preview.id = "armConsolePreview";
    preview.setAttribute("aria-live", "polite");
    main.appendChild(preview);

    var actions = el("div", "armc-actions");
    runBtn = el("button", "btn primary", "执行");
    runBtn.type = "button";
    runBtn.id = "armConsoleRun";
    runBtn.disabled = true;
    runBtn.title = RUN_HINT_V0;
    actions.appendChild(runBtn);
    var cancelBtn = el("button", "btn", "取消");
    cancelBtn.type = "button";
    cancelBtn.id = "armConsoleCancel";
    cancelBtn.title = "关闭指令台";
    actions.appendChild(cancelBtn);
    hintEl = el("span", "armc-hint", RUN_HINT_V0);
    hintEl.id = "armConsoleHint";
    actions.appendChild(hintEl);
    main.appendChild(actions);

    resultEl = el("div", "armc-result");
    resultEl.id = "armConsoleResult";
    resultEl.hidden = true;
    main.appendChild(resultEl);

    chipsEl = el("div", "armc-chips");
    chipsEl.id = "armConsoleChips";
    var chipLabel = el("span", "armc-chips-label", "常用");
    chipsEl.appendChild(chipLabel);
    CHIP_LABELS.forEach(function (label) {
      var chip = el("button", "armc-chip", label);
      chip.type = "button";
      chip.title = "填入并预览：" + label;
      chip.addEventListener("click", function () {
        input.value = label;
        handleInput();
        submitCommand();
      });
      chipsEl.appendChild(chip);
    });
    main.appendChild(chipsEl);
    body.appendChild(main);

    var side = el("div", "armc-side");
    var sideHead = el("div", "armc-side-head");
    sideHead.appendChild(el("b", "", "历史 · 最近 20 条"));
    var clearBtn = el("button", "btn tiny", "清空");
    clearBtn.type = "button";
    clearBtn.id = "armConsoleClear";
    clearBtn.title = "清空解析/执行历史";
    clearBtn.addEventListener("click", function () {
      history.length = 0;
      setResult("", "");
      renderHistory();
    });
    sideHead.appendChild(clearBtn);
    side.appendChild(sideHead);
    historyEl = el("ol", "armc-history");
    historyEl.id = "armConsoleHistory";
    side.appendChild(historyEl);
    body.appendChild(side);
    section.appendChild(body);

    // 指令台现在是贴底浮层，直接挂在 body 上，不再依赖右侧面板里的容器
    var host = document.getElementById("armCmdHost") ||
               document.getElementById("monCmdHost") || document.body;
    host.appendChild(section);

    closeBtn.addEventListener("click", closeDrawer);
    cancelBtn.addEventListener("click", closeDrawer);
    runBtn.addEventListener("click", submitCommand);

    input.addEventListener("input", handleInput);
    input.addEventListener("keydown", function (event) {
      if (event.key === "Enter") {
        event.preventDefault();
        submitCommand();
      }
    });

    renderEmptyPreview();
    renderHistory();
    return section;
  }

  /* ------------------------------------------------------------- preview */
  function describeCommand(cmd) {
    if (cmd.op === "move") {
      var axis = "x";
      if (Math.abs(cmd.delta.y) > 0) axis = "y";
      if (Math.abs(cmd.delta.z) > 0) axis = "z";
      return {
        main: axis + " " + signed(cmd.delta[axis] * 100, 2) + " cm · delta." + axis +
          " = " + signed(cmd.delta[axis], 3) + " m",
        sub: "沿底座坐标系相对移动（frame: base；+x 前 / +y 左 / +z 上）",
      };
    }
    if (cmd.op === "gripper") {
      return {
        main: "开口 " + fmtNum(cmd.width_mm) + " mm · width_mm = " + fmtNum(cmd.width_mm),
        sub: "夹爪开口宽度（0–" + fmtNum(gripperMax()) + " mm）",
      };
    }
    if (cmd.op === "roll") {
      return {
        main: (cmd.delta_deg > 0 ? "顺时针 " : "逆时针 ") + signed(cmd.delta_deg, 1) +
          "° · delta_deg = " + signed(cmd.delta_deg, 1),
        sub: "绕前臂轴旋转（正 = 从机器人后方看向爪子时顺时针）",
      };
    }
    if (cmd.op === "stop") {
      return { main: "立即停止 · arm.stop", sub: "清空目标，立即生效（即使正在执行）" };
    }
    return { main: "回中位 · arm.reset", sub: "回到中位姿态（v1 使用 all_mid）" };
  }

  function sideLabel() {
    return sideNow === "left" ? "左臂" : "右臂";
  }

  /* 把当前侧别同步到胶囊上；显式前缀（"右臂…"）也会把这里改过来，
     所以用户看到的永远是"这条指令会驱动哪条臂"。 */
  function renderSide() {
    if (sideChip) {
      sideChip.textContent = sideLabel();
      sideChip.classList.toggle("armc-arm-right", sideNow === "right");
    }
  }

  function renderPreview(cmd) {
    if (cmd && cmd.side && cmd.side !== sideNow) {
      sideNow = cmd.side;
    }
    renderSide();
    cmd.side = sideNow;
    var desc = describeCommand(cmd);
    var top = el("div", "armc-preview-top");
    var sideTag = el("span", "armc-side-tag" + (sideNow === "right" ? " right" : ""),
                     sideNow === "left" ? "左臂" : "右臂");
    top.appendChild(sideTag);
    top.appendChild(el("span", "armc-op", cmd.op));
    top.appendChild(el("span", "armc-preview-main", desc.main));
    var json = el("pre", "armc-json", JSON.stringify(cmd));
    preview.replaceChildren(top, el("div", "armc-preview-sub", desc.sub), json);
    preview.dataset.op = cmd.op;
    preview.dataset.cmd = JSON.stringify(cmd);
  }

  function renderEmptyPreview() {
    var empty = el("div", "armc-empty");
    empty.appendChild(el("b", "", "输入中文指令，这里显示解析结果"));
    empty.appendChild(document.createTextNode(
      "例如：向前 5 厘米 · 张爪 60 毫米 · 顺时针转 15 度 · 停止"));
    preview.replaceChildren(empty);
    preview.dataset.op = "";
    preview.dataset.cmd = "";
  }

  function renderError(message) {
    var box = el("div", "armc-error", message);
    box.setAttribute("role", "alert");
    preview.replaceChildren(box);
    preview.dataset.op = "error";
    preview.dataset.cmd = "";
  }

  /* --------------------------------------------------------------- state */
  function updateMode() {
    if (!modeEl) return;
    modeEl.textContent = hasArm ? "可执行" : "仅预览";
    modeEl.className = "armc-mode" + (hasArm ? " ok" : "");
  }

  function updateHint() {
    if (!hintEl) return;
    var text = armWhy || RUN_HINT_V0;
    var cls = "armc-hint";
    if (hasArm) {
      if (pendingList().length) {
        text = "正在执行… 等待 arm.result（" +
          pendingList().map(function (item) { return item.id; }).join("、") + "）";
        cls += " warn";
      } else if (armBusy()) {
        text = "手臂执行中… 可发「停止」立即中止";
        cls += " warn";
      } else if (!wsOpen()) {
        text = "未连接：WebSocket 未打开，暂时不能执行";
        cls += " warn";
      } else {
        text = "手臂已连接 · 可以执行";
        cls += " ok";
      }
    }
    hintEl.textContent = text;
    hintEl.className = cls;
    updateMode();
  }

  function updateRunState() {
    if (!runBtn) return;
    var isStop = !!currentCmd && currentCmd.op === "stop";
    // arm.stop may be sent while another action is in flight (§5); every other
    // action waits for the current arm.result.
    var can = !!currentCmd && hasArm && wsOpen() && (!pendingBusy() || isStop);
    runBtn.disabled = !can;
    if (can) {
      runBtn.title = isStop && pendingBusy()
        ? "停止可立即下发（即使手臂正在执行）"
        : "下发 " + wireType(currentCmd.op) + " 指令";
    } else if (!hasArm) {
      runBtn.title = armWhy || RUN_HINT_V0;
    } else if (pendingBusy()) {
      runBtn.title = "上一条指令还在执行，等待 arm.result（可用「停止」立即中止）";
    } else if (!currentCmd) {
      runBtn.title = "先输入一条有效指令";
    } else {
      runBtn.title = "WebSocket 未连接，无法下发";
    }
  }

  function setResult(kind, text) {
    if (!resultEl) return;
    resultEl.className = "armc-result" + (kind ? " " + kind : "");
    resultEl.textContent = text || "";
    resultEl.hidden = !text;
  }

  function handleInput() {
    if (!input || !String(input.value).trim()) {
      currentCmd = null;
      renderEmptyPreview();
      if (!pendingBusy()) setResult("", "");
      updateRunState();
      updateHint();
      return;
    }
    var parsed = parseCommand(input.value);
    if (!parsed.ok) {
      currentCmd = null;
      renderError(parsed.error);
      if (!pendingBusy()) setResult("", "");
    } else {
      currentCmd = parsed.cmd;
      renderPreview(parsed.cmd);
      if (!pendingBusy()) setResult("", "");
    }
    updateRunState();
    updateHint();
  }

  /* ------------------------------------------------------------- history */
  function summaryOf(cmd) {
    if (cmd.op === "move") {
      var axis = "x";
      if (Math.abs(cmd.delta.y) > 0) axis = "y";
      if (Math.abs(cmd.delta.z) > 0) axis = "z";
      return "move " + axis + " " + signed(cmd.delta[axis] * 100, 1) + " cm";
    }
    if (cmd.op === "gripper") return "gripper " + fmtNum(cmd.width_mm) + " mm";
    if (cmd.op === "roll") return "roll " + signed(cmd.delta_deg, 1) + "°";
    return cmd.op;
  }

  function addHistory(text, cmd, status, detail) {
    var item = {
      text: text,
      cmd: cmd,
      status: status,
      detail: detail || "",
      at: new Date(),
    };
    history.unshift(item);
    if (history.length > HISTORY_LIMIT) history.length = HISTORY_LIMIT;
    renderHistory();
    return item;
  }

  function statusLabel(status) {
    if (status === "ok") return "成功";
    if (status === "partial") return "部分执行";
    if (status === "fail") return "失败";
    if (status === "sent") return "已发送";
    return "仅预览";
  }

  function statusClass(status) {
    if (status === "ok") return "ok";
    if (status === "partial") return "warn";
    if (status === "fail") return "bad";
    if (status === "sent") return "warn";
    return "";
  }

  function formatTime(date) {
    try {
      return date.toLocaleTimeString("en-GB", { hour12: false });
    } catch (err) {
      return "";
    }
  }

  function renderHistory() {
    if (!historyEl) return;
    historyEl.replaceChildren();
    if (!history.length) {
      historyEl.appendChild(el("li", "armc-history-empty",
        "暂无历史。解析成功或下发指令后会记录在这里（最多 20 条）。"));
      return;
    }
    history.forEach(function (item) {
      var li = el("li", "armc-hist");
      var text = el("span", "armc-hist-text", item.text);
      text.title = item.text;
      li.appendChild(text);
      var meta = el("span", "armc-hist-meta");
      var status = el("span", "armc-hist-status " + statusClass(item.status),
        statusLabel(item.status));
      var time = el("time", "", formatTime(item.at));
      meta.appendChild(status);
      meta.appendChild(time);
      li.appendChild(meta);
      if (item.cmd) {
        var code = el("code", "armc-hist-code", summaryOf(item.cmd));
        li.appendChild(code);
      }
      if (item.detail) {
        li.appendChild(el("span", "armc-hist-detail", item.detail));
      }
      historyEl.appendChild(li);
    });
  }

  /* ----------------------------------------------------------- execution */
  function wireType(op) {
    return "arm." + op;
  }

  function wireMessage(cmd, id) {
    // side 缺省时由服务端沿用上一次的选择（默认左臂）
    var msg;
    if (cmd.op === "move") {
      msg = { type: "arm.move", id: id, frame: cmd.frame, delta: cmd.delta };
    } else if (cmd.op === "gripper") {
      msg = { type: "arm.gripper", id: id, width_mm: cmd.width_mm };
    } else if (cmd.op === "roll") {
      msg = { type: "arm.roll", id: id, delta_deg: cmd.delta_deg };
    } else if (cmd.op === "stop") {
      msg = { type: "arm.stop", id: id };
    } else {
      msg = { type: "arm.reset", id: id };
    }
    msg.side = cmd.side || sideNow;
    return msg;
  }

  function formatApplied(applied) {
    if (applied == null) return "";
    if (typeof applied === "number") return "实际值 " + fmtNum(applied);
    if (typeof applied !== "object") return String(applied);
    if (applied.x !== undefined || applied.y !== undefined || applied.z !== undefined) {
      var cm = function (key) {
        return signed((Number(applied[key]) || 0) * 100, 1);
      };
      return "实际位移 x " + cm("x") + " cm · y " + cm("y") + " cm · z " + cm("z") + " cm";
    }
    if (applied.width_mm !== undefined) {
      return "实际开口 " + fmtNum(applied.width_mm) + " mm";
    }
    if (applied.delta_deg !== undefined) {
      return "实际旋转 " + signed(applied.delta_deg, 1) + "°";
    }
    return "";
  }

  function submitCommand() {
    if (!input) return;
    var parsed = parseCommand(input.value);
    if (!parsed.ok) {
      currentCmd = null;
      renderError(parsed.error);
      if (!pendingBusy()) setResult("", "");
      updateRunState();
      updateHint();
      return;
    }
    currentCmd = parsed.cmd;
    renderPreview(parsed.cmd);
    updateHint();
    updateRunState();

    var text = String(input.value).trim();
    if (!hasArm) {
      addHistory(text, parsed.cmd, "preview", "v0 仅解析预览，未下发");
      setResult("info", "仅解析预览（未下发）：" + summaryOf(parsed.cmd));
      return;
    }
    if (pendingBusy() && parsed.cmd.op !== "stop") {
      var blocking = pendingList()[0];
      setResult("err", "上一条指令还在执行（" + blocking.id +
        "），请等待 arm.result，或输入「停止」立即中止。");
      addHistory(text, parsed.cmd, "fail", "被拒绝：上一条指令仍在执行");
      return;
    }
    if (!wsOpen()) {
      setResult("err", "WebSocket 未连接，无法下发；请先确认机器人在线。");
      addHistory(text, parsed.cmd, "fail", "未发送：WebSocket 未连接");
      return;
    }

    var id = nextCommandId();
    var wire = wireMessage(parsed.cmd, id);
    var entry = addHistory(text, parsed.cmd, "sent", "等待 arm.result（" + id + "）…");
    var record = { id: id, cmd: parsed.cmd, entry: entry, timer: null };
    pendingById.set(id, record);
    try {
      window.__xlWs.send(wire);
    } catch (err) {
      pendingById.delete(id);
      entry.status = "fail";
      entry.detail = "发送失败：" + (err && err.message ? err.message : String(err));
      renderHistory();
      setResult("err", entry.detail);
      updateRunState();
      return;
    }
    record.timer = setTimeout(function () {
      if (pendingById.get(id) !== record) return;
      pendingById.delete(id);
      record.entry.status = "fail";
      record.entry.detail = "等待 arm.result 超时（" +
        Math.round(RESULT_TIMEOUT_MS / 1000) + " 秒）";
      renderHistory();
      setResult("err", "等待 arm.result 超时（" +
        Math.round(RESULT_TIMEOUT_MS / 1000) +
        " 秒）：请检查连接、后端 watchdog 或急停状态。");
      updateHint();
      updateRunState();
    }, RESULT_TIMEOUT_MS);
    setResult("pending", "已发送 " + wire.type + " · " + id + "，等待 arm.result…");
    updateHint();
    updateRunState();
  }

  function handleArmResult(msg) {
    if (!msg || typeof msg !== "object") return;
    var id = String(msg.id == null ? "" : msg.id);
    var ok = msg.ok === true;
    var message = msg.message == null ? "" : String(msg.message);
    var applied = formatApplied(msg.applied);
    // ok:true with reachable:false means "moved as far as the workspace allows":
    // calling that "成功" while the message says 不可达 looks broken.
    var partial = ok && msg.reachable === false;
    var parts = [ok ? (partial ? "部分执行" : "成功") : "失败"];
    if (message) parts.push(message);
    if (applied && !partial) parts.push(applied);
    var summary = parts.join(" · ");

    if (msg.arm && typeof msg.arm === "object") {
      armInfo = msg.arm;
      hasArm = true;
    }

    var record = id ? pendingById.get(id) : null;
    if (!record && !id && pendingById.size === 1) record = pendingList()[0];
    if (record) {
      clearTimeout(record.timer);
      pendingById.delete(record.id);
      record.entry.status = ok ? (partial ? "partial" : "ok") : "fail";
      record.entry.detail = summary;
      renderHistory();
      setResult(ok ? (partial ? "warn" : "ok") : "err", summary);
    } else if (id) {
      // A result for another client / an older command: still surface it.
      setResult(ok ? (partial ? "warn" : "ok") : "err", summary);
    }
    updateHint();
    updateRunState();
  }

  function handleMessage(msg) {
    if (!msg || typeof msg !== "object") return;
    var stateObj = null;
    if (msg.type === "state") stateObj = msg;
    if (msg.type === "hello" && msg.state && typeof msg.state === "object") stateObj = msg.state;
    if (stateObj && Object.prototype.hasOwnProperty.call(stateObj, "arm")) {
      armInfo = stateObj.arm && typeof stateObj.arm === "object" ? stateObj.arm : null;
      var connected = stateObj.connected !== false;
      var torque = stateObj.torque !== false;
      hasArm = !!armInfo && connected && torque;
      if (!connected) armWhy = "机器人未连接：当前只解析预览";
      else if (!torque) armWhy = "力矩未使能：先点顶栏「上力矩」";
      else armWhy = "";
      updateHint();
      updateRunState();
    }
    if (msg.type === "arm.result") handleArmResult(msg);
  }

  function hookSocket() {
    if (hooked) return true;
    var api = window.__xlWs;
    if (!api || typeof api.onMessage !== "function") return false;
    try {
      api.onMessage(handleMessage);
      hooked = true;
      return true;
    } catch (err) {
      return false;
    }
  }

  /* --------------------------------------------------------- open / close */
  function openDrawer() {
    if (!drawer) return;
    if (document.documentElement.classList.contains("tab-calibration")) return;
    drawerOpen = true;
    if (drawer) drawer.hidden = false;
    if (window.__controlMode) window.__controlMode("arm");
    handleInput();
    hookSocket();
    updateHint();
    updateRunState();
    try {
      input.focus({ preventScroll: true });
    } catch (err) {
      try { input.focus(); } catch (ignored) { /* ignore */ }
    }
  }

  function closeDrawer() {
    drawerOpen = false;
    if (window.__controlMode) window.__controlMode("base");
  }

  function syncTabVisibility() {
    if (document.documentElement.classList.contains("tab-calibration")) {
      drawerOpen = false;
      if (window.__controlMode) window.__controlMode("base");
    }
  }

  /* ------------------------------------------------------------ bootstrap */
  function boot() {
    injectStyle();
    drawer = injectDrawer();
    if (!drawer) return;

    // 指令台固定在「手臂」tab 里：是否可见由 controlPanel 的 data-mode 决定
    var panel = document.getElementById("controlPanel");
    if (panel) {
      var syncMode = function () {
        drawerOpen = panel.dataset.mode === "arm";
        if (drawerOpen) {
          updateHint();
          updateRunState();
        }
      };
      new MutationObserver(syncMode).observe(
        panel, { attributes: true, attributeFilter: ["data-mode"] });
      syncMode();
    }

    // 页面刚打开时对齐服务端的侧别（否则刷新后胶囊总是显示"左臂"）
    fetch("/api/state").then(function (r) { return r.json(); }).then(function (d) {
      var sd = d && d.arm && d.arm.side;
      if (sd === "left" || sd === "right") {
        sideNow = sd;
        renderSide();
        handleInput();
      }
    }).catch(function () { /* 未连接时忽略 */ });

    hookSocket();
    if (!hooked) {
      var tries = 0;
      var retry = setInterval(function () {
        tries += 1;
        if (hookSocket() || tries > 40) clearInterval(retry);
      }, 100);
    }

    updateMode();
    updateHint();
    updateRunState();
    renderEmptyPreview();
    renderHistory();
    syncTabVisibility();

    new MutationObserver(syncTabVisibility).observe(document.documentElement, {
      attributes: true,
      attributeFilter: ["class"],
    });

    document.addEventListener("keydown", function (event) {
      if (!drawerOpen) return;
      if (event.key === "Escape" || event.key === "Esc") {
        closeDrawer();
        return;
      }
      // Keep base WASD/QE teleop from firing while the instruction drawer owns
      // the keyboard focus (the input itself is excluded).
      if (document.activeElement !== input && /^[wasdqe]$/i.test(event.key || "")) {
        event.stopPropagation();
      }
    }, true);

    // WebSocket open/close is not observable through __xlWs; poll cheaply while
    // the drawer is open so the 执行 button reflects reality.
    setInterval(function () {
      if (!drawerOpen) return;
      updateHint();
      updateRunState();
    }, 800);

    window.__ARM_CONSOLE__ = {
      open: openDrawer,
      close: closeDrawer,
      isOpen: function () { return drawerOpen; },
      parse: function (text) { return parseCommand(text); },
      handleMessage: handleMessage,
      snapshot: function () {
        return {
          open: drawerOpen,
          hasArm: hasArm,
          pending: pendingList().map(function (item) { return item.id; }),
          history: history.length,
          cmd: currentCmd,
        };
      },
    };
  }

  window.__ARM_PARSE__ = function (text) {
    try {
      var parsed = parseCommand(text);
      if (!parsed.ok) return { ok: false, error: parsed.error };
      return { ok: true, cmd: parsed.cmd };
    } catch (err) {
      return { ok: false, error: "解析失败：" + (err && err.message ? err.message : String(err)) };
    }
  };

  if (document.readyState === "loading") {
    document.addEventListener("DOMContentLoaded", boot);
  } else {
    boot();
  }
})();
