/* Calibration v2 — one message path for real WS and local simulation. */
(function () {
  "use strict";
  const CATALOG = [
    { name: "left_arm_shoulder_pan", board: "A", id: 1, cn: "左臂 肩部回转", homing: -1100, range: [0, 2680] },
    { name: "left_arm_shoulder_lift", board: "A", id: 2, cn: "左臂 肩部抬升", homing: -1466, range: [30, 2430] },
    { name: "left_arm_elbow_flex", board: "A", id: 3, cn: "左臂 肘部", homing: -864, range: [0, 2221] },
    { name: "left_arm_wrist_flex", board: "A", id: 4, cn: "左臂 腕部俯仰", homing: -1372, range: [45, 2380] },
    { name: "left_arm_wrist_roll", board: "A", id: 5, cn: "左臂 腕部回转", homing: 651, range: [60, 3800] },
    { name: "left_arm_gripper", board: "A", id: 6, cn: "左臂 夹爪", homing: -327, range: [25, 1486] },
    { name: "head_motor_1", board: "A", id: 7, cn: "头部 pan", homing: -1613, range: [209, 3069] },
    { name: "head_motor_2", board: "A", id: 8, cn: "头部 tilt", homing: 1794, range: [400, 2820] },
    { name: "right_arm_shoulder_pan", board: "B", id: 1, cn: "右臂 肩部回转", homing: -1390, range: [33, 2778] },
    { name: "right_arm_shoulder_lift", board: "B", id: 2, cn: "右臂 肩部抬升", homing: -1758, range: [28, 2375] },
    { name: "right_arm_elbow_flex", board: "B", id: 3, cn: "右臂 肘部", homing: 642, range: [50, 2285] },
    { name: "right_arm_wrist_flex", board: "B", id: 4, cn: "右臂 腕部俯仰", homing: -1445, range: [100, 2527] },
    { name: "right_arm_wrist_roll", board: "B", id: 5, cn: "右臂 腕部回转", homing: -661, range: [60, 3900] },
    { name: "right_arm_gripper", board: "B", id: 6, cn: "右臂 夹爪", homing: -1112, range: [12, 1487] },
    { name: "base_left_wheel", board: "B", id: 7, cn: "底盘 左轮", homing: 0, range: [0, 4095], kind: "velocity" },
    { name: "base_back_wheel", board: "B", id: 8, cn: "底盘 后轮", homing: 0, range: [0, 4095], kind: "velocity" },
    { name: "base_right_wheel", board: "B", id: 9, cn: "底盘 右轮", homing: 0, range: [0, 4095], kind: "velocity" },
  ];

  const $ = id => document.getElementById(id);
  const params = new URLSearchParams(location.search);
  const MOCK = params.get("mock") === "1" || !!window.__XL_MOCK;
  const STATIC_BASE = window.__XL_STATIC_BASE || "/static/";
  const FRAMING_ORDER = ["full", "upper", "base"];
  const FRAMING_LABELS = {full:"整机", upper:"上半身", base:"底盘"};
  // 离线板（B 未连接）不要用行程中点“猜”姿态：用 initial_pose 的原始值，
  // 这样 3D 里两只手臂是对称的，不会一只竖直、一只折下来。
  const OFFLINE_POSE = {
    left_arm_shoulder_pan:1338, left_arm_shoulder_lift:1229,
    left_arm_elbow_flex:2, left_arm_wrist_flex:1217,
    left_arm_wrist_roll:1953, left_arm_gripper:25,
    right_arm_shoulder_pan:1414, right_arm_shoulder_lift:1200,
    right_arm_elbow_flex:47, right_arm_wrist_flex:1317,
    right_arm_wrist_roll:1951, right_arm_gripper:24,
    head_motor_1:1377, head_motor_2:1233,
  };
  const state = {mock:MOCK, tab:params.get("tab") === "calibration" ? "calibration":"monitor",
    activated:false, connected:false, board:null, sim:MOCK, identifying:false, motors:new Map(), selected:null,
    recording:null, pending:null, busy:null, queue:[], queueTotal:0, results:{}, error:"",
    viewer:null, viewerStatus:"idle", framing:"full", last3dJoint:null, viewerCalibCalls:0, livePose:null};
  const esc = v => String(v == null ? "" : v).replace(/[&<>"']/g,c=>({"&":"&amp;","<":"&lt;",">":"&gt;",'"':"&quot;","'":"&#39;"}[c]));
  const num = (v,f) => v == null || !Number.isFinite(Number(v)) ? f : Number(v);
  const clamp = (v,a,b) => Math.max(a,Math.min(b,v));
  const midOf = m => Math.round((m.range[0]+m.range[1])/2);
  function log(text,level) { const el=document.createElement("div"); el.className="line "+(level||"info"); el.textContent=new Date().toLocaleTimeString("en-GB")+"  "+text; $("calLog").appendChild(el); while($("calLog").children.length>200) $("calLog").firstChild.remove(); }
  function toast(text) { log(text,"warn"); }
  function updateDebug() {}
  function chip(m) {
    if (m.drift && (num(m.drift.homing,0)!==0 || (m.drift.limits||[]).some(v=>num(v,0)!==0))) return ["有漂移","err"];
    if (m.stale_reason) return ["可能失效","warn"];
    if (m.verified_session === true) return ["本次已验","ok"];
    if (m.status === "draft" || m.measure) return ["待写入","draft"];
    // "有记录" = the JSON has values but this install never wrote them; that is
    // the honest label for a board that was calibrated on another machine.
    if (m.status === "calibrated") return [m.written_at ? "已写入" : "有记录","written"];
    return ["无记录","todo"];
  }
  const badge = m => {const [t,c]=chip(m);return '<span class="st '+c+'">'+t+'</span>';};
  function isArm(m) {return !!m && String(m.name||"").indexOf("arm") >= 0;}
  function mode() {
    if (state.busy) return "busy";
    const m=state.motors.get(state.selected);
    if (!m) return "empty";
    if (state.recording && state.recording.name===m.name) return "recording";
    if (m.measure) return "preview";
    if (state.results[m.name]) return "done";
    return "idle";
  }
  function button(act,text,disabled,cls) {return '<button class="btn '+(cls||"")+'" data-act="'+act+'"'+(disabled?' disabled':'')+'>'+text+'</button>';}
  function renderAll() {
    if (!state.activated) return;
    const motors=[...state.motors.values()], selected=state.motors.get(state.selected), locked=!!(state.busy||state.pending);
    document.documentElement.classList.toggle("cal-sim",state.sim);
    for(const b of ["A","B"]) {const e=$("calChip"+b);e.textContent=b+" 板 · "+(state.connected&&state.board===b?"已连 · "+motors.filter(m=>m.online&&m.board===b).length+" 舵机":"未连接");e.className="chip";}
    $("calChipMode").textContent=MOCK?"MOCK":state.sim?"SIM":"REAL";
    const onlineCount=motors.filter(m=>m.online).length;
    const portSel=$("calPort");
    const portOpt=portSel?.selectedOptions?.[0];
    const hasPort=!!(portSel&&portSel.value&&portOpt&&!portOpt.disabled);
    $("calBtnConnect").textContent=state.connected?"断开":"连接";
    $("calBtnConnect").disabled=locked||!!state.recording||(!state.connected&&!state.sim&&!hasPort);
    $("calBtnIdentify").disabled=state.connected||locked||state.identifying;
    $("calBtnIdentify").textContent=state.identifying?"识别中…":"重新识别";
    if(state.connected){
      $("calConnectHint").textContent=state.board+" 板已连接 · "+onlineCount+" 舵机 · 电压 "+(state.voltage==null?"—":state.voltage+" V");
    }else if(state.sim){
      $("calConnectHint").textContent="SIM 模式：选择目标板后连接";
    }else if(state.identifying){
      $("calConnectHint").textContent="正在识别 A/B 板…";
    }else if(!hasPort){
      $("calConnectHint").textContent="未发现串口；检查 USB 后点“重新识别”";
    }else{
      $("calConnectHint").textContent="一次只连一块板；连接后先读取状态，松力矩前托住手臂";
    }
    const missing=motors.filter(m=>m.kind!=="velocity"&&m.status!=="calibrated"&&!m.verified_session);
    $("calBtnTopExport").disabled=locked||!!state.recording||missing.length>0;
    $("calBtnTopExport").title=missing.length?"尚未写入："+missing.map(m=>m.cn).join("、"):"导出14个位置关节与固定轮子配置";
    $("calBtnReplayAll").disabled=locked||!!state.recording||!motors.some(m=>m.online&&m.status==="calibrated"&&m.kind!=="velocity");
    $("calBtnReplayAll").textContent=state.queueTotal?"重放 "+(state.queueTotal-state.queue.length)+"/"+state.queueTotal:"全部重放";
    $("calBtnMechanical").disabled=locked||!!state.recording;
    $("calBoardSelect").disabled=state.connected||locked;
    $("calPort").disabled=state.connected||locked;
    $("calModeSelect").disabled=locked||!!state.recording||!selected||!selected.online;
    if(selected)$("calModeSelect").value=String(selected.mode??(selected.kind==='velocity'?1:0));
    const tableKey = motors.map(m=>[m.name,m.board,m.online,m.status,m.verified_session,
      m.written_at,m.stale_reason,JSON.stringify(m.drift||null),!!m.measure,
      m.verified_at].join(":")).join("|") + "|" + state.selected + "|" + state.connected + "|" + state.board;
    if (state.tableKey !== tableKey) {
      state.tableKey = tableKey;
      let rows="";
      const boardOrder = (state.connected && state.board)
        ? [state.board, state.board==="A"?"B":"A"] : ["A","B"];
      for(const b of boardOrder) {
        const online=state.connected&&state.board===b;
        rows+='<tr class="cal-group '+(!online?'is-offline':'')+'"><td colspan="2">'+b+' 板 · '+(b==='A'?'左臂 + 头部':'右臂 + 底盘')+'<span>'+(online?'在线':'未连接')+'</span></td></tr>';
        for(const m of motors.filter(m=>m.board===b)) rows+='<tr tabindex="0" data-joint="'+m.name+'" class="'+(m.name===state.selected?'sel ':'')+(!m.online?'is-offline':'')+'"><td><span class="j-cn">'+m.cn+'</span>'+badge(m)+(m.verified_at?'<small class="j-meta">上次 '+esc(m.verified_at.slice(5,10))+'</small>':'')+'</td><td class="j-val" data-pos="'+m.name+'">'+(m.online?esc(m.pos):'—')+'</td></tr>';
      }
      $("calMotorBody").innerHTML=rows;
    } else {
      for (const m of motors) {
        const cell=document.querySelector('#calMotorBody [data-pos="'+m.name+'"]');
        if (cell) cell.textContent=m.online?m.pos:"—";
      }
    }
    const count=motors.filter(m=>m.kind!=="velocity"&&["已写入","本次已验"].includes(chip(m)[0])).length;
    $("calListCount").textContent=count+"/14";$("calListBar").style.width=count/14*100+"%";
    renderCard(selected,locked); syncViewerCalibration();syncViewerStatus();sync3D(false);
    renderTrim();
  }
  function renderCard(m,locked) {
    const card=$("calJointCard"), phase=mode(); card.dataset.state=phase;
    if(!m) {
      const empty='<div class="cal-action-body"><h2>从左侧选一个关节</h2><p class="hint">选中后：松力矩 → 掰两端 → 各按一次 → 看预览 → 写入</p></div>';
      if (state.cardKey !== "empty") { state.cardKey="empty"; card.innerHTML=empty; }
      return;
    }
    const disabled=locked||!m.online||m.kind==="velocity", p=m.measure;
    // Only rebuild the card when its structure/phase changes.  A 2 Hz poll
    // updating pos/load/temp must not replace the buttons under the pointer.
    const key = [m.name, phase, locked, m.online, m.kind, m.status,
                 m.homing, (m.range||[]).join(","), m.verified_session,
                 JSON.stringify(m.measure||null), JSON.stringify(state.results[m.name]||null),
                 state.recording?state.recording.name+":"+state.recording.marks:"",
                 state.error].join("|");
    if (state.cardKey === key) {
      const raw=card.querySelector('[data-live="raw"]');
      if(raw) raw.textContent=m.online?m.pos:"—";
      const hint=card.querySelector('[data-live="hint"]');
      if(hint) hint.textContent="负载 "+esc(m.load??"—")+" · 温度 "+esc(m.temp??"—")+"°C · 力矩 "+(m.online?(m.torque?"开":"关"):"—");
      const travel=card.querySelector('[data-live="travel"]');
      if(travel) travel.style.left=clamp((num(m.pos,m.range[0])-m.range[0])/(m.range[1]-m.range[0]||1)*100,0,100)+"%";
      return;
    }
    state.cardKey=key;
    let body='<div class="cal-joint-head"><div><h2>'+m.cn+'</h2><p class="cal-joint-id">'+m.board+' 板 · ID '+m.id+'</p></div>'+badge(m)+'</div><div class="cal-action-body"><small>当前位置 raw</small><div class="cal-raw" data-live="raw">'+(m.online?esc(m.pos):'—')+'</div><p class="hint" data-live="hint">负载 '+esc(m.load??'—')+' · 温度 '+esc(m.temp??'—')+'°C · 力矩 '+(m.online?(m.torque?'开':'关'):'—')+'</p><div class="cal-travel"><i data-live="travel" style="left:'+clamp((num(m.pos,m.range[0])-m.range[0])/(m.range[1]-m.range[0]||1)*100,0,100)+'%"></i></div><div class="cal-range-label"><span>'+m.range[0]+'</span><span>'+m.range[1]+'</span></div><hr>';
    if(phase==='busy') body+='<p class="cal-busy">⏳ '+(state.busy.action==='apply'?'正在写入并验证（写零偏 → 写限位 → 回读 → 三点往返）…':state.busy.action==='replay'?'正在慢速重放行程…':'正在执行…')+'</p><p class="hint">执行中仅可急停</p>';
    else if(phase==='recording') {const r=state.recording;body+='<h3>已记录 '+r.marks+'/2</h3><p class="hint">'+(isArm(m)?'整条臂已松开，姿态不合适随时换':'已松开这一个关节')+'</p><p class="hint">'+(r.marks?'把关节推到另一端，再按一次':'把关节推到一端，按下面的按钮')+'</p>'+button('record_mark','标记端点',disabled,'primary large')+button('record_cancel','取消',locked)+(r.marks?'<p class="hint">第 1 端：raw '+esc(r.value)+'</p>':'');}
    else if(phase==='preview') {
      const warnings=p.warnings||[], hasError=warnings.some(w=>w.level==='error');
      body+='<h3>测量预览</h3><dl class="cal-preview"><dt>行程</dt><dd>'+esc(p.low)+' .. '+esc(p.high)+'<small>跨度 '+esc(p.span)+' · '+esc(p.span_deg)+'°</small></dd><dt>旧</dt><dd>'+esc(p.old.range.join(' .. '))+' · 零偏 '+esc(p.old.homing)+'</dd><dt>新</dt><dd>'+esc(p.new.range.join(' .. '))+' · 零偏 '+esc(p.new.homing)+'</dd><dt>跨度偏差</dt><dd>'+esc(p.span_delta_pct??'—')+'%（参考 '+(p.old.range[1]-p.old.range[0])+')</dd></dl><div class="cal-warnings">'+(warnings.length?warnings.map(w=>{const lv=w.level||'warn';const cls=lv==='error'?'cal-error':lv==='ok'?'cal-ok':lv==='info'?'cal-info':'cal-warning';const icon=lv==='error'?'✗':lv==='ok'?'✓':lv==='info'?'ℹ':'⚠';return '<p class="'+cls+'">'+icon+' '+esc(w.text)+'</p>';}).join(''):'<p>✓ 无异常</p>')+'</div>'+(hasError?'<p class="cal-error">存在错误，请重来后重新测量。</p>':'')+(isArm(m)?'<p class="hint">写入时整条臂会保持力矩并做三点往返；确认当前姿态安全</p>':'')+button('apply','写入并验证',disabled||hasError,'primary')+button('record_cancel','重来',locked);
    } else if(phase==='done') {const r=state.results[m.name];body+='<h3 class="'+(r.verified?'cal-success':'cal-error')+'">'+(r.verified?'✓ 本次已验 · '+r.time:'已写入，验证失败：'+esc(r.message||'跟随误差超限'))+'</h3><p class="hint">行程 '+m.range.join('..')+' · 零偏 '+m.homing+' · 最大跟随误差 '+esc(r.max_error??'—')+' counts</p>'+button('replay','重放行程',disabled,'primary')+button('record_begin','重新标定',disabled)+(m.torque?button('torque_off','松力矩（徒手检查）',disabled):button('torque_on','上力矩',disabled));}
    else {if(m.status==='calibrated') body+='<p class="hint">当前值：行程 '+m.range.join('..')+' · 零偏 '+m.homing+'</p>';body+=button('record_begin',m.verified_session?'重新标定':'松力矩并开始记录',disabled,'danger large');if(m.verified_session)body+=button('replay','重放行程',disabled);else if(m.status==='calibrated')body+=button('record_begin','重新标定',disabled);body+='<p class="hint">'+(isArm(m)?'先托住或放稳这条手臂；整条臂（6 个关节）会一起松开，可以边推边换姿态':'先托住这条手臂；只会松开这一个关节')+'</p>';}
    if(!m.online)body+='<p class="cal-warning">'+m.board+' 板未连接，操作不可用。</p>';
    if(m.kind==='velocity')body+='<p class="hint">轮子不参与位置标定。</p>';
    if(state.error)body+='<p class="cal-error" role="alert">'+esc(state.error)+'</p>';
    card.innerHTML=body+'</div>';
  }
  function selectJoint(name) {if(state.busy||state.pending||state.recording||!state.motors.has(name))return;state.selected=name;state.error="";const url=new URL(location.href);url.searchParams.set('joint',name);history.replaceState(null,'',url);renderAll();}
  let timer;
  function cmd(action,payload={}) {
    state.error="";state.pending=action;
    if(['apply','replay','connect','disconnect','export','mark_mechanical','set_mode'].includes(action))state.busy={action};
    clearTimeout(timer);timer=setTimeout(()=>{state.error='等待后端返回超时，请检查连接；运动可能仍在执行，请急停后重试';state.queue=[];state.queueTotal=0;renderAll();},180000);
    renderAll();const message={type:'cal.'+action,...payload};
    if(MOCK){mockExecute(message);return;}
    if(window.__xlWs&&window.__xlWs.isOpen()){window.__xlWs.send(message);return;}
    state.pending=null;state.busy=null;clearTimeout(timer);state.error='后端未连接，命令未发送';renderAll();
  }
  function merge(list) {for(const raw of (Array.isArray(list)?list:Object.values(list||{}))){if(state.motors.has(raw.name))Object.assign(state.motors.get(raw.name),raw);}}
  function handleMessage(msg) {
    if(typeof msg==='string'){try{msg=JSON.parse(msg);}catch(_){return;}}
    if(!msg)return;
    if(msg.type==='hello'&&msg.cal){handleMessage({type:'cal.state',...msg.cal});return;}
    if(msg.type==='cal.state'||msg.type==='cal.motors') {
      for(const k of ['connected','board','sim','voltage'])if(msg[k]!==undefined)state[k]=msg[k];
      merge(msg.motors||msg.list||msg.states);
      for(const m of state.motors.values())if(!state.connected||m.board!==state.board){m.online=false;m.pos=null;}
      if(state.connected&&state.board){
        const cur=state.motors.get(state.selected);
        if(!cur||cur.board!==state.board||!cur.online){
          const first=[...state.motors.values()].find(x=>x.board===state.board&&x.online&&x.kind!=="velocity");
          if(first)state.selected=first.name;
        }
      }
      renderAll();return;
    }
    if(!['cal.result','cal.error'].includes(msg.type))return;
    const action=msg.action||state.pending;clearTimeout(timer);state.pending=null;state.busy=null;
    const m=msg.name?state.motors.get(msg.name):[...state.motors.values()].find(x=>x.board===state.board&&x.id===msg.id);
    log(action+' · '+(msg.message||(msg.ok?'完成':'失败')),msg.ok?'info':'error');
    if(!msg.ok){state.error=msg.message||'操作失败';state.queue=[];state.queueTotal=0;
      // a rejected second mark already closed the server-side recording, so the
      // client must leave `recording` too or every button stays dead
      if(action==='record_mark'){state.recording=null;if(m)m.measure=null;}}
    if(action==='connect'&&msg.ok&&msg.board){
      state.connected=true;state.board=msg.board;
      const first=[...state.motors.values()].find(x=>x.board===msg.board&&x.online&&x.kind!=="velocity");
      if(first)state.selected=first.name;
    }
    if(m&&msg.ok&&action==='record_begin'){state.recording={name:m.name,marks:0};m.measure=null;delete state.results[m.name];m.torque=0;}
    if(m&&msg.ok&&action==='record_mark'){if(msg.preview){m.measure=msg.preview;m.status='draft';state.recording=null;}else state.recording={name:m.name,marks:msg.marks,value:msg.value};}
    if(m&&msg.ok&&action==='record_cancel'){m.measure=null;state.recording=null;}
    if(m&&action==='apply'&&msg.written){m.homing=msg.homing??m.homing;m.range=msg.range||m.range;m.status='calibrated';m.measure=null;m.verified_session=!!(msg.ok&&msg.verified);state.results[m.name]={...msg,verified:m.verified_session,time:new Date().toLocaleTimeString('en-GB')};}
    if(m&&action==='replay'){m.verified_session=!!msg.ok&&msg.verified!==false;state.results[m.name]={...msg,verified:m.verified_session,time:new Date().toLocaleTimeString('en-GB')};}
    if(m&&action==='torque'&&msg.ok)m.torque=msg.on?1:0;
    if(msg.ok&&action==='abort'){state.recording=null;state.queue=[];state.queueTotal=0;}
    if(msg.ok&&action==='mark_mechanical')for(const motor of state.motors.values()){motor.stale_reason='机械调整';motor.verified_session=false;}
    renderAll();
    if(action==='replay'&&msg.ok&&state.queue.length){const next=state.queue.shift();cmd('replay',{id:next.id});}else if(action==='replay'){state.queueTotal=0;renderAll();}
    if(!MOCK&&['connect','disconnect','apply','replay','mark_mechanical','record_cancel'].includes(action)&&window.__xlWs?.isOpen())window.__xlWs.send({type:'cal.get_state'});
  }
  async function performAction(act) {
    if(act==='estop') {state.queue=[];state.queueTotal=0;if(!MOCK&&window.__xlWs?.isOpen())window.__xlWs.send({type:'estop'});cmd('abort');return;}
    if(state.pending||state.busy)return;
    const m=state.motors.get(state.selected);
    if(act==='connect'){
      const target=(state.sim||MOCK)?$("calBoardSelect").value:null;
      const port=$("calPort")?.value||"";
      if(!state.connected&&!state.sim&&!port){toast("还没有可用的串口，先点“重新识别”",true);return;}
      const payload={port};
      if(target)payload.board=target;
      cmd(state.connected?'disconnect':'connect',payload);
      return;
    }
    if(act==='mechanical'){if(confirm('确认动过机械？所有关节将标记为可能失效。'))cmd('mark_mechanical');return;}
    if(act==='export'){if(!$("calBtnTopExport").disabled)cmd('export',{confirm:true});return;}
    if(act==='replay-all'){state.queue=[...state.motors.values()].filter(x=>x.online&&x.status==='calibrated'&&x.kind!=='velocity');state.queueTotal=state.queue.length;const next=state.queue.shift();if(next)cmd('replay',{id:next.id});return;}
    if(!m?.online||m.kind==='velocity'&&act!=='set-mode')return;
    if(act==='record_begin'&&m.status==='calibrated'&&!confirm('重新标定将覆盖当前记录。开始后'+(isArm(m)?'整条臂会一起松开，请先托住/放稳':'该关节会松开，请先托住')+'，继续？'))return;
    if(act==='apply'&&m.measure?.warnings?.some(w=>w.level==='error'))return;
    if(act==='set-mode'){if(confirm('切换选中关节的模式将写 EEPROM，继续？'))cmd('set_mode',{id:m.id,mode:Number($("calModeSelect").value),confirm:true});return;}
    if(act==='torque_off'||act==='torque_on'){cmd('torque',{id:m.id,on:act==='torque_on'});return;}
    cmd(act,{id:m.id,...(act==='apply'?{confirm:true}:{})});
  }
  // Mock owns only a simulated server snapshot; every response enters handleMessage.
  let mockBoard='A', mockConnected=false, mockRecord=null;
  const mockMotors=CATALOG.map((m,i)=>({...m,kind:m.kind||'position',pos:Math.round((m.range[0]+m.range[1])/2),load:12,temp:29,torque:1,status:i===2?'unknown':'calibrated',verified_at:'2026-12-01T08:00:00Z',verified_session:false,stale_reason:null,drift:{homing:0},measure:null,online:false}));
  function mockExecute(message) {
    const action=message.type.slice(4),m=mockMotors.find(x=>x.board===mockBoard&&x.id===message.id);
    setTimeout(()=>{
      let extra={},ok=true;
      if(action==='connect'){mockConnected=true;mockBoard=message.board||'A';}
      if(action==='disconnect')mockConnected=false;
      if(action==='record_begin'){const scope=m.name.indexOf('arm')>=0?mockMotors.filter(x=>x.board===mockBoard&&x.kind==='position'&&x.name.indexOf('arm')>=0):[m];for(const x of scope)x.torque=0;mockRecord={name:m.name,marks:0,released:scope.map(x=>x.name)};m.measure=null;m.pos=m.range[0]+8;}
      if(action==='record_mark'){
        if(!mockRecord){ok=false;extra.message='尚未开始记录';}else{mockRecord.marks++;extra={marks:mockRecord.marks,value:m.pos};if(mockRecord.marks===1){m.pos=m.range[1]-3;}else{
          const wrap=m.name.includes('wrist_roll'), scenario=params.get('mock_warning');
          const warnings=wrap?[{level:'warn',code:'wrap',text:'行程跨过 0/4095，将自动重定零偏'}]:[];
          if(scenario)warnings.push({level:scenario==='error'?'error':'warn',code:scenario==='error'?'no_travel':'span_drift',text:scenario==='error'?'未检测到有效行程，请重新记录':'跨度偏差超过参考值，请确认机械行程'});
          extra.preview={low:wrap?3900:m.range[0]+8,high:wrap?3500:m.range[1]-3,span:m.range[1]-m.range[0]-11,span_deg:Number(((m.range[1]-m.range[0]-11)*360/4096).toFixed(1)),wrap,old:{homing:m.homing,range:[...m.range]},new:{homing:m.homing-32,range:[40,40+m.range[1]-m.range[0]-11]},span_delta_pct:0.5,warnings};m.measure=extra.preview;m.status='draft';for(const x of mockMotors)if(mockRecord.released.includes(x.name))x.torque=1;mockRecord=null;
        }}
      }
      if(action==='record_cancel'){if(mockRecord)for(const x of mockMotors)if(mockRecord.released.includes(x.name))x.torque=1;mockRecord=null;m.measure=null;m.torque=1;}
      if(action==='apply'){if(!m.measure){ok=false;extra.message='没有测量预览';}else {m.homing=m.measure.new.homing;m.range=[...m.measure.new.range];m.measure=null;m.status='calibrated';m.verified_session=true;m.stale_reason=null;m.drift={homing:0};m.torque=1;extra={written:true,verified:true,homing:m.homing,range:m.range,max_error:3};}}
      if(action==='replay'){m.verified_session=true;m.pos=Math.round((m.range[0]+m.range[1])/2);extra={verified:true,max_error:4,points:[m.range[0]+8,m.range[1]-8,m.pos]};}
      if(action==='torque')m.torque=message.on?1:0;
      if(action==='mark_mechanical')for(const motor of mockMotors){motor.stale_reason='机械调整';motor.verified_session=false;}
      if(action==='abort'){mockRecord=null;for(const motor of mockMotors)motor.torque=0;}
      for(const motor of mockMotors)motor.online=mockConnected&&motor.board===mockBoard;
      handleMessage({type:'cal.result',action,ok,id:message.id,name:m?.name,...extra});
      handleMessage({type:'cal.state',connected:mockConnected,board:mockBoard,sim:true,voltage:12.1,motors:JSON.parse(JSON.stringify(mockMotors))});
    },['apply','replay'].includes(action)?800:100);
  }
  function framingLabel(mode) {
    return FRAMING_LABELS[mode] || mode || "上半身";
  }

  // 3D 卡片头部的「取景:xxx」按钮 + 「复位视角」tooltip（无需改 index.html）
  function updateFramingUI() {
    const mode = state.framing || "full";
    const label = framingLabel(mode);
    const sel = $("calFramingSelect");
    if (sel) sel.value = mode;
    const resetBtn = $("calBtnResetView");
    if (resetBtn) {
      resetBtn.title = "回到「" + label + "」取景的默认视角（手动拖拽后不会自动复位）";
    }
  }

  function ensureFramingButton() {
    const resetBtn = $("calBtnResetView");
    if (!resetBtn || $("calFramingSelect")) return;
    const wrap = document.createElement("label");
    wrap.className = "cal-framing";
    wrap.title = "3D 取景：整机（默认）/ 上半身 / 底盘";
    const caption = document.createElement("span");
    caption.textContent = "取景";
    const sel = document.createElement("select");
    sel.id = "calFramingSelect";
    FRAMING_ORDER.forEach((mode) => {
      const opt = document.createElement("option");
      opt.value = mode;
      opt.textContent = framingLabel(mode);
      sel.appendChild(opt);
    });
    sel.addEventListener("change", () => setFramingMode(sel.value));
    wrap.appendChild(caption);
    wrap.appendChild(sel);
    resetBtn.parentNode.insertBefore(wrap, resetBtn);
    updateFramingUI();
    if (state.viewer && typeof state.viewer.getFraming === "function") {
      try { state.framing = state.viewer.getFraming() || state.framing; } catch (_) {}
      updateFramingUI();
    }
  }

  function setFramingMode(mode) {
    if (FRAMING_ORDER.indexOf(mode) < 0) return;
    state.framing = mode;
    updateFramingUI();
    const viewer = state.viewer;
    if (!viewer) {
      log("3D 取景切换：3D 尚未就绪", "warn");
      toast("3D 尚未就绪，无法切换取景", true);
      return;
    }
    if (typeof viewer.setFraming !== "function") {
      toast("当前 3D 模块不支持取景切换（缺少 setFraming）", true);
      log("3D 取景切换不可用：viewer.setFraming 不存在", "warn");
      return;
    }
    try {
      viewer.setFraming(mode);
      log("3D 取景切换：" + framingLabel(mode) + "（" + mode + "）");
    } catch (err) {
      log("3D 取景切换失败：" + err, "warn");
      toast("3D 取景切换失败", true);
    }
  }

  function cycleFraming() {
    const current = FRAMING_ORDER.indexOf(state.framing) >= 0 ? state.framing : "upper";
    const next = FRAMING_ORDER[(FRAMING_ORDER.indexOf(current) + 1) % FRAMING_ORDER.length];
    setFramingMode(next);
  }

  // 把后端最新的标定快照（range / drive_mode）同步给 3D 模块，
  // 保证 raw→角度的映射与当前标定一致（写限位/切换 robot_id 后也会更新）。
  // 3D 材质：本次标定完成（step>=7）实心，进行中半透明琥珀，未开始/离线幽灵灰
  function syncViewerStatus() {
    const viewer = state.viewer;
    if (!viewer || typeof viewer.setJointStatus !== "function") return;
    const map = {};
    for (const m of state.motors.values()) {
      if (m.kind === "velocity") continue;
      const step = m.online && m.verified_session ? 7 : (m.measure ? 1 : 0);
      map[m.name] = step >= 7 ? "calibrated" : (step > 0 ? "draft" : "unknown");
    }
    try { viewer.setJointStatus(map); } catch (err) {
      if (!state.statusWarned) {
        state.statusWarned = true;
        log("3D 状态材质更新失败：" + err, "warn");
      }
    }
  }

  function syncViewerCalibration(force) {
    const viewer = state.viewer;
    if (!viewer || typeof viewer.setCalibration !== "function") return;
    const calibration = {};
    let signature = "";
    for (const m of state.motors.values()) {
      const range = m.range || [0, 4095];
      const drive = m.driveMode != null ? m.driveMode : 0;
      calibration[m.name] = {
        range: [range[0], range[1]],
        range_min: range[0],
        range_max: range[1],
        drive_mode: drive,
        homing_offset: m.homing,
      };
      signature += m.name + ":" + range[0] + "-" + range[1] + ":" + drive + ";";
    }
    if (!force && signature === state.lastCalibrationSig) return;
    state.lastCalibrationSig = signature;
    try {
      viewer.setCalibration(calibration);
      state.viewerCalibCalls += 1;
    } catch (err) {
      if (!state.viewerCalibWarned) {
        state.viewerCalibWarned = true;
        log("3D setCalibration 失败：" + err, "warn");
      }
    }
  }

  function sync3D(force) {
    const viewer = state.viewer;
    if (!viewer) return;
    // 标定板未连接时 LivePose 正在用实时关节驱动 3D：这里不要再写离线/中位姿态覆盖它。
    // 板子连上（state.connected）后 LivePose 自动停手，继续用 cal.* 快照（精度更高）。
    if (!state.connected && state.livePose && state.livePose.isActive()) return;
    const joints = {};
    const known = (window.Robot3D && window.Robot3D.LEROBOT_TO_URDF) || null;
    for (const m of state.motors.values()) {
      if (known && !known[m.name]) continue;
      joints[m.name] = m.pos != null
        ? Math.round(m.pos)
        : (OFFLINE_POSE[m.name] != null ? OFFLINE_POSE[m.name] : midOf(m));
    }
    try {
      if (typeof viewer.setJoints === "function") viewer.setJoints(joints);
      if (state.selected && (force || state.last3dJoint !== state.selected) && typeof viewer.selectJoint === "function") {
        viewer.selectJoint(state.selected);
        state.last3dJoint = state.selected;
      }
    } catch (err) {
      if (!state.viewerWarned) {
        log("3D 更新失败：" + err, "warn");
        state.viewerWarned = true;
      }
    }
  }

  /* ---------------------------------------------------------------- 3D 模块 */

  /* ---- 3D 目视对齐：URDF 零位（CAD）≠ 舵机标定零位（装机），
     每个关节可能整体偏一个固定角度、甚至转反。这里对着真机调，
     存 localStorage，两个页面共用；调完可「复制」导出固化到代码里。 ---- */
  function trimTable() {
    const R = window.Robot3D;
    return (R && typeof R.getGlobalTrim === "function") ? R.getGlobalTrim() : {};
  }

  function applyTrim(name, patch) {
    const R = window.Robot3D;
    const viewer = state.viewer;
    // setJointTrim 在 Robot3D.prototype 上（实例方法），不是构造器的静态属性
    if (!R || !viewer || typeof viewer.setJointTrim !== "function") return;
    const map = {};
    map[name] = patch;
    try { viewer.setJointTrim(map); } catch (err) { log("对齐表写入失败：" + err, "warn"); return; }
    renderTrim();
  }

  function renderTrim() {
    const box = $("calTrim");
    if (!box) return;
    const name = state.selected;
    const label = box.querySelector("[data-trim='name']");
    const val = box.querySelector("[data-trim='val']");
    const inv = box.querySelector("[data-trim='invert']");
    const t = name ? trimTable()[name] : null;
    const ready = !!state.viewer && state.viewerStatus === "ready";
    box.classList.toggle("is-muted", !name || !ready);
    if (label) {
      const m = name ? state.motors.get(name) : null;
      label.textContent = m ? (m.cn + " · " + m.name) : (name || "先从左侧或模型里选一个关节");
    }
    if (val) val.textContent = t ? ((t.deg > 0 ? "+" : "") + t.deg + "°") : "0°";
    if (inv) {
      inv.classList.toggle("on", !!(t && t.invert));
      inv.disabled = !name || !ready;
    }
  }

  function ensureTrimPanel() {
    const stage = $("calStage");
    if (!stage || $("calTrim")) return;
    const box = document.createElement("div");
    box.id = "calTrim";
    box.className = "cal-trim";
    box.innerHTML =
      '<div class="cal-trim-head"><b>3D 对齐</b><span data-trim="name">未选关节</span>' +
      '<button type="button" data-trim-act="copy" title="复制对齐表 JSON">复制</button>' +
      '<button type="button" data-trim-act="reset-all" title="清空全部偏移">全部复位</button></div>' +
      '<div class="cal-trim-row">' +
      '<button type="button" data-trim-act="deg" data-deg="-5">−5°</button>' +
      '<button type="button" data-trim-act="deg" data-deg="-1">−1°</button>' +
      '<span data-trim="val">0°</span>' +
      '<button type="button" data-trim-act="deg" data-deg="1">＋1°</button>' +
      '<button type="button" data-trim-act="deg" data-deg="5">＋5°</button>' +
      '<button type="button" data-trim-act="invert">反转</button>' +
      '<button type="button" data-trim-act="reset">清零</button>' +
      '</div>' +
      '<p class="cal-trim-hint">对着真机调：模型比真机转多了就按 −，转反了点「反转」。重启/刷新都记得住。</p>';
    stage.appendChild(box);
    box.addEventListener("click", (event) => {
      const btn = event.target.closest("[data-trim-act]");
      if (!btn || btn.disabled) return;
      const act = btn.dataset.trimAct;
      if (act === "copy") {
        const json = JSON.stringify(trimTable(), null, 1);
        const done = () => log("对齐表已复制：" + json, "ok");
        try {
          if (navigator.clipboard && navigator.clipboard.writeText) {
            navigator.clipboard.writeText(json).then(done, () => log("对齐表：" + json, "info"));
          } else { log("对齐表：" + json, "info"); }
        } catch (_) { log("对齐表：" + json, "info"); }
        return;
      }
      if (act === "reset-all") {
        if (window.Robot3D && window.Robot3D.resetTrim) window.Robot3D.resetTrim();
        renderTrim(); log("已清空 3D 对齐偏移", "info");
        return;
      }
      const name = state.selected;
      if (!name) return;
      const cur = trimTable()[name] || { deg: 0, invert: false };
      if (act === "deg") applyTrim(name, { deg: (cur.deg || 0) + Number(btn.dataset.deg) });
      else if (act === "invert") applyTrim(name, { invert: !cur.invert });
      else if (act === "reset") applyTrim(name, { deg: 0, invert: false });
    });
    renderTrim();
  }

  function setViewerChip(text, cls) {
    const chip = $("calChip3d");
    if (chip) { chip.textContent = text; chip.className = "chip" + (cls ? " " + cls : ""); }
  }

  function viewerPlaceholder(title, message) {
    const host = $("calStage");
    const placeholder = $("cal3dPlaceholder");
    if (host) host.classList.remove("stage-ready");
    if (placeholder) {
      const b = placeholder.querySelector("b");
      if (b) b.textContent = title;
      const small = $("cal3dPlaceholderMsg");
      if (small) small.textContent = message;
    }
    setViewerChip(title, "");
  }

  function wait(ms) { return new Promise((resolve) => setTimeout(resolve, ms)); }

  function loadScript(src, fallbackSrc) {
    return new Promise((resolve) => {
      const attempt = (url, isFallback) => {
        const script = document.createElement("script");
        script.src = url;
        script.async = false;
        script.onload = () => resolve(true);
        script.onerror = () => {
          if (!isFallback && fallbackSrc) { attempt(fallbackSrc, true); return; }
          resolve(false);
        };
        document.head.appendChild(script);
      };
      attempt(src, false);
    });
  }

  async function initViewer() {
    if (state.viewerStatus === "loading" || state.viewerStatus === "ready") return;
    if (location.protocol === "file:") {
      state.viewerStatus = "failed";
      viewerPlaceholder("3D 未就绪",
        "file:// 下浏览器禁止加载 URDF/STL 资产。用 dashboard/server.py 或 `python -m http.server` 打开即可显示 3D；其余标定功能正常。");
      return;
    }
    // robot3d.js may still be loading through the relative-path fallback
    for (let i = 0; i < 25 && !window.Robot3D; i += 1) await wait(100);
    if (!window.Robot3D) {
      state.viewerStatus = "failed";
      viewerPlaceholder("3D 未就绪",
        "未找到 /static/robot3d.js（3D 模块尚未就绪或加载失败）。表格 / 向导 / 日志与标定命令不受影响，稍后可点“重试 3D”。");
      return;
    }
    state.viewerStatus = "loading";
    setViewerChip("3D 加载中", "warn");
    try {
      const viewer = new window.Robot3D({
        container: $("cal3d"),
        baseUrl: STATIC_BASE + "robot3d",
        // 首屏保持上半身默认取景：不要让程序化 selectJoint 自动抢焦成关节特写。
        // 用户主动点表格行/3D 模型时才由 calibration.js 显式 focusJoint()。
        autoFocus: false,
        framing: "full",
      });
      if (typeof viewer.setAutoFocus === "function") {
        try { viewer.setAutoFocus(false); } catch (_) {}
      }
      const calibration = {};
      for (const m of state.motors.values()) {
        calibration[m.name] = {
          homing_offset: m.homing,
          range_min: m.range[0],
          range_max: m.range[1],
        };
      }
      if (typeof viewer.init === "function") {
        await viewer.init({ calibration: calibration });
      }
      if (typeof viewer.onSelect === "function") {
        viewer.onSelect((name) => {
          if (name && state.motors.has(name)) selectJoint(name, { from3d: true, user: true });
        });
      }
      state.viewer = viewer;
      state.viewerStatus = "ready";
      const stage = $("calStage");
      if (stage) stage.classList.add("stage-ready");
      setViewerChip("3D 已加载", "ok");
      // 标定板未连接时，用同一条 LivePose 管线让 3D 跟随真实机器人姿态；
      // 板子连上后由 cal.* 快照接管（精度更高），两者二选一、不互相覆盖。
      if (window.LivePose && typeof window.LivePose.attach === "function") {
        try {
          state.livePose = window.LivePose.attach(viewer, {
            enabled: () => !state.connected,
            status: false,   // 保留 unknown/draft 的幽灵材质语义
            readOnly: false, // 标定页仍然可以点选关节
            label: "calibration",
          });
        } catch (err) {
          log("实时姿态接入失败：" + err, "warn");
        }
      } else {
        log("livepose.js 未加载：标定板未连接时 3D 不跟随实时姿态", "warn");
      }
      syncViewerCalibration(true);
      syncViewerStatus();
      sync3D(true);
      if (typeof viewer.resize === "function") {
        try { viewer.resize(); } catch (_) {}
      }
      // 首屏统一回到「复位视角」的上半身取景（?joint= 预选也不聚焦）
      if (typeof viewer.resetView === "function") {
        try { viewer.resetView(); } catch (_) {}
      }
      if (typeof viewer.getFraming === "function") {
        try { state.framing = viewer.getFraming() || state.framing; } catch (_) {}
      }
      ensureFramingButton();
      ensureTrimPanel();
      log("3D 模型已加载（window.Robot3D）", "ok");
      updateDebug();
    } catch (err) {
      state.viewerStatus = "failed";
      viewerPlaceholder("3D 加载失败",
        String(err && err.message ? err.message : err) + "。其余标定功能不受影响，可点“重试 3D”。");
      log("3D 初始化失败：" + (err && err.message ? err.message : err), "warn");
      updateDebug();
    }
  }

  function scheduleViewerInit() {
    const run = () => setTimeout(() => { initViewer(); }, 60);
    if (document.readyState === "complete") run();
    else window.addEventListener("load", run, { once: true });
  }


  function setCalPortOptions(ports) {
    const sel=$("calPort"); if(!sel) return;
    const current=sel.value;
    sel.replaceChildren();
    const list=(ports||[]).filter(p=>p&&p.device);
    if(!list.length){
      const opt=document.createElement("option");
      opt.value=""; opt.textContent="未发现串口";
      sel.appendChild(opt); sel.value=""; sel.disabled=true; return;
    }
    for(const p of list){
      const opt=document.createElement("option");
      opt.value=p.device;
      if(p.board==="A"||p.board==="B"){
        opt.textContent=p.board+" 板 · "+(p.ids||[]).length+" 舵机 · "+p.device;
      }else if(p.board==="unknown"){
        opt.textContent="未识别（"+(p.ids||[]).length+" 舵机） · "+p.device;
      }else{
        opt.textContent=(p.error?"不可用 · ":"串口 · ")+p.device;
        if(p.error) opt.disabled=true;
      }
      sel.appendChild(opt);
    }
    sel.disabled=state.connected;
    let preferred=current&&list.some(p=>p.device===current&&!p.error)?current:null;
    if(!preferred){
      const pick=list.find(p=>p.board==="A"&&!p.error)||list.find(p=>p.board==="B"&&!p.error)||list.find(p=>!p.error);
      preferred=pick?pick.device:null;
    }
    if(preferred)sel.value=preferred;
  }

  async function identifyPorts(auto) {
    if(state.connected||state.sim||MOCK) return;
    state.identifying=true; renderAll();
    try {
      const res=await fetch("/api/ports/identify",{method:"POST"});
      const data=await res.json();
      const ports=data.ports||[];
      setCalPortOptions(ports);
      const known=ports.filter(p=>p.board==="A"||p.board==="B");
      if(known.length){
        log("识别到 "+known.map(p=>p.board+" 板 "+p.device+"（"+(p.ids||[]).length+"）").join("；"),"ok");
      }else{
        for(const p of ports.filter(p=>p.error))log("串口 "+p.device+" 识别失败："+p.error,"warn");
        if(!auto)toast("没有识别到 A/B 板",true);
      }
    }catch(err){
      log("串口识别失败："+err,"warn");
    }finally{
      state.identifying=false; renderAll();
    }
  }

  async function refreshPorts() {
    if(state.connected||state.sim||MOCK) return;
    try {
      const res=await fetch("/api/ports");
      const data=await res.json();
      setCalPortOptions((data.ports||[]).map(p=>({...p,board:null})));
    }catch(_) {
      setCalPortOptions([]);
    }
    await identifyPorts(true);
  }

  function activateCalibration() {
    if(state.activated)return;
    state.activated=true;renderAll();
    if(MOCK)mockExecute({type:'cal.connect',board:'A'});
    else {
      if(window.__xlWs?.onMessage)window.__xlWs.onMessage(handleMessage);
      let wasOpen=false;setInterval(()=>{const open=!!window.__xlWs?.isOpen();if(open&&!wasOpen)window.__xlWs.send({type:'cal.get_state'});wasOpen=open;},500);
      refreshPorts();
    }
    scheduleViewerInit();
  }
  function boot() {
    for(const entry of CATALOG)state.motors.set(entry.name,{...entry,kind:entry.kind||'position',status:'unknown',online:false,pos:null,load:null,temp:null,limit:[...entry.range]});
    const preselect=params.get('joint')||window.__XL_JOINT;if(state.motors.has(preselect))state.selected=preselect;
    document.querySelectorAll('#mainTabs a').forEach(a=>a.addEventListener('click',event=>{event.preventDefault();state.tab=a.dataset.tab;document.documentElement.classList.toggle('tab-calibration',state.tab==='calibration');document.querySelectorAll('#mainTabs a').forEach(link=>link.classList.toggle('active',link===a));const u=new URL(location.href);u.searchParams.set('tab',state.tab);history.replaceState(null,'',u);if(state.tab==='calibration'){activateCalibration();setTimeout(()=>state.viewer?.resize(),100);}}));
    $("viewCalibration").addEventListener('click',event=>{const button=event.target.closest('[data-act]');if(button&&!button.disabled)performAction(button.dataset.act);const row=event.target.closest('[data-joint]');if(row)selectJoint(row.dataset.joint);});
    $("calMotorBody").addEventListener('keydown',event=>{if(['Enter',' '].includes(event.key)){event.preventDefault();selectJoint(event.target.closest('[data-joint]')?.dataset.joint);}});
    for(const [id,act] of Object.entries({calBtnConnect:'connect',calBtnTopExport:'export',calBtnReplayAll:'replay-all',calBtnMechanical:'mechanical',calBtnEstop:'estop'}))$(id).addEventListener('click',()=>performAction(act));
    $("calBtnIdentify").addEventListener('click',()=>identifyPorts(false));
    $("calPort").addEventListener('change',()=>renderAll());
    $("calBtnClearLog").addEventListener('click',()=>$("calLog").replaceChildren());
    $("calBtnResetView").addEventListener('click',()=>state.viewer?.resetView());ensureFramingButton();
    window.addEventListener('resize',()=>state.viewer?.resize());
    $("calModeSelect").addEventListener('change',()=>performAction('set-mode'));
    document.querySelectorAll('#mainTabs a').forEach(a=>a.classList.toggle('active',a.dataset.tab===state.tab));
    if(state.tab==='calibration')activateCalibration();
  }
  if(document.readyState==='loading')document.addEventListener('DOMContentLoaded',boot);else boot();
})();
