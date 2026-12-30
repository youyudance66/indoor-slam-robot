'use strict';
const $ = id => document.getElementById(id), canvas = $('map'), ctx = canvas.getContext('2d');
const api = async (path, opts) => {
  const res = await fetch(path, opts), data = await res.json();
  if (!res.ok) throw Object.assign(Error(data.error || '读取失败'),{status:res.status});
  return data;
};
let state = null, frozen = null, tool = 'pan', busy = false, anchor = null, cursor = null;
const maps = {map:null, local:null, global:null}; let fitted = false, lastEventKey = "", snapshotLoading = false, liveLayer = "off";
const manualKeys = {ArrowUp:'forward',ArrowDown:'back',ArrowLeft:'left',ArrowRight:'right'};
const manualLabels = {forward:'前进',back:'后退',left:'左转',right:'右转'};
let manualEnabled = false, manualHold = null, manualPending = false, keyboardTimer = null;
const camera = {x:0,y:0,scale:235,angle:0}; // angle is clockwise on screen
const names = {submitted:'提交目标', accepted:'目标已接受', first_forwarded:'开始发车',
  manual_started:'手动控制', manual_forwarded:'手动发车', manual_stopped:'手动停车', manual_blocked:'手动被拦截',
  avoid_path_updated:'已更新绕行路线', avoid_pausing:'遇阻 · 等待停车确认', avoid_replanning:'重算原目标路线', avoid_checking_route:'障碍暂未确认 · 停车复查绕行入口', avoid_backing:'后方已确认 · 短距倒车',
  avoid_goal_waiting:'原目标被占用 · 停车等待清空', avoid_rear_waiting:'后方雷达回波不足 · 停车复查',
  avoid_rear_escape:'倒车受阻 · 停稳后找前进路线',
  avoid_backed:'已确认绕行入口 · 停止倒车', avoid_stopped:'避障中止',
  stopped:'停车已确认', rejected:'拒绝目标', retry_ready:'原目标可继续', retry_requested:'请求重试',
  stop_unconfirmed:'停车未确认', link_recovering:'正在恢复控制链路', link_recovered:'停车已确认 · 链路已恢复',
  link_recovery_failed:'控制链路恢复失败', link_recovery_retry_wait:'停车回执未收到，将再次确认', cancel_requested:'请求取消', base_fault_cleared:'底板故障已解除'};
const reasons = {'outside map':'目标在地图外','unknown cell':'目标尚未建图','occupied cell':'目标被占用',
  'blocked by costmap':'目标被障碍层拦截','navigation not ready':'导航未就绪',
  'wireless ARM not confirmed':'未确认车端使能','wireless ARM timed out':'使能确认超时',
  'wireless ARM no reply':'无线使能未收到回执','invalid wireless ARM reply':'无线使能回执无效',
  'wireless ARM I/O error':'无线使能通信异常','wireless ARM not sent':'未发出无线使能请求',
  'ESP32 rejected ARM':'ESP32 拒绝使能',
  'reverse path now requires forward motion':'倒车路线需要改为前进','sensor or controller unavailable':'传感器或控制器暂不可用',
  'stale or repeated controller command':'Nav2 控制指令过期或重复',
  'feedback or controller stopped updating':'反馈或控制指令中断'};
const linkStops = {LINK_LOST:'车端控制链路异常', ROS_OFFLINE:'车端 ROS 会话离线',
  EPOCH_INVALID:'车端时钟同步失效', EPOCH_SHIFT:'车端同步时钟偏移变化',
  ROS_PROGRESS_TIMEOUT:'车端 ROS 更新超时', WIFI_OFFLINE:'车端 Wi-Fi 断开'};
const blocks = {lidar_stale:'雷达反馈超时', odom_stale:'里程计超时', cmd_stale:'Nav2 控制指令超时',
  manual_cmd_stale:'手动控制指令超时', controller_owner_missing:'控制器未接管',
  command_reader_missing:'底板控制链路未就绪', duplicate_command_readers:'存在多个控制链路',
  waiting_for_stop_ack:'等待停车确认', stop_unconfirmed_awaiting_feedback:'等待反馈恢复后重新确认停车',
  recovering_link:'正在重新确认停车与控制链路', base_fault_latched:'底板故障锁存', stop_unconfirmed_restart_required:'停车未确认，需重启',
  link_recovery_restart_required:'停车已确认，链路未恢复，需重启'};
const pending = {map:'地图', costmap:'局部障碍层', map_to_robot_tf:'车身定位', nav2_active:'Nav2', navigation_action:'导航服务', planner_preview:'等待避障规划请求结束', robot_io:'小车反馈'};
const faultBits = [[1,'底板配置故障'],[2,'急停锁存'],[4,'左轮堵转'],[8,'右轮堵转'],[16,'电池低压'],
  [32,'电池采样故障'],[64,'底板控制超时'],[128,'底板串口接收溢出'],[256,'编码器异常']];
const clock = new Intl.DateTimeFormat('zh-CN',{hour:'2-digit',minute:'2-digit',second:'2-digit',hour12:false});
const faultText = faults => {
  const labels=faultBits.filter(([bit])=>faults & bit).map(([,label])=>label);
  if(faults & ~511) labels.push('其他底板故障');
  return labels.join('、') || '底板故障';
};
const ms = value => typeof value==='number' ? `${Math.round(value)} ms` : '—';
function text(id,value){ const el=$(id); if(el.textContent!==value)el.textContent=value; }
function notice(message){ text('notice',message);$('notice').hidden=!message; }
const layerLabels={local:'局部代价地图',global:'全局代价地图'};
const project = (x,y) => {
  const c=Math.cos(camera.angle), s=Math.sin(camera.angle);
  return [c*x+s*y,s*x-c*y];
};
const screen = ([x,y]) => {
  const [dx,dy]=project(x-camera.x,y-camera.y);
  return [canvas.clientWidth/2+dx*camera.scale,canvas.clientHeight/2+dy*camera.scale];
};
// 把屏幕像素逆变换回 map 坐标：撤销画布中心偏移、缩放、旋转和坐标轴方向差异。
const world = ([x,y]) => {
  const [dx,dy]=project((x-canvas.clientWidth/2)/camera.scale,(y-canvas.clientHeight/2)/camera.scale);
  return [camera.x+dx,camera.y+dy];
};
// 占据地图和代价图分别着色，代价图用于展示对规划或碰撞检查有影响的栅格。
function makeGrid(raw, cost) {
  if (!raw) return null;
  const [w,h]=raw.geometry, buf=document.createElement('canvas');
  if (!(w>0 && h>0 && w*h<=8e6)) return null;
  buf.width=w;buf.height=h;
  const c=buf.getContext('2d'), img=c.createImageData(w,h), data=atob(raw.data);
  if(data.length!==w*h) return null;
  for(let i=0;i<data.length;i++) {
    const v=data.charCodeAt(i), j=i*4;
    let rgba;
    if(cost) rgba=v===255||v===0?[0,0,0,0]:v>=98?[197,44,122,178]:[139,83,219,Math.min(130,22+v)];
    else rgba=v===255?[47,63,76,255]:v===0?[220,229,229,255]:[75-v*.62,93-v*.71,101-v*.74,255];
    img.data.set(rgba,j);
  }
  c.putImageData(img,0,0); return {geometry:raw.geometry,rev:raw.rev,buf};
}
// 底图和代价层使用同一视角变换，使叠加图层与小车位姿对齐。
function drawGrid(grid) {
  if(!grid) return;
  const [w,h,res,x,y,a]=grid.geometry;
  ctx.save();ctx.translate(...screen([x,y]));ctx.rotate(camera.angle-a);ctx.scale(res*camera.scale,-res*camera.scale);
  ctx.imageSmoothingEnabled=false;ctx.drawImage(grid.buf,0,0,w,h);ctx.restore();
}
function line(points, color, width, dashed=false, close=false) {
  if(!points || points.length<2) return;
  ctx.beginPath();ctx.moveTo(...screen(points[0]));
  for(const p of points.slice(1)) ctx.lineTo(...screen(p));
  if(close) ctx.closePath();
  ctx.strokeStyle=color;ctx.lineWidth=width;ctx.setLineDash(dashed?[6,5]:[]);ctx.lineJoin='round';ctx.lineCap='round';ctx.stroke();ctx.setLineDash([]);
}
function dot(point,r,color){ctx.fillStyle=color;ctx.beginPath();ctx.arc(...screen(point),r,0,Math.PI*2);ctx.fill();}
function draw() {
  const dpr=window.devicePixelRatio||1, w=canvas.clientWidth,h=canvas.clientHeight;
  if(canvas.width!==Math.round(w*dpr)||canvas.height!==Math.round(h*dpr)){canvas.width=Math.round(w*dpr);canvas.height=Math.round(h*dpr);}
  ctx.setTransform(dpr,0,0,dpr,0,0);ctx.fillStyle='#253641';ctx.fillRect(0,0,w,h);
  const frame=frozen?.frame || state?.view || {}, grid=frozen?frozen.grid:maps.map;
  $('blank').hidden=!!grid;
  drawGrid(grid);
  const layer=$('cost').value, overlay=frozen?frozen.layers[layer]:maps[layer];
  const layerName=layerLabels[layer];
  $('layerStatus').hidden=!layerName;
  text('layerStatus',layerName?(overlay?layerName:layerName+(frozen?' · 未保存':' · 等待数据')):'');
  if(layerName)drawGrid(overlay);
  if($('scan').checked){
    ctx.fillStyle='#f58b24';for(const p of (frame.scan||[])){const [x,y]=screen(p);ctx.fillRect(x-1.45,y-1.45,2.9,2.9);}
    if(frame.scan_pose){
      const [x,y,a]=frame.scan_pose;
      ctx.save();ctx.translate(...screen([x,y]));ctx.rotate(camera.angle-a);
      ctx.strokeStyle='#f58b24';ctx.lineWidth=1.6;ctx.beginPath();ctx.arc(0,0,14,0,Math.PI*2);
      ctx.moveTo(14,0);ctx.lineTo(22,0);ctx.stroke();ctx.restore();
    }
  }
  if($('plan').checked) line(frame.plan,'#12a868',3.3);
  if($('arc').checked) line(frame.arc,'#f43d32',3.5,true);
  line(frame.footprint,'#be1937',1.8,true,true);
  if(frozen) line(frozen.positions,'#1986b3',2,true);
  if(frame.pose){
    const [x,y,a]=frame.pose, [sx,sy]=screen([x,y]);
    ctx.save();ctx.translate(sx,sy);ctx.rotate(camera.angle-a);ctx.beginPath();ctx.moveTo(19,0);ctx.lineTo(-10,-9);ctx.lineTo(-5,0);ctx.lineTo(-10,9);ctx.closePath();ctx.fillStyle='#ed2549';ctx.strokeStyle='#fff2ec';ctx.lineWidth=1.4;ctx.fill();ctx.stroke();ctx.restore();
  }
  if(!frozen && state?.nav?.target){
    const xy=state.nav.target;dot(xy,9,'#20475e');dot(xy,5,'#70e4f2');
  }
  if(anchor?.tool==='pose'&&cursor){line([world(anchor.start),world(cursor)],'#126e96',3);dot(world(anchor.start),5,'#126e96');}
  const size=camera.scale>.0?10**Math.floor(Math.log10(110/camera.scale)):1;
  const x=w-24,y=h-22;ctx.strokeStyle='#63818d';ctx.lineWidth=2;ctx.beginPath();ctx.moveTo(x-size*camera.scale,y);ctx.lineTo(x,y);ctx.stroke();ctx.fillStyle='#63818d';ctx.font='12px monospace';ctx.textAlign='right';ctx.fillText(size+' m',x,y-5);
}
function fit(){
  const frame=frozen?.frame || state?.view;
  const g=frozen?.grid || maps.map;
  if(frame?.pose){[camera.x,camera.y]=frame.pose;camera.scale=Math.max(115,Math.min(440,canvas.clientHeight/2.6));}
  else if(g){const [w,h,r,x,y,a]=g.geometry;camera.x=x+r/2*(w*Math.cos(a)-h*Math.sin(a));camera.y=y+r/2*(w*Math.sin(a)+h*Math.cos(a));camera.scale=Math.min(canvas.clientWidth/(w*r),canvas.clientHeight/(h*r))*.88;}
  draw();
}
function describeManual(reason, detail) {
  if(reason==='manual_blocked'){
    const why={rear_coverage:'后方雷达回波覆盖不足',rear_map_unknown:'倒车范围内有未建图区域或超出地图',
      rear_obstacle:rearObstacleText(detail),rear_unavailable:'后方检查数据不可用',feedback_not_ready:'传感器或控制链路未就绪',occupied_cell:'行进范围内有障碍',unknown_cell:'行进范围内有未建图区域',outside_map:'行进范围超出地图',
      pose_missing:'车身定位不可用',pose_stale:'车身定位数据过期',costmap_missing:'代价图未就绪',
      costmap_stale:'代价图数据过期',invalid_geometry:'地图或定位数据无效'};
    const direction=manualLabels[detail?.direction];
    return (direction?direction+'：':'')+(why[detail?.cause]||'手动指令被拦截');
  }
  if(reason==='manual_io')return (detail?.blocked_by||[]).map(k=>blocks[k]).filter(Boolean).join('、') ||
    reasons[detail?.cause] || '小车反馈或控制链路异常';
  if(reason==='turn_trial_complete')return '转向对照到时';
  if(reason==='lease_expired')return '未收到连续的按键信号';
  if(reason==='released')return '松键';
  return '';
}
function rearObstacleText(detail) {
  return detail?.region==='front'?'车头附近占用格仍侵入倒车扫掠范围':
    detail?.region==='side'?'车侧占用格侵入倒车扫掠范围':
    detail?.source==='costmap'?'局部代价图中倒车范围有占用':'雷达检测到倒车范围内有障碍';
}
function describe(e, events, view) {
  if(e.event==='avoid_stopped')return '避障中止 · '+({rear_not_clear:'后方有障碍或未看清',
    rear_obstacle:rearObstacleText(e.detail), rear_coverage:'后方雷达回波覆盖不足',
    rear_map_unknown:'后方有未建图区域或超出地图', rear_unavailable:'后方检查数据不可用',
    goal_reoccupied:'原目标再次被占用', goal_wait_timeout:e.detail?.goal_state==='blocked'?'原目标仍被占用':'未确认原目标可通行',
    feedback_not_ready:'反馈不可用', stop_or_feedback_unconfirmed:'停车未确认', operator:'已取消',
    retreat_deviated:'倒车方向偏离',retreat_timeout:'倒车时间已达上限，仍未确认绕行',
    retreat_attempt_limit:'已尝试两次倒车，仍未确认绕行',
    retreat_distance_limit:'累计倒车距离已达上限，仍未确认绕行',obstruction_not_confirmed:'停车后未确认有障碍挡住原路线',forward_route_changed:'停车后绕行入口已受阻',forward_route_unconfirmed:'停车复查未确认可用的绕行入口',clear_route_retry_used:'已复查并重试，仍无法确认障碍位置',parking_timeout:'等待停车超时',
    replan_unavailable:'原目标当前不可导航'}[e.reason]||'未继续原目标');
  if(e.event==='avoid_backing'&&e.attempt===2&&!e.resumed)return '后方已确认 · 第二次短距倒车';
  if(e.event==='manual_stopped'||e.event==='manual_blocked'){
    const why=describeManual(e.reason,e.detail);
    return names[e.event]+(why?' · '+why:'');
  }
  if(e.event==='base_fault')return faultText(e.base?.faults || 0)+' · 底板已锁存';
  if(e.event==='motion_interrupted'){
    if(e.reason==='ESP32 link stop confirmed')return (linkStops[e.io?.vehicle_stop?.reason]||'车端控制链路异常')+' · 停车已确认，导航中止';
    if(e.io?.base?.faults || e.reason==='STM32 fault latched')return faultText(e.io?.base?.faults || 0)+' · 导航中止';
    const why=(e.io?.blocked_by||[]).map(k=>blocks[k]).filter(Boolean);
    return why.length?why.join('、')+' · 导航中止':(reasons[e.reason]||'导航中断');
  }
  if(e.event==='finished'){
    if(e.action_status===4)return events.some(v=>v.event==='first_forwarded'&&v.goal===e.goal)?'到达目标':'已在目标容差内';
    if(e.action_status===6&&view.collision_goal===e.goal)return 'Nav2 预测碰撞 · 导航中止';
    if(e.action_status===5){
      if(e.cancellation?.source==='operator')return '操作员已取消';
      if(e.cancellation?.source==='bridge')return describe({...e.cancellation,event:'motion_interrupted'},events,view);
      return '目标已取消';
    }
    return e.action_status===6?'导航中止':'导航已结束';
  }
  return (names[e.event]||'')+(reasons[e.reason]?' · '+reasons[e.reason]:'');
}
function recoveryText(bridge) {
  const failed=bridge.bridge_state==='failed', recovering=bridge.bridge_state==='recovering';
  if(!failed&&!recovering) return null;
  const confirmed=bridge.recovery_stop_confirmed;
  if(recovering){
    if(!confirmed) return {status:'恢复链路中', instruction:'正在重新确认停车并重连控制链路。',
      title:'正在恢复控制链路', help:'确认停车后才会检查新的控制订阅。'};
    const readers=bridge.wheel_command_readers;
    const progress=readers>1?`当前检测到 ${readers} 个订阅，等待旧订阅清除。`:
      '正在等待唯一的控制订阅和新的雷达、里程计及底板反馈。';
    const left=Number.isInteger(bridge.recovery_seconds_left)?` 还会等待约 ${bridge.recovery_seconds_left} 秒。`:'';
    return {status:'已停车 · 恢复链路中', instruction:'已确认停车，正在检查控制链路。',
      title:'停车已确认，等待链路恢复', help:progress+left+' 恢复后请重新选点。'};
  }
  if(confirmed) return {status:'已停车 · 链路未恢复', instruction:'已收到停车确认，控制链路仍不可用。',
    title:'停车已确认，需重启导航', help:'本次未能恢复唯一的控制链路。请关闭当前导航窗口，再打开启动程序。'};
  const mustRestart=bridge.blocked_by?.includes('stop_unconfirmed_restart_required');
  return {status:'停车未确认', instruction:'本次未收到认证停车确认。', title:mustRestart?'本会话需重启':'停车未确认',
    help:mustRestart?'确认车已停稳，再退出并重新启动导航。':'等待小车反馈，重连后会再次确认停车；原目标不会自动恢复。'};
}
function render(){
  const nav=state?.nav||{}, view=state?.view||{}, bridge=nav.bridge||{}, base=bridge.base||{};
  const online=state?.online&&state?.view_online, locked=Boolean(base.faults), stopping=bridge.bridge_state==='stopping';
  const failed=bridge.bridge_state==='failed', recovering=bridge.bridge_state==='recovering';
  const recovery=recoveryText(bridge);
  const manualActive=Boolean(nav.manual_press);
  const avoidanceText={park_replan:'遇阻 · 准备重规划',park_retreat:'等待停车 · 检查后方',
    goal_wait:'停车等待原目标清空',rear_wait:'停车复查后方雷达',park_rear_escape:'倒车受阻 · 等待停车',rear_escape:'停车检查前进绕行路线',retreat:'避障倒车中',park_resume:'等待停车 · 继续原目标'}[nav.avoid_phase];
  if(manualHold&&(!online||locked||failed||recovering||nav.manual_last===manualHold.press)) releaseKeyboard();
  text('mode',state?.mode==='sim'?'隔离模拟':state?'实车 · 本机':'等待连接');
  text('status',locked?'故障锁存':recovery?recovery.status:!online?'等待数据':stopping?'正在停车':
    manualActive?'手动控制':avoidanceText|| (nav.active?(bridge.bridge_state==='driving'?'导航中':'准备发车'):nav.ready?'已就绪':'等待就绪'));
  $('status').dataset.tone=locked||failed?'danger':!online||stopping||(!nav.ready&&!nav.active)?'warn':nav.ready?'ready':'';
  const waitOn=[...(nav.pending||[]).filter(k=>k!=='robot_io').map(k=>pending[k]||k),
    ...(bridge.blocked_by||[]).map(k=>blocks[k]).filter(Boolean)];
  text('instruction',frozen?'正在查看停车时的画面，返回实时地图可看当前状态。':locked?'底板禁止运动，排除故障后再导航。':
    recovery?recovery.instruction:!online?'正在连接地图和导航数据。':stopping?'等待小车确认停车。':
    manualActive?'键盘手动控制中，松开方向键停车。':manualEnabled?'按住方向键控制小车。':nav.active?(bridge.bridge_state==='driving'?'小车正在执行当前目标。':'已提交目标，正在规划或等待发车。'):nav.ready?'选择「点击导航」，在已建图的空地上单击。':
    (waitOn.length?'等待：'+waitOn.join('、'):'等待地图、定位与小车反馈。'));
  $('restartBanner').hidden=!recovery;
  text('restartTitle',recovery?.title||'');
  text('restartHelp',recovery?.help||'');
  $('faultBanner').hidden=!locked;
  text('faultTitle',locked?`${faultText(base.faults)} · 0x${base.faults.toString(16).toUpperCase().padStart(4,'0')}`:'');
  text('faultHelp',locked?(base.faults&12?'先断电移开卡阻，检查车轮能否自由转动；恢复后确认锁存消失。':'先在车旁排除故障，确认底板状态恢复。'):'');
  text('goal',nav.active&&nav.serial?'#'+nav.serial:'—');
  text('base',locked?'故障锁存':!state?.online||!base.fresh?'未确认':base.armed?'已使能':'已解除使能');
  $('base').dataset.tone=locked?'danger':'';
  text('age',state?.online?ms(bridge.scan_age_ms):'—');
  text('odomAge',state?.online?ms(bridge.odom_age_ms):'—');
  const battery=view.battery, hasVoltage=Number.isFinite(battery?.voltage_v);
  const oldBattery=Boolean(battery&&(!battery.fresh||!state?.view_online));
  text('battery',hasVoltage?`${battery.voltage_v.toFixed(2)} V`:'—');
  text('batteryNote',!battery?'等待反馈':oldBattery?'读数已过期':!hasVoltage?'无有效读数':
    state.mode==='sim'?'模拟读数':'实时');
  $('battery').dataset.tone=$('batteryNote').dataset.tone=oldBattery?'warn':'';
  $('retry').hidden=!state?.retry||locked||failed||manualEnabled; $('retry').disabled=!online||!nav.ready||!!frozen||busy;
  $('cancel').disabled=!state?.online||(!nav.active&&!manualActive&&!manualHold)||busy;
  $('manualPanel').hidden=!state?.manual_enabled;
  $('manualToggle').disabled=!state?.manual_enabled||!manualEnabled&&(!online||!nav.manual_ready||!!frozen||locked||busy);
  $('manualToggle').setAttribute('aria-pressed',manualEnabled);
  text('manualToggle',manualEnabled?'退出键盘手动':'启用键盘手动');
  const lastManualIssue=nav.manual_reason!=='released' && describeManual(nav.manual_reason,nav.manual_detail);
  const manualInfo=manualHold?`按住：${manualLabels[manualHold.direction]}`:
    manualActive?'正在结束手动控制…':manualEnabled&&stopping?'等待停车确认。':
    manualEnabled&&lastManualIssue?`上次操作：${lastManualIssue}。请松键后重新选择方向。`:
    manualEnabled&&!nav.manual_ready?'等待手动控制就绪。':manualEnabled?'等待方向键 · Esc 退出':'';
  $('manualStatus').hidden=!manualInfo; text('manualStatus',manualInfo);
  $('collision').disabled=!view.collision&&frozen?.kind!=='collision';
  $('faultSnapshot').disabled=!view.fault_snapshot&&frozen?.kind!=='fault';
  text('collision',frozen?.kind==='collision'?'返回实时图':'预测碰撞');
  text('faultSnapshot',frozen?.kind==='fault'?'返回实时图':'底板故障');
  text('collisionText',frozen?`目标 #${frozen.goal ?? '—'} · ${frozen.kind==='fault'?'收到故障反馈附近的画面。':'预测弧不一定包含阻挡点。'}`:'停车现场快照');
  text('snapshotFlag',frozen?(frozen.kind==='fault'?'底板故障':'预测碰撞')+' · 只读':'');
  $('snapshotFlag').hidden=!frozen;
  const events=view.events||[];
  const result=[...events].reverse().find(e=>['stop_unconfirmed','link_recovered','link_recovery_failed','base_fault','motion_interrupted','finished','rejected','avoid_stopped'].includes(e.event));
  let outcome=result;
  if(result?.event==='finished'&&result.action_status!==4&&result.action_status!==5){
    outcome=events.findLast(e=>e.goal===result.goal&&e.event==='motion_interrupted')||result;
  }
  text('result',outcome?`${outcome.goal?'#'+outcome.goal+' · ':''}${describe(outcome,events,view)}`:'暂无到点或中止记录。');
  $('result').dataset.tone=outcome?(outcome.action_status===4||outcome.event==='link_recovered'?'ready':'danger'):'';
  const interrupted=outcome?.event==='stop_unconfirmed'?events.findLast(e=>e.event==='motion_interrupted'&&e.goal===outcome.goal):null;
  text('resultDetail',interrupted?`中止原因：${describe(interrupted,events,view)}`:'');
  $('resultDetail').hidden=!interrupted;
  const rows=[...events].reverse().filter(e=>names[e.event]||['base_fault','motion_interrupted','finished'].includes(e.event)).slice(0,8);
  const key=JSON.stringify([rows,view.collision_goal]);
  if(lastEventKey!==key){
    const list=rows.map(e=>{
      const li=document.createElement('li'), time=document.createElement('time'), label=document.createElement('span');
      if(e.at_ns)time.textContent=clock.format(e.at_ns/1e6);
      label.textContent=(e.goal?'#'+e.goal+' · ':'')+describe(e,events,view);li.append(time,label);return li;
    });
    $('events').replaceChildren(...list);lastEventKey=key;
  }
  for(const id of ['point','pose']) $(id).disabled=!online||!nav.ready||!!frozen||locked||manualEnabled;
  draw();
}
// 定期获取后端的画面和状态；连续轮询只是刷新界面，不会重复下发车辆命令。
async function poll(){
  try{
    state=await api('/api/state',{signal:AbortSignal.timeout(1500)});
    const v=state.view||{};
    const grids=[['map','/api/map',v.map_rev]], layer=$('cost').value;
    if(!frozen && layer==='local') grids.push(['local','/api/costmap',v.cost_rev]);
    if(!frozen && layer==='global') grids.push(['global','/api/global-costmap',v.global_cost_rev]);
    await Promise.all(grids.map(async([name,route,rev])=>{
      if(rev&&maps[name]?.rev!==rev){try{maps[name]=makeGrid(await api(route),name!=='map');}catch{}}
    }));
    if(!fitted&&maps.map&&v.pose){fitted=true;fit();}
  }catch{if(state) state={...state,online:false,view_online:false,retry:null};}
  render();window.setTimeout(poll,160);
}
// 浏览器只提交本机网页接口的意图，实际规划和控制仍由后端处理。
async function send(action, payload={}){
  if(!state?.online||busy||((!state.view_online||frozen||!state.nav.ready)&&action!=='cancel')) return;
  if((action==='point'||action==='pose')&&!maps.map) return;
  busy=true; render();
  try{await api('/api/command',{method:'POST',headers:{'Content-Type':'application/json','X-View-Token':state.token},body:JSON.stringify({action,serial:state.nav.serial,...payload})});notice('');}
  catch(e){notice(e.message);}
  finally{window.setTimeout(()=>{busy=false;render();},200);}
}
function select(id){tool=id; for(const key of ['pan','point','pose']) $(key).setAttribute('aria-pressed',key===id);canvas.classList.toggle('aim',id!=='pan');}
for(const id of ['pan','point','pose']) $(id).onclick=()=>select(id);
for(const id of ['scan','plan','arc']) $(id).onchange=draw;
$('cost').onchange=()=>{if(!frozen)liveLayer=$('cost').value;draw();};
$('fit').onclick=fit;
$('cancel').onclick=()=>{releaseKeyboard();send('cancel');};

function manualRequest(action, hold){
  const body={action,serial:hold.serial,press:hold.press};
  if(action==='manual')body.direction=hold.direction;
  return api('/api/command',{method:'POST',headers:{'Content-Type':'application/json','X-View-Token':hold.token},
    body:JSON.stringify(body),keepalive:action==='manual_stop',signal:AbortSignal.timeout(action==='manual_stop'?250:105)});
}
// 松键、失焦或隐藏页面时尽快停止；即便网络没有送达停止消息，后端仍会在租约到期后停车。
function releaseKeyboard(){
  const hold=manualHold; manualHold=null;
  if(hold) manualRequest('manual_stop',hold).catch(()=>{}); // The lease still expires if the release cannot arrive.
}
function leaveKeyboard(){
  if(!manualEnabled)return;
  releaseKeyboard();manualEnabled=false;clearInterval(keyboardTimer);keyboardTimer=null;render();
}
// 方向键按住靠浏览器定时续租，不依赖操作系统的按键重复。
async function renewKeyboard(){
  const hold=manualHold;
  if(!hold||manualPending)return;
  if(document.hidden||!document.hasFocus()){leaveKeyboard();return;}
  manualPending=true;
  try{await manualRequest('manual',hold);}
  catch(e){
    // A single busy mailbox or HTTP timeout can be retried within the ROS lease.
    // Conflicts and rejected controls must be released before another press.
    if(manualHold===hold&&e.status>=400&&e.status<500){releaseKeyboard();render();}
  }
  finally{manualPending=false;}
}
$('manualToggle').onclick=()=>{
  if(!state?.manual_enabled)return;
  if(manualEnabled){leaveKeyboard();return;}
  select('pan'); manualEnabled=true; keyboardTimer=window.setInterval(renewKeyboard,70); render();
};
window.addEventListener('keydown',e=>{
  if(!manualEnabled)return;
  if(e.key==='Escape'){leaveKeyboard();return;}
  const direction=manualKeys[e.key];
  if(!direction||e.target.closest?.('input,select,textarea,[contenteditable]'))return;
  e.preventDefault();
  if(e.repeat||manualHold||manualPending||!state?.nav?.manual_ready||!state?.view_online||!state?.online||frozen)return;
  const press=Array.from(crypto.getRandomValues(new Uint8Array(16)),n=>n.toString(16).padStart(2,'0')).join('');
  manualHold={key:e.key,direction,press,serial:state.nav.serial,token:state.token};
  renewKeyboard();render();
});
window.addEventListener('keyup',e=>{
  if(manualHold?.key===e.key){e.preventDefault();releaseKeyboard();render();}
});
window.addEventListener('blur',leaveKeyboard);
window.addEventListener('pagehide',releaseKeyboard);
document.addEventListener('visibilitychange',()=>{if(document.hidden)leaveKeyboard();});
$('retry').onclick=()=>{if(state?.retry) send('retry',{offer:state.retry.token});};
function zoom(factor){anchor=null;camera.scale=Math.min(1800,Math.max(18,camera.scale*factor));draw();}
// 旋转仅改变画布视角。把角度归一化后同步方向指示，不修改地图坐标或目标姿态。
function rotateTo(angle){
  anchor=null;
  camera.angle=Math.atan2(Math.sin(angle),Math.cos(angle));
  const deg=Math.round(camera.angle*180/Math.PI);
  $('compassNeedle').setAttribute('transform',`rotate(${deg} 18 18)`);
  text('bearing',`${deg}°`);
  draw();
}
$('rotLeft').onclick=()=>rotateTo(camera.angle-Math.PI/12);
$('rotRight').onclick=()=>rotateTo(camera.angle+Math.PI/12);
$('north').onclick=()=>rotateTo(0);
$('zoomIn').onclick=()=>zoom(1.3);
$('zoomOut').onclick=()=>zoom(1/1.3);
$('full').onclick=async()=>{
  try{if(document.fullscreenElement)await document.exitFullscreen();else await document.documentElement.requestFullscreen();}
  catch{notice('浏览器未允许全屏，可用 F11。');}
};
document.addEventListener('fullscreenchange',()=>text('full',document.fullscreenElement?'退出全屏':'全屏演示'));
async function snapshot(kind){
  if(snapshotLoading)return;
  if(manualEnabled)leaveKeyboard();
  if(frozen?.kind===kind){frozen=null;$('cost').value=liveLayer;fit();render();return;}
  snapshotLoading=true;
  try{
    const data=await api('/api/'+kind);
    frozen={...data,kind,grid:makeGrid(data.map,false),layers:{local:makeGrid(data.costmap,true),global:makeGrid(data.global_costmap,true)}};
    $('cost').value=frozen.layers.local?'local':frozen.layers.global?'global':'off';
    select('pan');fit();render();
  }
  catch(e){notice(e.message);}
  finally{snapshotLoading=false;}
}
$('collision').onclick=()=>snapshot('collision');
$('faultSnapshot').onclick=()=>snapshot('fault');
const eventPoint=e=>{const r=canvas.getBoundingClientRect();return [e.clientX-r.left,e.clientY-r.top];};
canvas.oncontextmenu=e=>e.preventDefault();
canvas.onpointerdown=e=>{
  if(![0,2].includes(e.button)) return;
  anchor={start:eventPoint(e),tool:e.button===2||frozen?'pan':tool,serial:state?.nav?.serial};cursor=anchor.start;canvas.setPointerCapture(e.pointerId);
};
canvas.onpointermove=e=>{
  const next=eventPoint(e);
  if(anchor?.tool==='pan'&&cursor){
    const before=world(cursor), after=world(next);
    camera.x+=before[0]-after[0];camera.y+=before[1]-after[1];
  }
  cursor=next;const [x,y]=world(cursor);$('coords').textContent='MAP · '+x.toFixed(2)+' , '+y.toFixed(2)+' m';draw();
};
// 点选发送目标坐标；拖拽用起终点计算目标朝向。屏幕旋转不会改变物理目标的位置。
canvas.onpointerup=e=>{
  if(!anchor)return;
  const old=anchor;anchor=null;const end=eventPoint(e), d=Math.hypot(end[0]-old.start[0],end[1]-old.start[1]);
  if(old.serial===state?.nav?.serial){
    const [x,y]=world(old.start);
    if(old.tool==='point'&&d<7)send('point',{x,y});
    if(old.tool==='pose'&&d>=11){const [endX,endY]=world(end);send('pose',{x,y,yaw:Math.atan2(endY-y,endX-x)});}
  }
  draw();
};
canvas.onpointercancel=()=>{anchor=null;draw();};
canvas.addEventListener('wheel',e=>{e.preventDefault();anchor=null;const p=eventPoint(e),before=world(p);camera.scale=Math.min(1800,Math.max(18,camera.scale*Math.exp(-e.deltaY*.0013)));const after=world(p);camera.x+=before[0]-after[0];camera.y+=before[1]-after[1];draw();},{passive:false});
new ResizeObserver(draw).observe(canvas);
if(location.protocol==='file:'){$('blank').textContent='请使用启动脚本连接 ROS 2';$('status').textContent='尚未连接';}
else poll();
