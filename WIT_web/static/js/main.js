import { api, postJson } from './core/api.js?v=20261105-4';
import { $, log, showAction } from './core/ui.js';
import { mergeMotor, on, replaceMotors, selectMotor, setConnection, state } from './core/store.js';
import { createCharts, initGeneral } from './pages/general.js?v=20261105-6';
import { initRobot } from './pages/robot.js?v=20261105-5';
import { initParameters } from './pages/parameters.js?v=20261110-1';
import { initDiagnostics, renderConnection } from './pages/diagnostics.js?v=20261105-2';

const FAULT_STATES = new Set(['FAULT', 'FAULT_REACTION_ACTIVE']);

function motorHasFault(motor) {
  return FAULT_STATES.has(motor.status_name) || Number(motor.error_code || 0) !== 0;
}

let motorRenderPending = false;
function scheduleMotorList() {
  if (motorRenderPending) return;
  motorRenderPending = true;
  requestAnimationFrame(() => { motorRenderPending = false; renderMotorList(); });
}

function renderMotorList() {
  const motors=[...state.motors.values()].sort((a,b)=>a.motor_id-b.motor_id);
  $('motorCount').textContent=`${motors.length} 台`;
  if(!motors.length){$('motorList').innerHTML='<p class="empty">请先连接并扫描电机</p>';return;}
  $('motorList').innerHTML='';
  motors.forEach((motor)=>{
    const card=document.createElement('div'); card.className=`motor-card ${motor.motor_id===state.activeId?'active':''}`;
    const fault=motorHasFault(motor);
    card.innerHTML=`<div><strong><i class="state-dot ${fault?'fault':motor.online?'online':''}"></i>${motor.joint?.name||`电机 ${motor.motor_id}`} · 0x${motor.motor_id.toString(16).toUpperCase().padStart(2,'0')}</strong><span>${motor.online?'在线':'离线'} · ${motor.enabled_hint?'已使能':'已失能'} · ${motor.status_name||'无状态'}</span></div>`;
    card.onclick=()=>{selectMotor(motor.motor_id);scheduleMotorList();};
    $('motorList').appendChild(card);
  });
}

export function renderBatchResults(data) {
  const results=data?.results||[];
  $('batchResults').innerHTML=results.length?results.map((item)=>`<div class="batch-result"><strong>J${item.motor_id}</strong><span class="${item.ok?'ok':'error'}">${item.ok?'✓':'✕'}</span><span>${item.message}</span></div>`).join(''):'<p class="empty">暂无批量操作</p>';
  document.querySelector('[data-page="diagnostics"]')?.classList.toggle('has-alert',results.some((item)=>!item.ok));
}

let focusTimer = null;
function syncTelemetryFocus(pageName=null){
  clearTimeout(focusTimer);
  focusTimer=setTimeout(()=>{
    const page=pageName||document.querySelector('.nav-btn.active')?.dataset.page||'joint';
    postJson('/api/telemetry/focus',{scope:page==='robot'?'arm':'joint',motor_id:state.activeId}).catch(()=>{});
  },30);
}
function activatePage(name){const target=document.querySelector(`.nav-btn[data-page="${name}"]`)||document.querySelector('.nav-btn');document.querySelectorAll('.nav-btn').forEach((node)=>node.classList.toggle('active',node===target));document.querySelectorAll('.page').forEach((page)=>page.classList.toggle('active',page.dataset.pageView===target.dataset.page));syncTelemetryFocus(target.dataset.page);}
function initNavigation(){document.querySelectorAll('.nav-btn').forEach((button)=>button.onclick=()=>{location.hash=button.dataset.page;activatePage(button.dataset.page);});activatePage(location.hash.slice(1)||'joint');window.addEventListener('hashchange',()=>activatePage(location.hash.slice(1)||'joint'));}

function initDeviceRail(){const workspace=$('workspace');const toggles=[...document.querySelectorAll('[data-rail-toggle]')];const setCollapsed=(collapsed)=>{workspace.classList.toggle('rail-collapsed',collapsed);toggles.forEach((button)=>{button.title=collapsed?'展开设备栏':'收起设备栏';button.setAttribute('aria-label',button.title);});localStorage.setItem('wtzn-device-rail',collapsed?'collapsed':'open');setTimeout(()=>window.dispatchEvent(new Event('resize')),220);};$('hideDeviceRailBtn').onclick=()=>setCollapsed(true);toggles.forEach((button)=>button.onclick=()=>setCollapsed(!workspace.classList.contains('rail-collapsed')));setCollapsed(localStorage.getItem('wtzn-device-rail')==='collapsed');}

function connectWebSocket(){const scheme=location.protocol==='https:'?'wss':'ws';const socket=new WebSocket(`${scheme}://${location.host}/ws`);state.socket=socket;socket.onopen=()=>socket.send('hello');socket.onmessage=({data})=>{try{const message=JSON.parse(data);if(message.motor)mergeMotor(message.motor);if(message.motors)message.motors.forEach(mergeMotor);if(message.type==='error')log(message.message,'error');if(message.type==='warning')log(message.message,'warning');}catch(error){log(`WebSocket 数据错误：${error.message}`,'error');}};socket.onclose=()=>setTimeout(connectWebSocket,1200);}

async function syncStatus(){try{const hadActive=state.activeId!=null;const status=await api('/api/status');setConnection(status);state.armMode=Boolean(status.arm_mode);status.motors.forEach(mergeMotor);renderConnection();if(!hadActive&&state.activeId!=null)selectMotor(state.activeId);}catch(error){showAction(`状态同步失败：${error.message}`,'error');}}

function initShared(){
  on('motor',({motor,previous})=>{if(previous.online!==motor.online||previous.enabled_hint!==motor.enabled_hint||previous.status_name!==motor.status_name||!previous.motor_id)scheduleMotorList();});on('motors-reset',()=>{scheduleMotorList();syncTelemetryFocus();});on('active',()=>{scheduleMotorList();syncTelemetryFocus();});
  on('connection',renderConnection);on('control-lock',(unlocked)=>{$('controlLockBadge').className=`badge ${unlocked?'unlocked':'locked'}`;$('controlLockBadge').textContent=unlocked?'控制已解锁':'控制已锁定';$('unlockControlBtn').textContent=unlocked?'锁定运动控制':'解锁运动控制';});
  $('clearBatchResultBtn').onclick=()=>renderBatchResults({results:[]});
}

function initInterfaceZoom(){
  let zoom=Math.min(1.5,Math.max(.55,Number(localStorage.getItem('wtzn-ui-zoom'))||1));
  const apply=()=>{document.documentElement.style.zoom=String(zoom);localStorage.setItem('wtzn-ui-zoom',String(zoom));};
  apply();
  window.addEventListener('wheel',(event)=>{
    if(!event.ctrlKey)return;
    event.preventDefault();
    event.stopImmediatePropagation();
    zoom=Math.min(1.5,Math.max(.55,Math.round((zoom+(event.deltaY<0?.05:-.05))*20)/20));
    apply();showAction(`界面缩放 ${Math.round(zoom*100)}%`,'info');
  },{passive:false,capture:true});
}

(async()=>{initNavigation();initDeviceRail();initInterfaceZoom();initShared();const charts=createCharts();initGeneral({charts,renderBatchResults});initRobot({renderBatchResults});initParameters();initDiagnostics();await syncStatus();connectWebSocket();setInterval(syncStatus,1500);renderMotorList();})();

