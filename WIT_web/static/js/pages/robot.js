import { postJson } from '../core/api.js';
import { $, askConfirm, log, setBusy, showAction, toast, value } from '../core/ui.js';
import { on, state } from '../core/store.js';

const simulation = { active:false, targets:new Map() };
let robotRenderTimer = null;
const FAULT_STATES = new Set(['FAULT', 'FAULT_REACTION_ACTIVE']);

function motorHasFault(motor) {
  return FAULT_STATES.has(motor.status_name) || Number(motor.error_code || 0) !== 0;
}

function scheduleRobotRender() {
  if (robotRenderTimer) return;
  robotRenderTimer = setTimeout(() => { robotRenderTimer = null; renderRobot(); }, 50);
}

function robotIds() { return [1,2,3,4,5,6,7].filter((id) => state.motors.has(id)); }

function renderRobot() {
  const motors = [...state.motors.values()].sort((a,b) => a.motor_id-b.motor_id);
  $('armModeBadge').className = `badge ${state.armMode ? 'online' : 'offline'}`;
  $('armModeBadge').textContent = state.armMode ? '全部关节保持中' : '未保持';
  if(document.activeElement?.matches?.('[data-sim-slider],[data-sim-input]')) return;
  $('jointStatusTable').innerHTML = motors.filter((m) => m.motor_id <= 7).map((motor) => {
    const fault = motorHasFault(motor);
    const cls = fault ? 'fault' : motor.enabled_hint ? 'enabled' : '';
    const min=Number(motor.joint?.position_min??-3.14),max=Number(motor.joint?.position_max??3.14),current=simulation.targets.has(motor.motor_id)?simulation.targets.get(motor.motor_id):Number(motor.position)||0;
    return `<div class="joint-row"><strong>J${motor.motor_id}</strong><span>${motor.joint?.name || ''}<br><small>实际 ${value(motor.position)} rad · ${value(motor.torque,3)} N·m</small></span><span class="state-pill ${cls}">${fault ? motor.status_name : motor.enabled_hint ? '已使能' : motor.online ? '在线' : '离线'}</span><span class="joint-sim-control"><input data-sim-slider="${motor.motor_id}" type="range" min="${min}" max="${max}" step="0.001" value="${current}"><input data-sim-input="${motor.motor_id}" type="number" min="${min}" max="${max}" step="0.001" value="${current.toFixed(3)}"></span><small>${min.toFixed(2)}～${max.toFixed(2)}</small></div>`;
  }).join('') || '<p class="empty">尚未扫描机械臂关节</p>';
  if(!simulation.active) window.robotViewer?.setMotors(motors);
  document.querySelectorAll('[data-sim-slider],[data-sim-input]').forEach((node)=>node.oninput=()=>{
    const id=Number(node.dataset.simSlider||node.dataset.simInput),other=$(node.dataset.simSlider?`jointSimInput${id}`:`jointSimSlider${id}`)||document.querySelector(node.dataset.simSlider?`[data-sim-input="${id}"]`:`[data-sim-slider="${id}"]`),number=Number(node.value);
    if(!Number.isFinite(number))return;if(other)other.value=node.dataset.simSlider?number.toFixed(3):number;simulation.targets.set(id,number);simulation.active=true;applySimulation();
  });
}

function applySimulation(){const joints=[1,2,3,4,5,6,7].map((id)=>{const chosen=simulation.targets.has(id)?simulation.targets.get(id):Number(state.motors.get(id)?.position);return Number.isFinite(chosen)?chosen:0;});window.robotViewer?.setSimulatedJoints(joints);$('viewerModeHelp').textContent='当前为本地仿真姿态；不会发送 CAN。青色曲线为末端轨迹。';}
function captureSimulation(){[1,2,3,4,5,6,7].forEach((id)=>simulation.targets.set(id,Number(state.motors.get(id)?.position)||0));simulation.active=true;renderRobot();applySimulation();showAction('已把实际姿态复制到本地仿真','ok');}
function followFeedback(){simulation.active=false;simulation.targets.clear();window.robotViewer?.useActualFeedback();$('viewerModeHelp').textContent='当前跟随实际反馈；青色曲线为本地仿真末端轨迹';renderRobot();}

async function holdArm() {
  if (!state.controlUnlocked) { showAction('请先在通用调试页解锁运动控制', 'error'); return; }
  if (robotIds().length < 7) { showAction('机械臂模式需要扫描到 J1～J7', 'error'); return; }
  if (!await askConfirm('全部使能并保持', '系统将读取七轴当前位置、配置位置模式并使能。机械臂会立即产生保持力。确认机构已可靠支撑。')) return;
  const button = $('armHoldBtn');
  try {
    setBusy(button,true,'正在锁定…'); showAction('正在捕获七轴位置并执行原子使能…','busy');
    const data = await postJson('/api/arm/hold',{ velocity_limit:Number($('armHoldVelocity').value), safety_confirmed:true });
    state.armMode = data.arm_mode; data.motors?.forEach((m) => state.motors.set(m.motor_id,{...(state.motors.get(m.motor_id)||{}),...m}));
    renderRobot(); showAction('机械臂已保持当前位置','ok'); toast('七轴使能成功','ok');
  } catch(error) { showAction(`机械臂锁定失败：${error.message}`,'error'); log(error.message,'error'); }
  finally { setBusy(button,false); }
}

async function releaseArm() {
  if (!await askConfirm('立即全部失能', '不会回零。全部关节将立即释放，机械臂可能因重力下落。请先托住承重关节。')) return;
  try { const data = await postJson('/api/arm/release'); state.armMode=data.arm_mode; data.motors?.forEach((m)=>state.motors.set(m.motor_id,{...(state.motors.get(m.motor_id)||{}),...m})); renderRobot(); showAction('全部关节已失能','ok'); }
  catch(error){ showAction(`全部失能失败：${error.message}`,'error'); }
}

async function safeHomeArm() {
  if (!state.controlUnlocked) { showAction('请先在通用调试页解锁运动控制', 'error'); return; }
  if (!await askConfirm('安全回零并失能', 'J1～J6 将按最小 jerk 轨迹慢速回到零位，随后全部关节失能。请确认整条路径无障碍并准备急停。')) return;
  const button = $('armSafeHomeBtn');
  try {
    setBusy(button,true,'正在回零…');
    showAction('机械臂正在受控回零；不要切断 runtime 连接…','busy');
    const data = await postJson('/api/arm/exit',{policy:'home',velocity_limit:Number($('armHoldVelocity').value),safety_confirmed:true});
    state.armMode=data.arm_mode;
    data.motors?.forEach((m)=>state.motors.set(m.motor_id,{...(state.motors.get(m.motor_id)||{}),...m}));
    renderRobot();
    showAction(data.accepted?'已回零并失能':`已失能，但最终误差 ${Number(data.maximum_error_rad||0).toFixed(4)} rad`,data.accepted?'ok':'error');
  } catch(error) { showAction(`安全回零失败：${error.message}`,'error'); }
  finally { setBusy(button,false); }
}

async function armBatch(action, renderBatchResults) {
  if (['stop'].includes(action) && !state.controlUnlocked) { showAction('请先解锁运动控制','error'); return; }
  try { const data=await postJson('/api/batch/command',{motor_ids:robotIds(),action,mode:'pos_vel',velocity_limit:Number($('armHoldVelocity').value),rollback_on_error:true,safety_confirmed:state.controlUnlocked}); renderBatchResults(data); showAction(data.ok?'七轴批量操作完成':'部分关节操作失败',data.ok?'ok':'error'); }
  catch(error){ showAction(`七轴批量操作失败：${error.message}`,'error'); }
}

function parseTrajectory() {
  const rows = $('trajectoryInput').value.split(/\r?\n/).map((line)=>line.trim()).filter(Boolean).map((line,index)=>{
    const values=line.split(/[\s,;]+/).map(Number);
    if(values.length!==8||values.some((v)=>!Number.isFinite(v))) throw new Error(`第 ${index+1} 行必须包含时间和7个关节数值`);
    return {time:values[0],joints:values.slice(1)};
  });
  if(rows.length<2) throw new Error('至少需要两个轨迹点');
  for(let i=1;i<rows.length;i+=1) if(rows[i].time<=rows[i-1].time) throw new Error('轨迹时间必须严格递增');
  rows.forEach((row,rowIndex)=>row.joints.forEach((position,jointIndex)=>{ const motor=state.motors.get(jointIndex+1); if(motor?.joint&&(position<motor.joint.position_min||position>motor.joint.position_max)) throw new Error(`第 ${rowIndex+1} 行 J${jointIndex+1} 超出软件限位`); }));
  return rows;
}

export function initRobot({renderBatchResults}) {
  on('motor',scheduleRobotRender); on('motors-reset',scheduleRobotRender); on('active',scheduleRobotRender);
  $('armHoldBtn').onclick=holdArm; $('armSafeHomeBtn').onclick=safeHomeArm; $('armReleaseBtn').onclick=releaseArm; $('armStopBtn').onclick=()=>armBatch('stop',renderBatchResults); $('armClearBtn').onclick=()=>armBatch('clear_error',renderBatchResults);
  $('resetViewBtn').onclick=()=>window.robotViewer?.resetView(); $('clearTrailBtn').onclick=()=>window.robotViewer?.clearTrail(); $('stopPreviewBtn').onclick=()=>window.robotViewer?.stopPreview();
  $('captureSimulationBtn').onclick=captureSimulation;$('useFeedbackPoseBtn').onclick=followFeedback;
  $('loadTrajectoryExampleBtn').onclick=()=>{$('trajectoryInput').value='0,0,-0.5,-0.5,0,0,0,0\n2,0.3,-0.8,-0.9,0.2,0,0.4,-1';$('trajectorySummary').textContent='已载入示例：2 秒、2 个路点，仅用于本地 URDF 仿真。';};
  $('previewTrajectoryBtn').onclick=()=>{ try{const rows=parseTrajectory(); window.robotViewer?.previewTrajectory(rows); $('trajectorySummary').textContent=`已载入 ${rows.length} 个路点，总时长 ${rows.at(-1).time.toFixed(2)} s；仅本地预览，不发送CAN。`; showAction('轨迹预览已开始','ok');}catch(error){showAction(`轨迹数据错误：${error.message}`,'error');} };
  renderRobot();
}

