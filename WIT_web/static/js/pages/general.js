import { $, askConfirm, downloadText, log, setBusy, showAction, toast, value } from '../core/ui.js';
import { activeDraft, activeMotor, ensureDraft, markDraftSent, on, setControlUnlocked, setDraft, state } from '../core/store.js';
import { postJson } from '../core/api.js?v=20261105-4';
import { TelemetryCharts } from '../components/telemetry-charts.js?v=20261103-7';

let liveTimer = null; let liveBusy = false; let livePending = false; let lastLiveAt = 0;

const STATUS_LABELS = {
  SWITCH_ON_DISABLED:'已失能', READY_TO_SWITCH_ON:'等待使能', SWITCHED_ON:'已上电',
  OPERATION_ENABLED:'运行使能', QUICK_STOP:'快速停止', FAULT:'故障',
  ENABLED:'运行使能', DISABLED:'已失能',
};

function renderTelemetry(motor) {
  if (!motor || motor.motor_id !== state.activeId) return;
  $('positionValue').textContent = value(motor.position);
  $('targetPositionValue').textContent = value(motor.target_position);
  $('velocityValue').textContent = value(motor.velocity);
  $('torqueValue').textContent = value(motor.torque);
  const rawStatus = motor.status_name || (motor.enabled_hint ? 'ENABLED' : 'DISABLED');
  $('statusValue').textContent = STATUS_LABELS[rawStatus] || rawStatus;
  $('statusValue').title = rawStatus;
  $('tempValue').textContent = `MOS ${value(motor.mos_temp, 1)}°C · 电机 ${value(motor.motor_temp, 1)}°C`;
}

function renderDraft() {
  const motor = activeMotor(); if (!motor) return;
  const draft = ensureDraft(motor.motor_id);
  if (document.activeElement !== $('modeSelect')) $('modeSelect').value = draft.mode;
  if (document.activeElement !== $('positionInput')) $('positionInput').value = Number(draft.position).toFixed(3);
  $('positionSlider').value = draft.position;
  if (document.activeElement !== $('velocityInput')) $('velocityInput').value = draft.velocity;
  if (document.activeElement !== $('velocityLimitInput')) $('velocityLimitInput').value = draft.velocityLimit;
  if (document.activeElement !== $('kpInput')) $('kpInput').value = draft.kp;
  if (document.activeElement !== $('kdInput')) $('kdInput').value = draft.kd;
  if (document.activeElement !== $('torqueInput')) $('torqueInput').value = draft.torque;
  $('draftPositionValue').textContent = value(draft.position);
  $('editStateBadge').textContent = draft.dirty ? '有未发送修改' : '与最后发送一致';
  $('editStateBadge').className = `edit-state ${draft.dirty ? 'dirty' : ''}`;
  updateModeFields();
}

function renderActive() {
  const motor = activeMotor();
  const controls = ['feedbackBtn','clearErrorBtn','enableBtn','disableBtn','moveBtn','zeroCalibrationBtn','zeroBtn','storeBtn','copyActualBtn','positionSlider'];
  controls.forEach((id) => { $(id).disabled = !motor; });
  if (!motor) return;
  const joint = motor.joint || { name: `电机 ${motor.motor_id}`, position_min: -3.142, position_max: 3.142 };
  $('motorTitle').textContent = `${joint.name} · 0x${motor.motor_id.toString(16).toUpperCase().padStart(2, '0')}`;
  $('motorSubtitle').textContent = `${joint.model || '—'} · 反馈 ID 0x${motor.feedback_id.toString(16).toUpperCase()} · ${motor.control_mode || '未配置模式'}`;
  $('positionInput').min = joint.position_min; $('positionInput').max = joint.position_max;
  $('positionSlider').min = joint.position_min; $('positionSlider').max = joint.position_max;
  $('positionRange').textContent = `${Number(joint.position_min).toFixed(3)} ～ ${Number(joint.position_max).toFixed(3)} rad`;
  renderTelemetry(motor); renderDraft();
}

function updateModeFields() {
  const mode = $('modeSelect').value;
  document.querySelectorAll('.mode-field').forEach((node) => {
    node.hidden = !node.dataset.modes.split(' ').includes(mode);
  });
  const help = {
    pos_vel: '位置模式只使用目标位置和速度限制；KP、KD和前馈力矩不参与该命令。',
    velocity: '速度模式只使用目标速度；位置滑条和MIT参数不会发送。',
    mit: 'MIT模式同时使用位置、速度、KP、KD和前馈力矩。',
  };
  $('modeHelp').textContent = help[mode];
  if (mode !== 'pos_vel') $('liveSendCheck').checked = false;
}

function collectBody() {
  const draft = activeDraft();
  const body = { mode:draft.mode, safety_confirmed:state.controlUnlocked };
  if (draft.mode === 'pos_vel') {
    body.position = Number(draft.position);
    body.velocity_limit = Number(draft.velocityLimit);
  } else if (draft.mode === 'velocity') {
    body.velocity = Number(draft.velocity);
  } else if (draft.mode === 'mit') {
    Object.assign(body, {
      position:Number(draft.position), velocity:Number(draft.velocity),
      kp:Number(draft.kp), kd:Number(draft.kd), torque:Number(draft.torque),
    });
  }
  return body;
}

async function move(silent = false) {
  const motor = activeMotor(); if (!motor) return false;
  if (!state.controlUnlocked) { showAction('请先解锁运动控制', 'error'); return false; }
  try {
    if (!silent) showAction(`${motor.joint.name}：正在发送目标…`, 'busy');
    const body = collectBody();
    const data = await postJson(`/api/motors/${motor.motor_id}/move`, body);
    markDraftSent(motor.motor_id);
    if (data.motor) Object.assign(motor, data.motor);
    if (!silent) { log(`${motor.joint.name} ${body.mode} 命令已发送`, 'ok'); toast('目标已发送', 'ok'); showAction(`${motor.joint.name}：命令已确认`, 'ok'); }
    return true;
  } catch (error) {
    showAction(`运动命令失败：${error.message}`, 'error'); log(error.message, 'error');
    if (silent) $('liveSendCheck').checked = false;
    return false;
  }
}

async function command(action) {
  const motor = activeMotor(); if (!motor) return;
  if (['enable'].includes(action) && !state.controlUnlocked) { showAction('请先解锁运动控制', 'error'); return; }
  if (action === 'zero' && !await askConfirm('设置当前零位', '该操作会修改并保存电机零点。确认电机已失能且机械结构已可靠支撑。')) return;
  if (action === 'store' && !await askConfirm('保存参数', '确认把当前参数写入电机非易失存储器？', false)) return;
  const buttonMap = { enable:'enableBtn', disable:'disableBtn', feedback:'feedbackBtn', clear_error:'clearErrorBtn', zero:'zeroBtn', store:'storeBtn' };
  const button = $(buttonMap[action]);
  try {
    setBusy(button, true, '发送中…');
    if (action === 'enable') {
      const draft = ensureDraft(motor.motor_id);
      if (draft.mode === 'pos_vel' && Number.isFinite(Number(motor.position))) setDraft(motor.motor_id, { position: Number(motor.position) });
      await postJson(`/api/motors/${motor.motor_id}/prepare`, { mode: draft.mode });
    }
    const data = await postJson(`/api/motors/${motor.motor_id}/command`, {
      action, velocity_limit:Number(ensureDraft(motor.motor_id).velocityLimit),
    });
    Object.assign(motor, data.motor || {});
    showAction(`${motor.joint.name}：操作成功`, 'ok'); toast('操作成功', 'ok');
  } catch (error) { showAction(`${motor.joint.name}：${error.message}`, 'error'); log(error.message, 'error'); }
  finally { setBusy(button, false); renderTelemetry(motor); }
}

function scheduleLive() {
  if (!$('liveSendCheck').checked) return;
  livePending = true;
  const flush = async () => {
    if (liveBusy || !livePending) return;
    // Coalesce pointer events and keep only the newest slider value. DM motion
    // frames are light enough for ~30 Hz while still avoiding an HTTP queue.
    const interval = state.interface === 'witd' ? 33 : 80;
    const wait = interval - (performance.now() - lastLiveAt);
    if (wait > 0) { clearTimeout(liveTimer); liveTimer = setTimeout(flush, wait); return; }
    liveBusy = true; livePending = false; lastLiveAt = performance.now();
    try { await move(true); } finally { liveBusy = false; if (livePending) flush(); }
  };
  flush();
}

async function batch(action, resultHandler) {
  const ids = [...state.motors.values()].filter((motor) => motor.online).map((motor) => motor.motor_id);
  if (!ids.length) { showAction('当前没有在线电机', 'error'); return; }
  if (['enable','stop'].includes(action) && !state.controlUnlocked) { showAction('请先解锁运动控制', 'error'); return; }
  if (action === 'disable' && !await askConfirm('全部失能', `将失能全部 ${ids.length} 台在线电机。承重机构可能立即下落，请先可靠支撑。`)) return;
  if (action === 'zero' && !await askConfirm('全部调零', `将把全部 ${ids.length} 台在线电机的当前位置分别设置为零位。该操作不会让电机运动，并要求所有电机均已失能。确认机械臂已可靠支撑且当前姿态就是新的零位。`)) return;
  try {
    showAction(`正在对全部在线电机执行操作…`, 'busy');
    const data = await postJson('/api/batch/command', { motor_ids: ids, action, mode: $('modeSelect').value, velocity_limit: Number($('velocityLimitInput').value), rollback_on_error: true, safety_confirmed: state.controlUnlocked });
    data.motors?.forEach((motor) => Object.assign(state.motors.get(motor.motor_id) || {}, motor));
    resultHandler(data); showAction(data.ok ? '全部电机操作完成' : '部分电机操作失败，已显示详细结果', data.ok ? 'ok' : 'error');
  } catch (error) { showAction(`全部电机操作失败：${error.message}`, 'error'); log(error.message, 'error'); }
}

async function calibrateSelectedZero() {
  const motor = activeMotor(); if (!motor) return;
  if (!state.controlUnlocked) { showAction('零位校准前请先解锁运动控制', 'error'); return; }
  const draft = activeDraft();
  if (!motor.enabled_hint) { showAction('零位校准需要先使能当前电机', 'error'); return; }
  // witd chooses POS_VEL by the outgoing command. A motor that was
  // already enabled before this page was opened can therefore legitimately
  // report control_mode=null even though the UI is ready to send POS_VEL.
  // Validate the command being sent, not the stale display-only mode field.
  if (draft?.mode !== 'pos_vel') {
    showAction('零位校准只能在“位置 + 速度限制”模式下执行', 'error'); return;
  }
  const name = motor.joint?.name || `J${motor.motor_id}`;
  if (!await askConfirm('单电机零位校准', `${name} 将按照当前速度限制运动到 0 rad。该操作只控制当前选中的电机，请确认运动范围无障碍。`)) return;
  setDraft(motor.motor_id, { position:0 });
  renderDraft();
  await move(false);
}

export function initGeneral({ charts, renderBatchResults }) {
  on('active', renderActive);
  on('motor', ({ motor }) => { renderTelemetry(motor); if (motor.motor_id === state.activeId) charts.push(motor); });
  on('draft', ({ motorId }) => { if (motorId === state.activeId) renderDraft(); });

  $('modeSelect').onchange = () => setDraft(state.activeId, { mode: $('modeSelect').value });
  const bindings = { positionInput:'position', velocityInput:'velocity', velocityLimitInput:'velocityLimit', kpInput:'kp', kdInput:'kd', torqueInput:'torque' };
  Object.entries(bindings).forEach(([id,key]) => {
    $(id).oninput = () => {
      const text = $(id).value.trim();
      if (!text || ['-', '+', '.', '-.', '+.'].includes(text)) return;
      const number = Number(text);
      if (Number.isFinite(number)) {
        setDraft(state.activeId, { [key]:number });
        if (key === 'position') $('positionSlider').value = number;
      }
    };
    $(id).onblur = () => {
      const motor = activeMotor(); const draft = activeDraft();
      let number = Number($(id).value);
      if (!Number.isFinite(number)) { renderDraft(); return; }
      if (key === 'position' && motor?.joint) number = Math.min(Number(motor.joint.position_max), Math.max(Number(motor.joint.position_min), number));
      if (key === 'velocityLimit' && motor?.joint) number = Math.min(Number(motor.joint.velocity_max), Math.max(0, number));
      if (key === 'kp') number = Math.min(500, Math.max(0, number));
      if (key === 'kd') number = Math.min(5, Math.max(0, number));
      if (!draft || Number(draft[key]) !== number) setDraft(state.activeId, { [key]:number });
      renderDraft();
    };
  });
  $('positionSlider').oninput = () => { setDraft(state.activeId, { position:Number($('positionSlider').value) }); scheduleLive(); };
  $('positionSlider').onchange = () => { if ($('liveSendCheck').checked) scheduleLive(); };
  $('copyActualBtn').onclick = () => { const motor = activeMotor(); if (Number.isFinite(Number(motor?.position))) setDraft(motor.motor_id, { position:Number(motor.position) }); };
  $('liveSendCheck').onchange = async () => {
    if (!$('liveSendCheck').checked) return;
    const motor = activeMotor();
    if (!state.controlUnlocked || !motor?.enabled_hint || activeDraft()?.mode !== 'pos_vel') { $('liveSendCheck').checked = false; showAction('实时跟随需要：控制已解锁、位置模式、电机已使能', 'error'); return; }
    if (!await askConfirm('开启实时跟随', '拖动滑条时电机会立即运动。确认急停可用且运动范围无障碍。')) $('liveSendCheck').checked = false;
  };

  $('unlockControlBtn').onclick = async () => {
    if (state.controlUnlocked) { setControlUnlocked(false); return; }
    if (await askConfirm('解锁运动控制', '确认机械结构已固定或可靠支撑、运动范围无障碍，并且可以立即急停或断电。', false)) setControlUnlocked(true);
  };
  $('moveBtn').onclick = () => move(false); $('enableBtn').onclick = () => command('enable'); $('disableBtn').onclick = () => command('disable');
  $('zeroCalibrationBtn').onclick = calibrateSelectedZero;
  $('feedbackBtn').onclick = () => command('feedback'); $('clearErrorBtn').onclick = () => command('clear_error'); $('zeroBtn').onclick = () => command('zero'); $('storeBtn').onclick = () => command('store');
  $('batchEnableBtn').onclick = () => batch('enable', renderBatchResults); $('batchStopBtn').onclick = () => batch('stop', renderBatchResults); $('batchDisableBtn').onclick = () => batch('disable', renderBatchResults); $('batchZeroBtn').onclick = () => batch('zero', renderBatchResults); $('batchClearBtn').onclick = () => batch('clear_error', renderBatchResults);
  $('pauseChartsBtn').onclick = () => { charts.setPaused(!charts.paused); $('pauseChartsBtn').textContent = charts.paused ? '继续' : '暂停'; };
  $('followChartsBtn').onclick = () => charts.followLatest();
  $('clearChartsBtn').onclick = () => charts.clear(); $('exportTelemetryBtn').onclick = () => downloadText(`wtzn-telemetry-${Date.now()}.csv`, charts.csv(), 'text/csv;charset=utf-8');
  updateModeFields();
}

export function createCharts() {
  return new TelemetryCharts({
    position:$('positionChart'), velocity:$('velocityChart'), torque:$('torqueChart'),
    showActual:$('showActualPosition'), showTarget:$('showTargetPosition'),
    followButton:$('followChartsBtn'),
    positionValue:$('positionLiveValue'), velocityValue:$('velocityLiveValue'), torqueValue:$('torqueLiveValue'),
  });
}

