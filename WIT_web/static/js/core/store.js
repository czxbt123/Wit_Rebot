const listeners = new Map();

export const state = {
  motors: new Map(),
  drafts: new Map(),
  selectedIds: new Set(),
  activeId: null,
  connected: false,
  interface: null,
  channel: null,
  runtimeName: null,
  instanceId: null,
  backend: null,
  motionProtocol: null,
  vendorExtension: null,
  privateObjectAccess: false,
  vendorParameterAccess: false,
  bitrate: null,
  armMode: false,
  controlUnlocked: false,
  socket: null,
};

export function on(event, handler) {
  if (!listeners.has(event)) listeners.set(event, new Set());
  listeners.get(event).add(handler);
  return () => listeners.get(event)?.delete(handler);
}

export function emit(event, payload) {
  listeners.get(event)?.forEach((handler) => handler(payload));
  listeners.get('*')?.forEach((handler) => handler({ event, payload }));
}

export function activeMotor() { return state.motors.get(state.activeId) || null; }
export function activeDraft() { return state.drafts.get(state.activeId) || null; }

export function defaultDraft(motor) {
  const actual = Number(motor?.position);
  const target = Number(motor?.target_position);
  return {
    mode: motor?.control_mode || 'pos_vel',
    position: Number.isFinite(target) ? target : Number.isFinite(actual) ? actual : 0,
    velocity: 0,
    velocityLimit: Math.min(0.2, Number(motor?.joint?.velocity_max) || 0.2),
    kp: Number(motor?.joint?.recommended_kp) || 2,
    kd: Number(motor?.joint?.recommended_kd) || 0.1,
    torque: 0,
    dirty: false,
  };
}

export function ensureDraft(motorId) {
  if (!state.drafts.has(motorId)) state.drafts.set(motorId, defaultDraft(state.motors.get(motorId)));
  return state.drafts.get(motorId);
}

export function setDraft(motorId, patch) {
  const draft = ensureDraft(motorId);
  Object.assign(draft, patch, { dirty: true });
  emit('draft', { motorId, draft });
  return draft;
}

export function markDraftSent(motorId) {
  const draft = ensureDraft(motorId);
  draft.dirty = false;
  emit('draft', { motorId, draft });
}

export function mergeMotor(motor) {
  if (!motor) return;
  const previous = state.motors.get(motor.motor_id) || {};
  const merged = { ...previous, ...motor };
  state.motors.set(motor.motor_id, merged);
  if (state.activeId == null) {
    state.activeId = motor.motor_id;
    state.selectedIds.add(motor.motor_id);
  }
  emit('motor', { motor: merged, previous });
}

export function replaceMotors(motors) {
  state.motors.clear(); state.drafts.clear(); state.selectedIds.clear(); state.activeId = null;
  motors.forEach(mergeMotor);
  emit('motors-reset', motors);
  if (state.activeId != null) emit('active', activeMotor());
}

export function selectMotor(motorId) {
  state.activeId = Number(motorId);
  ensureDraft(state.activeId);
  emit('active', activeMotor());
}

export function setConnection(data) {
  state.connected = Boolean(data.connected);
  state.interface = data.interface || null;
  state.channel = data.channel || null;
  state.runtimeName = data.runtime_name || null;
  state.instanceId = data.instance_id || null;
  state.backend = data.backend || null;
  state.motionProtocol = data.motion_protocol || null;
  state.vendorExtension = data.vendor_extension || null;
  state.privateObjectAccess = Boolean(data.private_object_access);
  state.vendorParameterAccess = Boolean(data.vendor_parameter_access);
  if(data.bitrate!=null)state.bitrate=Number(data.bitrate);
  if (!state.connected) state.controlUnlocked = false;
  emit('connection', data);
}

export function setControlUnlocked(value) {
  state.controlUnlocked = Boolean(value);
  emit('control-lock', state.controlUnlocked);
}
