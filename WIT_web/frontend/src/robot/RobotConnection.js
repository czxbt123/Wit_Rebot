/**
 * WIT runtime adapter for the official Panthera-HT Host frontend.
 *
 * Upstream talks to a Flask-SocketIO process that owns the vendor SDK. In this
 * monorepo the browser uses FastAPI and WIT_RPC/1; only witd may own hardware.
 */

class EventBridge {
    constructor(owner) {
        this.owner = owner;
        this.handlers = new Map();
    }

    on(event, callback) {
        if (!this.handlers.has(event)) this.handlers.set(event, new Set());
        this.handlers.get(event).add(callback);
        return this;
    }

    off(event, callback = null) {
        if (callback) this.handlers.get(event)?.delete(callback);
        else this.handlers.delete(event);
        return this;
    }

    emit(event, data = {}, { propagate = false } = {}) {
        return this.owner.handleUiCommand(event, data).catch(async (error) => {
            // A rejected hardware command must not remain displayed as if it
            // had been accepted. Re-apply the measured state immediately.
            await this.owner.refreshStatus().catch(() => {});
            this.owner.reportError(error);
            // Awaiting workflows such as TeachingUI must see the rejection.
            // Fire-and-forget slider events retain Socket.IO-style behavior
            // and rely on the visible error notification above.
            if (propagate) throw error;
            return undefined;
        });
    }

    dispatch(event, data = {}) {
        this.handlers.get(event)?.forEach((callback) => callback(data));
    }

    disconnect() {
        this.owner.disconnect();
    }
}

const ROS_GRIPPER_TRAVEL_METERS = 0.04;
const WEB_GRIPPER_MAX_RADIANS = 2.0;
const MAX_ROS_HEARTBEAT_FAILURES = 3;
const ROS_STATUS_POLL_MS = 250;
const ROS_FOLLOW_INTERVAL_MS = 50;

export class RobotConnection {
    constructor() {
        this.socket = null;
        this.websocket = null;
        this.connected = false;
        this.serverUrl = null;
        this.robotConfig = null;
        this.demoMode = false;
        this.controlMode = 'position';
        this.directMotorMode = 'pos_vel';
        this.motors = new Map();
        this.lastCommandTime = 0;
        this.commandInterval = 20;
        this.intentionalDisconnect = false;
        this.connectionType = null;
        this.rosSessionId = null;
        this.rosStatus = null;
        this.rosPollTimer = null;
        this.rosHeartbeatTimer = null;
        this.rosHeartbeatFailures = 0;
        this.rosPollInFlight = false;
        this.rosFeedbackSocket = null;
        this.rosFeedbackReconnectTimer = null;
        this.lastRosFeedbackSequence = null;
        this.mirrorRosFeedback = false;
        this.rosFollowEnabled = false;
        this.rosFollowLatest = null;
        this.rosFollowTimer = null;
        this.rosFollowInFlight = false;
        this.rosFollowLastSend = 0;

        this.onStateUpdate = null;
        this.onConfigReceived = null;
        this.onConnected = null;
        this.onDisconnected = null;
        this.onError = null;
        this.onModeChanged = null;
        this.onRosStatus = null;
        this.currentState = this.emptyState();
    }

    emptyState() {
        return {
            positions: [], velocities: [], torques: [], target_positions: [],
            control_mode: 'position', impedance_target: [], ee_position: null,
            ee_euler: null, external_wrench: [0, 0, 0, 0, 0, 0],
            target_ee_position: [], control_torques: [], gripper_position: 0,
            timestamp: 0,
        };
    }

    async request(path, options = {}) {
        const response = await fetch(path, {
            headers: { 'Content-Type': 'application/json', ...(options.headers || {}) },
            ...options,
        });
        const payload = await response.json().catch(() => ({}));
        if (!response.ok) {
            const detail = payload.detail || payload.error;
            throw new Error(detail || `HTTP ${response.status}`);
        }
        return payload;
    }

    t(key, fallback) { return window.i18n?.t(key) || fallback; }

    async connect(channel = '127.0.0.1:8765') {
        if (this.connected || this.websocket) await this.disconnect();
        this.serverUrl = channel || '127.0.0.1:8765';
        this.intentionalDisconnect = false;
        await this.request('/api/connect', {
            method: 'POST',
            body: JSON.stringify({ interface: 'witd', channel: this.serverUrl, bitrate: 0 }),
        });

        this.robotConfig = await this.fetchConfig();
        this.demoMode = Boolean(this.robotConfig.demo_mode);
        this.controlMode = 'position';
        this.directMotorMode = 'pos_vel';
        this.socket = new EventBridge(this);

        const scheme = window.location.protocol === 'https:' ? 'wss' : 'ws';
        const websocket = new WebSocket(`${scheme}://${window.location.host}/ws`);
        this.websocket = websocket;
        await new Promise((resolve, reject) => {
            const timeout = window.setTimeout(() => reject(new Error('WebSocket connection timeout')), 5000);
            websocket.onopen = () => {
                window.clearTimeout(timeout);
                websocket.send('panthera-host');
                resolve();
            };
            websocket.onerror = () => {
                window.clearTimeout(timeout);
                reject(new Error('WebSocket connection failed'));
            };
        });

        websocket.onmessage = (event) => this.handleRuntimeMessage(event.data);
        websocket.onclose = () => {
            this.websocket = null;
            if (!this.intentionalDisconnect) this.markDisconnected();
        };
        this.connected = true;
        this.connectionType = 'witd';
        if (this.onConnected) this.onConnected();
        if (this.onConfigReceived) this.onConfigReceived(this.robotConfig);
        await this.refreshStatus();
        return true;
    }

    async disconnect() {
        if (this.connectionType === 'ros') return this.disconnectRos(true);
        this.intentionalDisconnect = true;
        const websocket = this.websocket;
        this.websocket = null;
        if (websocket) websocket.close();
        if (this.connected) {
            await this.request('/api/disconnect', { method: 'POST', body: '{}' }).catch(() => {});
        }
        this.markDisconnected();
    }

    markDisconnected() {
        const wasConnected = this.connected;
        const previousType = this.connectionType;
        this.stopRosPolling();
        this.connected = false;
        this.connectionType = null;
        this.rosSessionId = null;
        this.clearRosFollowState(true);
        this.socket = null;
        this.robotConfig = null;
        this.motors.clear();
        this.currentState = this.emptyState();
        if (wasConnected && this.onDisconnected) this.onDisconnected(previousType);
    }

    reportError(error) {
        console.error('[WIT Runtime]', error);
        if (this.onError) this.onError(error);
    }

    handleRuntimeMessage(raw) {
        try {
            const message = JSON.parse(raw);
            if (message.type === 'connection') {
                if (message.connected === false && this.connectionType === 'witd') {
                    const websocket = this.websocket;
                    this.websocket = null;
                    this.intentionalDisconnect = true;
                    websocket?.close();
                    this.markDisconnected();
                }
                return;
            }
            if (message.motor) this.mergeMotor(message.motor, false);
            if (message.motors) message.motors.forEach((motor) => this.mergeMotor(motor, false));
            if (message.motor || message.motors) this.publishState();
            if (message.type === 'error') this.reportError(new Error(message.message || 'Runtime error'));
        } catch (error) {
            this.reportError(error);
        }
    }

    mergeMotor(motor, publish = true) {
        if (!motor || motor.motor_id == null) return;
        const previous = this.motors.get(Number(motor.motor_id)) || {};
        this.motors.set(Number(motor.motor_id), { ...previous, ...motor });
        if (publish) this.publishState();
    }

    publishState() {
        const value = (id, field, fallback = 0) => {
            const number = Number(this.motors.get(id)?.[field]);
            return Number.isFinite(number) ? number : fallback;
        };
        const ids = [1, 2, 3, 4, 5, 6];
        this.currentState = {
            ...this.currentState,
            positions: ids.map((id) => value(id, 'position')),
            velocities: ids.map((id) => value(id, 'velocity')),
            torques: ids.map((id) => value(id, 'torque')),
            target_positions: ids.map((id) => value(id, 'target_position', value(id, 'position'))),
            gripper_position: value(7, 'position'), control_mode: 'position',
            timestamp: Date.now() / 1000,
        };
        if (this.onStateUpdate) this.onStateUpdate(this.currentState);
    }

    async refreshStatus() {
        const status = await this.request('/api/status');
        // The browser WebSocket can outlive the backend's witd RPC stream.
        // Reconcile against the authoritative backend state so the page never
        // remains green while every command fails with "尚未连接 witd".
        if (status.connected === false && this.connected && this.connectionType === 'witd') {
            const websocket = this.websocket;
            this.websocket = null;
            this.intentionalDisconnect = true;
            websocket?.close();
            this.markDisconnected();
            return status;
        }
        (status.motors || []).forEach((motor) => this.mergeMotor(motor, false));
        this.publishState();
        return status;
    }

    async fetchConfig() { return this.request('/api/config'); }
    getState() { return this.currentState; }
    getConfig() { return this.robotConfig; }
    supports(feature) {
        return this.connected && this.connectionType === 'witd'
            && Boolean(this.robotConfig?.features?.includes(feature));
    }
    getMode() { return this.controlMode; }
    isConnected() { return this.connected; }
    isDemoMode() { return this.demoMode; }
    isRosConnected() { return this.connected && this.connectionType === 'ros'; }
    hasValidRosFeedback() { return this.isRosConnected() && Boolean(this.rosStatus?.feedback_valid); }
    hasValidDirectFeedback() {
        if (!this.connected || this.connectionType !== 'witd') return false;
        return [1, 2, 3, 4, 5, 6].every((id) => {
            const motor = this.motors.get(id);
            const age = Number(motor?.feedback_age_ms);
            return Boolean(motor && motor.online !== false && Number.isFinite(Number(motor.position)) &&
                (!Number.isFinite(age) || age <= 1000));
        });
    }
    hasValidFeedback() {
        return this.connectionType === 'ros'
            ? this.hasValidRosFeedback()
            : this.hasValidDirectFeedback();
    }
    canSendMotion() {
        if (!this.connected) return false;
        if (this.connectionType === 'witd') {
            const armMotors = [1, 2, 3, 4, 5, 6].map((id) => this.motors.get(id));
            return this.hasValidDirectFeedback() &&
                armMotors.every((motor) => motor?.online !== false && motor?.enabled_hint === true);
        }
        if (this.connectionType !== 'ros') return false;
        return Boolean(this.rosSessionId && this.rosStatus?.ros_session &&
            this.rosStatus?.feedback_valid && this.rosStatus?.hardware_ready &&
            this.rosStatus?.motors_enabled && this.rosStatus?.control_ready &&
            this.rosStatus?.control_lease_valid && this.rosStatus?.control_allowed &&
            this.rosStatus?.web_control_authorized && !this.rosStatus?.motion_blocked &&
            !this.rosStatus?.executing);
    }

    canFollowMotion() {
        return Boolean(this.connected && this.connectionType === 'ros' && this.rosSessionId &&
            this.rosStatus?.ros_session && this.rosStatus?.feedback_valid &&
            this.rosStatus?.hardware_ready && this.rosStatus?.motors_enabled &&
            this.rosStatus?.control_ready && this.rosStatus?.control_lease_valid &&
            this.rosStatus?.control_allowed && this.rosStatus?.web_control_authorized &&
            !this.rosStatus?.motion_blocked);
    }

    async connectRos(domainId = null) {
        if (this.connected || this.websocket) await this.disconnect();
        this.intentionalDisconnect = false;
        // Safety options are per-session and never persist across reconnects.
        this.mirrorRosFeedback = false;
        this.clearRosFollowState(true);
        const body = domainId === null || domainId === '' ? {} : { domain_id: Number(domainId) };
        const status = await this.request('/api/ros/connect', {
            method: 'POST', body: JSON.stringify(body),
        });
        this.rosSessionId = status.session_id;
        this.rosHeartbeatFailures = 0;
        this.connectionType = 'ros';
        this.connected = true;
        this.robotConfig = await this.fetchConfig();
        this.demoMode = false;
        this.controlMode = 'position';
        this.handleRosStatus(status);
        this.startRosPolling();
        this.startRosFeedbackStream();
        if (this.onConnected) this.onConnected();
        if (this.onConfigReceived) this.onConfigReceived(this.robotConfig);
        return status;
    }

    startRosPolling() {
        this.stopRosPolling();
        const poll = async () => {
            if (!this.isRosConnected() || !this.rosSessionId) return;
            try {
                const query = encodeURIComponent(this.rosSessionId);
                this.handleRosStatus(await this.request(`/api/ros/status?session_id=${query}`));
                this.rosHeartbeatFailures = 0;
            } catch (error) {
                this.reportError(error);
            }
        };
        const heartbeat = async () => {
            if (!this.isRosConnected() || !this.rosSessionId) return;
            try {
                this.handleRosStatus(await this.request('/api/ros/heartbeat', {
                    method: 'POST', body: JSON.stringify({ session_id: this.rosSessionId }),
                }));
                this.rosHeartbeatFailures = 0;
            } catch (error) {
                this.rosHeartbeatFailures += 1;
                this.reportError(error);
                if (this.rosHeartbeatFailures >= MAX_ROS_HEARTBEAT_FAILURES) {
                    this.handleRosStatus({ state: 'error', connected: false, feedback_valid: false,
                        control_ready: false, control_allowed: false, error: error.message });
                    this.markDisconnected();
                }
            }
        };
        const guardedPoll = async () => {
            if (this.rosPollInFlight) return;
            this.rosPollInFlight = true;
            try { await poll(); } finally { this.rosPollInFlight = false; }
        };
        this.rosPollTimer = window.setInterval(guardedPoll, ROS_STATUS_POLL_MS);
        this.rosHeartbeatTimer = window.setInterval(heartbeat, 1000);
        guardedPoll();
    }

    startRosFeedbackStream() {
        this.stopRosFeedbackStream();
        if (!this.isRosConnected() || !this.rosSessionId) return;
        if (typeof window === 'undefined' || typeof WebSocket === 'undefined') return;
        const scheme = window.location.protocol === 'https:' ? 'wss' : 'ws';
        const session = encodeURIComponent(this.rosSessionId);
        const socket = new WebSocket(`${scheme}://${window.location.host}/ws/ros-feedback?session_id=${session}`);
        this.rosFeedbackSocket = socket;
        socket.onmessage = (event) => {
            try {
                const message = JSON.parse(event.data);
                if (message.type === 'ros_feedback' && message.ros) this.handleRosStatus(message.ros);
            } catch (error) {
                this.reportError(error);
            }
        };
        socket.onclose = () => {
            if (this.rosFeedbackSocket === socket) this.rosFeedbackSocket = null;
            if (this.isRosConnected() && !this.intentionalDisconnect) {
                this.rosFeedbackReconnectTimer = window.setTimeout(
                    () => this.startRosFeedbackStream(), 500,
                );
            }
        };
    }

    stopRosFeedbackStream() {
        if (this.rosFeedbackReconnectTimer) window.clearTimeout(this.rosFeedbackReconnectTimer);
        this.rosFeedbackReconnectTimer = null;
        const socket = this.rosFeedbackSocket;
        this.rosFeedbackSocket = null;
        if (socket) socket.close();
    }

    stopRosPolling() {
        if (this.rosPollTimer) window.clearInterval(this.rosPollTimer);
        if (this.rosHeartbeatTimer) window.clearInterval(this.rosHeartbeatTimer);
        this.rosPollTimer = null;
        this.rosHeartbeatTimer = null;
        this.rosHeartbeatFailures = 0;
        this.rosPollInFlight = false;
        this.stopRosFeedbackStream();
    }

    handleRosStatus(status) {
        if (!status) return;
        this.rosStatus = { ...(this.rosStatus || {}), ...status };
        if (this.rosFollowEnabled && !this.canFollowMotion()) {
            this.stopRosFollow(true).catch((error) => this.reportError(error));
        }
        const measured = this.rosStatus.measured_positions;
        const target = this.rosStatus.target_positions;
        const webGripper = value => Number.isFinite(value)
            ? Math.max(0, Math.min(WEB_GRIPPER_MAX_RADIANS,
                value / ROS_GRIPPER_TRAVEL_METERS * WEB_GRIPPER_MAX_RADIANS))
            : undefined;
        if (this.rosStatus.feedback_valid && Array.isArray(measured) && measured.length === 6) {
            const feedbackSequence = this.rosStatus.feedback_sequence;
            measured.forEach((position, index) => this.mergeMotor({
                motor_id: index + 1,
                joint_name: `joint${index + 1}`,
                position,
                target_position: Array.isArray(target) ? target[index] : position,
                velocity: 0,
                torque: 0,
                online: true,
                feedback_age_ms: this.rosStatus.feedback_age_ms || 0,
                enabled_hint: Boolean(this.rosStatus.motors_enabled),
                control_mode: 'moveit',
            }, false));
            if (Number.isFinite(this.rosStatus.gripper_measured)) {
                this.mergeMotor({ motor_id: 7, position: webGripper(this.rosStatus.gripper_measured),
                    target_position: webGripper(this.rosStatus.gripper_target ?? this.rosStatus.gripper_measured),
                    velocity: 0, torque: 0, online: true,
                    feedback_age_ms: this.rosStatus.feedback_age_ms || 0 }, false);
            }
            this.currentState = {
                ...this.currentState,
                positions: [...measured],
                measured_positions: [...measured],
                target_positions: Array.isArray(target) ? [...target] : [],
                gripper_position: webGripper(this.rosStatus.gripper_measured),
                control_mode: 'position',
                timestamp: Date.now() / 1000,
                feedback_sequence: feedbackSequence,
                feedback_age_ms: this.rosStatus.feedback_age_ms,
            };
            const isNewFeedback = feedbackSequence == null || feedbackSequence !== this.lastRosFeedbackSequence;
            if (isNewFeedback) this.lastRosFeedbackSequence = feedbackSequence;
            if (isNewFeedback && this.mirrorRosFeedback && this.onStateUpdate) {
                this.onStateUpdate(this.currentState);
            }
        }
        if (this.onRosStatus) this.onRosStatus(this.rosStatus);
    }

    setRosMirror(enabled) {
        this.mirrorRosFeedback = Boolean(enabled);
        if (this.mirrorRosFeedback) this.lastRosFeedbackSequence = null;
        if (this.rosStatus) this.handleRosStatus(this.rosStatus);
    }

    isRosMirrorEnabled() { return this.isRosConnected() && this.mirrorRosFeedback; }

    async enableRos() {
        if (!this.isRosConnected() || !this.rosSessionId) {
            throw new Error(this.t('rosNotConnected', 'ROS is not connected'));
        }
        const status = await this.request('/api/ros/enable', {
            method: 'POST', body: JSON.stringify({
                session_id: this.rosSessionId, safety_confirmed: true,
            }),
        });
        this.handleRosStatus(status);
        return status;
    }

    async disableRos() {
        if (!this.isRosConnected() || !this.rosSessionId) return;
        const status = await this.request('/api/ros/disable', {
            method: 'POST', body: JSON.stringify({ session_id: this.rosSessionId }),
        });
        this.handleRosStatus(status);
        return status;
    }

    async setRosControlAllowed(allowed) {
        if (!this.isRosConnected() || !this.rosSessionId) {
            throw new Error(this.t('rosNotConnected', 'ROS is not connected'));
        }
        const status = await this.request('/api/ros/control', {
            method: 'POST', body: JSON.stringify({
                session_id: this.rosSessionId, allowed, safety_confirmed: allowed,
            }),
        });
        this.handleRosStatus(status);
        return status;
    }

    async stopRos() {
        if (!this.isRosConnected() || !this.rosSessionId) return;
        const status = await this.request('/api/ros/stop', {
            method: 'POST', body: JSON.stringify({ session_id: this.rosSessionId }),
        });
        this.handleRosStatus(status);
        return status;
    }

    async setRosFollowEnabled(enabled) {
        if (enabled && !this.canFollowMotion()) {
            throw new Error(this.t('rosControlNotReadyOrAllowed', 'ROS control is not ready or authorized'));
        }
        if (enabled) {
            this.rosFollowEnabled = true;
            return this.rosStatus;
        }
        return this.stopRosFollow(true);
    }

    clearRosFollowState(disableMode = false) {
        if (this.rosFollowTimer) globalThis.clearTimeout(this.rosFollowTimer);
        this.rosFollowTimer = null;
        this.rosFollowLatest = null;
        if (disableMode) this.rosFollowEnabled = false;
    }

    queueRosFollow(positions, velocity = 1.0) {
        if (!this.rosFollowEnabled || !this.canFollowMotion()) return false;
        const target = positions?.map(Number);
        if (target?.length !== 6 || !target.every(Number.isFinite)) return false;
        const desiredVelocity = Number(velocity) || 1.0;
        const speed = Math.max(0.01, Math.min(1, desiredVelocity / 3.0));
        this.rosFollowLatest = {
            positions: target,
            velocity_scaling: speed,
        };
        this.scheduleRosFollow();
        return true;
    }

    scheduleRosFollow() {
        if (this.rosFollowTimer || this.rosFollowInFlight || !this.rosFollowLatest) return;
        const delay = Math.max(0, ROS_FOLLOW_INTERVAL_MS - (Date.now() - this.rosFollowLastSend));
        this.rosFollowTimer = globalThis.setTimeout(() => {
            this.rosFollowTimer = null;
            this.flushRosFollow();
        }, delay);
    }

    async flushRosFollow() {
        if (this.rosFollowInFlight || !this.rosFollowLatest ||
            !this.rosFollowEnabled || !this.canFollowMotion()) return;
        const target = this.rosFollowLatest;
        this.rosFollowLatest = null;
        this.rosFollowInFlight = true;
        this.rosFollowLastSend = Date.now();
        try {
            const status = await this.request('/api/ros/follow', {
                method: 'POST', body: JSON.stringify({
                    session_id: this.rosSessionId, ...target,
                }),
            });
            this.handleRosStatus(status);
        } catch (error) {
            this.clearRosFollowState(true);
            this.reportError(error);
        } finally {
            this.rosFollowInFlight = false;
            this.scheduleRosFollow();
        }
    }

    async stopRosFollow(disableMode = false) {
        const shouldNotify = this.isRosConnected() && this.rosSessionId &&
            (this.rosFollowEnabled || this.rosStatus?.follow_active ||
                this.rosFollowInFlight);
        this.clearRosFollowState(disableMode);
        if (!shouldNotify) return this.rosStatus;
        const status = await this.request('/api/ros/follow/stop', {
            method: 'POST', body: JSON.stringify({ session_id: this.rosSessionId }),
        });
        this.handleRosStatus(status);
        return status;
    }

    async disconnectRos(userInitiated = true, returnHome = false, confirmed = false) {
        const sessionId = this.rosSessionId;
        this.intentionalDisconnect = userInitiated;
        if (sessionId) {
            await this.request('/api/ros/disconnect', {
                method: 'POST',
                body: JSON.stringify({
                    session_id: sessionId,
                    user_initiated: userInitiated,
                    return_home: Boolean(returnHome),
                    confirmed: Boolean(confirmed),
                }),
            });
        }
        // A confirmed safe-home request can run much longer than the backend's
        // browser lease. Keep status polling and heartbeats alive until the
        // server confirms that homing, feedback verification, disable, and
        // disconnect have all completed. If the request fails, retaining the
        // timers also keeps the still-live ROS session inspectable/retryable.
        this.rosSessionId = null;
        this.rosStatus = null;
        // markDisconnected stops polling after the server-side transition has
        // completed successfully.
        this.markDisconnected();
    }

    releaseRosOnPageExit() {
        if (!this.isRosConnected() || !this.rosSessionId || !navigator.sendBeacon) return;
        const payload = new Blob([JSON.stringify({
            session_id: this.rosSessionId, user_initiated: false,
            return_home: false, confirmed: false,
        })], { type: 'application/json' });
        navigator.sendBeacon('/api/ros/disconnect', payload);
    }

    moveJoint(jointIndex, position) {
        if (!this.connected) return;
        const now = Date.now();
        if (now - this.lastCommandTime < this.commandInterval) return;
        this.lastCommandTime = now;
        this.socket.emit('move_joint', { joint: jointIndex, position });
    }

    moveJoints(jointPositions, velocity = null, gripper = null) {
        if (!this.connected) return;
        if (this.connectionType === 'ros') {
            return this.moveRosJoints(jointPositions, velocity, gripper);
        }
        const data = { joint_positions: jointPositions };
        if (velocity !== null) data.velocity = velocity;
        if (gripper !== null) data.gripper = gripper;
        return this.socket.emit('move_all', data, { propagate: true });
    }

    async moveCartesianJointPath(points, velocity = 0.3, intervalMs = 50) {
        if (!this.connected || this.connectionType !== 'witd') {
            throw new Error(this.t('directConnectionRequired', '该 TCP 直线执行需要普通 WITD 连接'));
        }
        if (!this.canSendMotion()) throw new Error('请先点击“使能并保持”并等待完整实测反馈');
        if (!this.supports('arm_path')) throw new Error('当前 witd 缺少 ARM_PATH，请更新 HT Runtime');
        const path = points?.map(point => point?.slice(0, 6).map(Number));
        if (!Array.isArray(path) || path.length < 2 ||
            path.some(point => point?.length !== 6 || !point.every(Number.isFinite))) {
            throw new Error('TCP 关节轨迹无效');
        }
        return this.request('/api/arm/path', {
            method: 'POST',
            body: JSON.stringify({
                mode: 'pos_vel', points: path,
                velocity_limit: Math.max(0.03, Math.min(3.0, Number(velocity) || 0.3)),
                interval_s: Math.max(0.02, Math.min(0.2, Number(intervalMs) / 1000 || 0.05)),
                safety_confirmed: true,
            }),
        });
    }

    async moveRosJoints(jointPositions, velocity, gripper) {
        const armTargets = Object.entries(jointPositions || {});
        const measured = this.rosStatus?.measured_positions;
        if (armTargets.length > 0 && (!Array.isArray(measured) || measured.length !== 6)) {
            throw new Error(this.t('rosFeedbackIncomplete', 'Complete joint1-joint6 feedback is unavailable'));
        }
        // A gripper-only edit must not create an unnecessary J1-J6 trajectory.
        // The backend accepts positions=null and still applies the same ROS,
        // feedback, enable, authorization and motion-conflict gates.
        const positions = armTargets.length > 0 ? [...measured] : null;
        for (const [indexText, position] of armTargets) {
            const index = Number(indexText);
            if (!Number.isInteger(index) || index < 0 || index >= 6 || !Number.isFinite(Number(position))) {
                throw new Error(this.t('rosTargetInvalid', 'The ROS joint target is invalid'));
            }
            positions[index] = Number(position);
        }
        const maxVelocity = Number(velocity) || 1.0;
        // The UI expresses an absolute desired ceiling in rad/s. MoveIt uses
        // a normalized scale, where the new 3 rad/s UI ceiling maps to 1.0;
        // individual URDF/MoveIt joint limits remain authoritative.
        const velocityScaling = Math.max(0.01, Math.min(1, maxVelocity / 3.0));
        const gripperPosition = gripper === null ? null
            : Math.max(0, Math.min(ROS_GRIPPER_TRAVEL_METERS,
                Number(gripper) / WEB_GRIPPER_MAX_RADIANS * ROS_GRIPPER_TRAVEL_METERS));
        return this.sendRosMotion(positions, gripperPosition, velocityScaling);
    }

    homeRos() {
        return this.sendRosMotion(Array(6).fill(0), null, 0.1);
    }

    setRosGripper(open) {
        return this.sendRosMotion(null, open ? ROS_GRIPPER_TRAVEL_METERS : 0, 0.1);
    }

    async sendRosMotion(positions, gripperPosition, velocityScaling) {
        if (!this.isRosConnected() || !this.canSendMotion()) {
            throw new Error(this.t('rosControlNotReadyOrAllowed', 'ROS control is not ready or authorized'));
        }
        const status = await this.request('/api/ros/move', {
            method: 'POST',
            body: JSON.stringify({
                session_id: this.rosSessionId, positions,
                gripper_position: gripperPosition, velocity_scaling: velocityScaling,
            }),
        });
        this.handleRosStatus(status);
        return status;
    }

    moveAll(positions, velocity = null, gripper = null) {
        if (!this.connected) return;
        const data = {};
        if (positions !== null) data.positions = positions;
        if (velocity !== null) data.velocity = velocity;
        if (gripper !== null) data.gripper = gripper;
        this.socket.emit('move_all', data);
    }

    resetAll() { this.socket?.emit('reset_all'); }
    setImpedanceTarget() { this.reportError(new Error('WIT_RPC/1 暂未开放阻抗控制')); }
    setImpedanceTargetAll() { this.reportError(new Error('WIT_RPC/1 暂未开放阻抗控制')); }
    setImpedanceParams() { this.reportError(new Error('WIT_RPC/1 暂未开放阻抗控制')); }
    sendKeyDown() {}
    sendKeyUp() {}

    setMode(mode) {
        if (mode !== 'position') {
            this.reportError(new Error('当前 Web runtime 只开放 Position 模式'));
            if (this.onModeChanged) this.onModeChanged('position');
            return;
        }
        this.controlMode = 'position';
        if (this.onModeChanged) this.onModeChanged('position');
    }

    sendCommand(action) {
        if (action === 'home') this.resetAll();
        else if (action === 'print_pose') console.info('[Panthera pose]', this.currentState.positions);
        else this.reportError(new Error(`当前 runtime 不支持命令：${action}`));
    }

    setDirectMotorMode(mode) {
        if (mode !== 'pos_vel') throw new Error('Web 普通连接仅支持 POS_VEL');
        if (this.connectionType === 'witd' && [...this.motors.values()].some(motor => motor.enabled_hint)) {
            throw new Error('切换控制模式前请先点击“全部失能”');
        }
        this.directMotorMode = mode;
    }

    async enableHold(velocity = 0.2, mode = this.directMotorMode) {
        this.setDirectMotorMode('pos_vel');
        const result = await this.request('/api/arm/hold', {
            method: 'POST',
            body: JSON.stringify({ mode: 'pos_vel', velocity_limit: velocity, safety_confirmed: true }),
        });
        (result.motors || []).forEach((motor) => this.mergeMotor(motor, false));
        this.publishState();
        return result;
    }

    async releaseArm() {
        const result = await this.request('/api/arm/release', { method: 'POST', body: '{}' });
        (result.motors || []).forEach((motor) => this.mergeMotor(motor, false));
        this.publishState();
        return result;
    }

    async setAllMotorZeros() {
        if (this.connectionType !== 'witd' || !this.isConnected()) {
            throw new Error(this.t('directConnectionRequired', 'Setting motor zero requires a direct WITD connection'));
        }
        if ([...this.motors.values()].some(motor => motor.enabled_hint)) {
            throw new Error(this.t('setMotorZeroDisableFirst', 'Disable all motors before setting motor zero'));
        }
        if (!this.supports('zero_all')) throw new Error('当前 witd 未提供 ZERO_ALL，无法批量设零');
        const result = await this.request('/api/arm/set-zero', {
            method: 'POST', body: JSON.stringify({ safety_confirmed: true }),
        });
        (result.motors || []).forEach((motor) => this.mergeMotor(motor, false));
        this.publishState();
        return result;
    }

    async returnHome(velocity = 0.2) {
        if (this.connectionType === 'ros') return this.homeRos();
        if (this.connectionType !== 'witd' || !this.isConnected()) {
            throw new Error(this.t('directConnectionRequired', 'This operation requires a direct WITD connection'));
        }
        if (!this.canSendMotion()) {
            throw new Error(this.t('enableBeforeHome', 'Enable and hold the arm before returning home'));
        }
        const result = await this.request('/api/arm/exit', {
            method: 'POST',
            body: JSON.stringify({
                policy: 'home', velocity_limit: Number(velocity) || 0.2,
                safety_confirmed: true,
            }),
        });
        (result.motors || []).forEach((motor) => this.mergeMotor(motor, false));
        this.publishState();
        return result;
    }

    async moveMotor(motorId, position, velocity) {
        const motor = this.motors.get(motorId);
        if (!motor?.enabled_hint) throw new Error('请先点击“使能并保持”再发送位置');
        const mode = 'pos_vel';
        if (motor.control_mode !== mode) {
            throw new Error(`当前电机为 ${motor.control_mode || '未知'} 模式；请先全部失能，再以 ${mode.toUpperCase()} 使能`);
        }
        const result = await this.request(`/api/motors/${motorId}/move`, {
            method: 'POST',
            body: JSON.stringify({
                mode, position, velocity_limit: velocity || 0.2,
                velocity: 0, kp: 0, kd: 0, torque: 0, safety_confirmed: true,
            }),
        });
        if (result.motor) this.mergeMotor(result.motor);
    }

    async moveSelected(data) {
        const velocity = Number(data.velocity) || 0.2;
        const selected = {};
        if (Array.isArray(data.positions)) {
            data.positions.slice(0, 6).forEach((position, index) => { selected[index] = position; });
        }
        Object.assign(selected, data.joint_positions || {});
        const armEntries = [];
        for (const [indexText, position] of Object.entries(selected)) {
            const index = Number(indexText);
            if (Number.isInteger(index) && index >= 0 && index < 6) {
                armEntries.push([index, Number(position)]);
            }
        }
        if (armEntries.length) {
            if (!this.canSendMotion()) throw new Error('请先点击“使能并保持”并等待 J1～J6 完整反馈');
            const measured = [1, 2, 3, 4, 5, 6].map((id) =>
                Number(this.motors.get(id)?.position));
            if (!Array.isArray(measured) || measured.length < 6 ||
                !measured.slice(0, 6).every(Number.isFinite)) {
                throw new Error('缺少完整 J1～J6 实测反馈，不能生成连续整臂目标');
            }
            // Every command starts from the latest measured arm state and is
            // delivered as one J1..J6 request.  Unedited joints keep their
            // measured values instead of receiving six independent HTTP/RPC
            // commands at different times.
            const positions = measured.slice(0, 6);
            for (const [index, position] of armEntries) positions[index] = position;
            const mode = 'pos_vel';
            const productVelocityLimits = (this.robotConfig?.joints || [])
                .filter(joint => joint.kind !== 'gripper')
                .map(joint => Number(joint.velocity_max))
                .filter(limit => Number.isFinite(limit) && limit > 0);
            const productVelocityMaximum = productVelocityLimits.length > 0
                ? Math.min(...productVelocityLimits) : 1.0;
            const payload = {
                mode, positions,
                velocity_limit: Math.max(
                    0.01, Math.min(productVelocityMaximum, velocity)
                ),
                safety_confirmed: true,
            };
            await this.request('/api/arm/move', {
                method: 'POST', body: JSON.stringify(payload),
            });
        }
        if (data.gripper != null) await this.moveMotor(7, Number(data.gripper), velocity);
        return { ok: true };
    }

    async handleUiCommand(event, data = {}) {
        switch (event) {
            case 'move_joint':
                return this.moveSelected({
                    joint_positions: { [Number(data.joint)]: Number(data.position) },
                    velocity: 0.2,
                });
            case 'move_all':
                return this.moveSelected(data);
            case 'reset_all':
            case 'home':
                return this.moveSelected({ positions: [0, 0, 0, 0, 0, 0], velocity: 0.2 });
            case 'stop': {
                const ids = [...this.motors.values()].filter((m) => m.enabled_hint).map((m) => m.motor_id);
                if (!ids.length) return;
                return this.request('/api/batch/command', {
                    method: 'POST',
                    body: JSON.stringify({ motor_ids: ids, action: 'stop', velocity_limit: 0.2, safety_confirmed: true }),
                });
            }
            case 'set_zero': {
                const ids = [...this.motors.keys()];
                return this.request('/api/batch/command', {
                    method: 'POST',
                    body: JSON.stringify({ motor_ids: ids, action: 'zero', safety_confirmed: false }),
                });
            }
            case 'set_mode':
                return this.setMode(data.mode);
            case 'key_down':
            case 'key_up':
                return;
            case 'command':
                return this.sendCommand(data.action);
            default:
                throw new Error(`未适配的官方 Host 事件：${event}`);
        }
    }
}

export const robotConnection = new RobotConnection();
