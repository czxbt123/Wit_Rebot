import { i18n } from '../utils/i18n.js';

const STORAGE_KEY = 'wit-teaching-waypoints-v1';
const ACTIVE_STATES = new Set(['starting', 'running', 'stopping']);
const DIRECT_TARGET_TOLERANCE_RAD = 0.03;
const DIRECT_SETTLED_TOLERANCE_RAD = 0.06;
const DIRECT_STABLE_DELTA_RAD = 0.0025;
const DIRECT_SETTLED_SAMPLES = 5;
const DIRECT_STREAM_INTERVAL_MS = 50;
const DIRECT_MIN_TIMEOUT_MS = 12000;
const DIRECT_MAX_TIMEOUT_MS = 120000;

export function directPlaybackTimeoutMs(start, target, velocity) {
    const from = Array.isArray(start) ? start : [];
    const to = Array.isArray(target) ? target : [];
    const maxDistance = to.reduce((largest, value, index) => {
        const initial = Number(from[index]);
        return Number.isFinite(initial) && Number.isFinite(value)
            ? Math.max(largest, Math.abs(value - initial)) : largest;
    }, 0);
    const speed = Math.max(0.05, Number(velocity) || 0.2);
    // POS_VEL commands may accelerate, settle and converge under load. Allow
    // 80% timing margin plus three seconds instead of imposing a fixed 12 s.
    const estimated = maxDistance / speed * 1000 * 1.8 + 3000;
    return Math.min(DIRECT_MAX_TIMEOUT_MS,
        Math.max(DIRECT_MIN_TIMEOUT_MS, Math.ceil(estimated)));
}

export function directTargetReached(actual, target) {
    return Array.isArray(actual) && actual.length >= 6 &&
        Array.isArray(target) && target.length === 6 &&
        target.every((value, index) =>
            Number.isFinite(actual[index]) &&
            Math.abs(actual[index] - value) <= DIRECT_TARGET_TOLERANCE_RAD);
}

export function directTargetMetrics(actual, target, velocities = []) {
    if (!Array.isArray(actual) || actual.length < 6 ||
        !Array.isArray(target) || target.length !== 6) return null;
    const errors = target.map((value, index) => Math.abs(Number(actual[index]) - Number(value)));
    if (!errors.every(Number.isFinite)) return null;
    const worstError = Math.max(...errors);
    const worstJoint = errors.indexOf(worstError) + 1;
    const speeds = Array.isArray(velocities)
        ? velocities.slice(0, 6).map(value => Math.abs(Number(value))) : [];
    return {
        worstError,
        worstJoint,
        maxSpeed: speeds.length === 6 && speeds.every(Number.isFinite)
            ? Math.max(...speeds) : Number.POSITIVE_INFINITY,
    };
}

export function directPositionDelta(previous, actual) {
    if (!Array.isArray(previous) || previous.length < 6 ||
        !Array.isArray(actual) || actual.length < 6) return Number.POSITIVE_INFINITY;
    const deltas = actual.slice(0, 6).map((value, index) =>
        Math.abs(Number(value) - Number(previous[index])));
    return deltas.every(Number.isFinite) ? Math.max(...deltas) : Number.POSITIVE_INFINITY;
}

export function minimumJerkProgress(value) {
    const u = Math.max(0, Math.min(1, Number(value) || 0));
    return 10 * u ** 3 - 15 * u ** 4 + 6 * u ** 5;
}

function validPoint(point) {
    return Array.isArray(point?.positions) && point.positions.length === 6 &&
        point.positions.every(Number.isFinite);
}

export class TeachingUI {
    constructor(connection, panels, targetProvider = null, sdkUI = null) {
        this.connection = connection;
        this.panels = panels;
        this.targetProvider = targetProvider;
        this.sdkUI = sdkUI;
        this.points = this.load();
        this.status = { state: 'idle', active: false };
        this.pending = false;
        this.directPlaybackToken = 0;

        this.panel = document.getElementById('floating-teaching-panel');
        this.toggle = document.getElementById('toggle-teaching');
        this.recordButton = document.getElementById('teaching-record');
        this.clearButton = document.getElementById('teaching-clear');
        this.playButton = document.getElementById('teaching-play');
        this.stopButton = document.getElementById('teaching-stop');
        this.speed = document.getElementById('teaching-speed');
        this.repeats = document.getElementById('teaching-repeats');
        this.list = document.getElementById('teaching-waypoints');
        this.empty = document.getElementById('teaching-empty');
        this.message = document.getElementById('teaching-status');
        this.progress = document.getElementById('teaching-progress');
        this.count = document.getElementById('teaching-count');
        this.gravityToggleButton = document.getElementById('teaching-gravity-toggle');

        this.toggle.addEventListener('click', () => {
            const open = this.panels.togglePanel(this.panel.id, 'flex', {
                anchorEl: this.toggle, align: 'left',
            });
            this.toggle.classList.toggle('active', open);
            this.toggle.setAttribute('aria-expanded', String(open));
            if (open) this.refreshStatus();
        });
        this.panel.querySelector('.panel-close-btn').addEventListener('click', () => {
            this.panels.hidePanel(this.panel.id);
            this.toggle.classList.remove('active');
            this.toggle.setAttribute('aria-expanded', 'false');
        });
        this.recordButton.addEventListener('click', () => this.record());
        this.clearButton.addEventListener('click', () => {
            this.points = [];
            this.save();
            this.render();
        });
        this.playButton.addEventListener('click', () => this.start());
        this.stopButton.addEventListener('click', () => this.stop());
        this.gravityToggleButton?.addEventListener('click', async () => {
            try {
                if (this.sdkUI?.active) await this.sdkUI.stopGravity();
                else await this.sdkUI?.startGravity('damped');
            } catch (error) {
                this.showError(error.message);
            }
            this.renderControls();
        });
        this.render();
    }

    load() {
        try {
            const value = JSON.parse(localStorage.getItem(STORAGE_KEY));
            return Array.isArray(value) ? value.filter(validPoint).slice(0, 100) : [];
        } catch {
            return [];
        }
    }

    save() {
        localStorage.setItem(STORAGE_KEY, JSON.stringify(this.points));
    }

    updateConnection() {
        if (!this.connection.isConnected() && this.status.active) {
            clearTimeout(this.pollTimer);
            this.status = { ...this.status, state: 'stopped', active: false };
        }
        this.renderControls();
    }

    record() {
        const source = this.sdkUI?.active ? 'measured' : 'target';
        const state = this.connection.getState();
        const positions = source === 'target'
            ? this.targetProvider?.()
            : this.connection.isRosConnected()
                ? this.connection.rosStatus?.measured_positions
                : state?.positions;
        const sourceReady = source === 'target' || this.connection.isConnected();
        if (!sourceReady || !Array.isArray(positions) ||
            positions.length !== 6 || !positions.every(Number.isFinite)) {
            this.showError(i18n.t(source === 'target' ? 'teachingTargetRequired' : 'teachingFeedbackRequired'));
            return;
        }
        if (this.points.length >= 100) {
            this.showError(i18n.t('teachingPointLimit'));
            return;
        }
        this.points.push({ positions: [...positions], source, recordedAt: new Date().toISOString() });
        this.save();
        this.render();
    }

    remove(index) {
        if (this.status.active) return;
        this.points.splice(index, 1);
        this.save();
        this.render();
    }

    async moveTo(index) {
        if (this.status.active || !this.connection.isConnected()) return;
        const point = this.points[index];
        if (!point) return;
        this.pending = true;
        this.renderControls();
        try {
            const startPositions = this.connection.getState()?.positions;
            const velocity = Math.max(0.05, Math.min(3, this.speed.valueAsNumber || 0.2));
            if (!this.connection.isRosConnected()) {
                const token = ++this.directPlaybackToken;
                await this.streamDirectTarget(point.positions, token, velocity, startPositions);
                await this.waitForDirectTarget(point.positions, token, velocity, startPositions);
            } else {
                const targets = Object.fromEntries(
                    point.positions.map((value, joint) => [joint, value]));
                await this.connection.moveJoints(targets, velocity, null);
            }
            this.error = '';
        } catch (error) {
            this.showError(error.message);
        } finally {
            this.pending = false;
            this.renderControls();
        }
    }

    async start() {
        if (!this.connection.isConnected() || !this.points.length) return;
        if (this.sdkUI?.active) {
            this.showError(i18n.t('teachingStopGravityBeforePlayback'));
            return;
        }
        if (!this.connection.isRosConnected()) return this.startDirect();
        this.pending = true;
        this.renderControls();
        try {
            this.status = await this.connection.request('/api/teaching/playback', {
                method: 'POST',
                body: JSON.stringify({
                    session_id: this.connection.rosSessionId,
                    points: this.points.map(point => point.positions),
                    repeats: this.repeats.valueAsNumber,
                    velocity_scaling: this.speed.valueAsNumber,
                }),
            });
            this.error = '';
            this.schedulePoll();
        } catch (error) {
            this.showError(error.message);
        } finally {
            this.pending = false;
            this.renderControls();
        }
    }

    async stop() {
        if (!this.connection.isConnected()) return;
        if (!this.connection.isRosConnected()) {
            this.directPlaybackToken += 1;
            this.status = { state: 'stopping', active: true };
            this.renderControls();
            try {
                // Cancelling the browser loop alone does not interrupt the
                // POS_VEL target already latched by witd. Hold the latest
                // measured pose so Stop also stops the real arm.
                await this.connection.enableHold(
                    Math.max(0.05, Math.min(3, this.speed.valueAsNumber || 0.2)),
                );
                this.error = '';
                this.status = { state: 'stopped', active: false };
            } catch (error) {
                this.status = { state: 'failed', active: false, error: error.message };
                this.showError(error.message);
            }
            this.renderControls();
            return;
        }
        this.pending = true;
        this.renderControls();
        try {
            this.status = await this.connection.request('/api/teaching/playback/stop', {
                method: 'POST',
                body: JSON.stringify({ session_id: this.connection.rosSessionId }),
            });
            this.error = '';
        } catch (error) {
            this.showError(error.message);
        } finally {
            this.pending = false;
            this.renderControls();
        }
    }

    schedulePoll() {
        clearTimeout(this.pollTimer);
        if (!this.status.active) return;
        this.pollTimer = setTimeout(() => this.refreshStatus(), 150);
    }

    async startDirect() {
        if (!this.connection.canSendMotion()) {
            this.showError(i18n.t('teachingEnableBeforePlayback'));
            return;
        }
        const token = ++this.directPlaybackToken;
        const repeats = Math.max(1, Math.floor(this.repeats.valueAsNumber || 1));
        const velocity = Math.max(0.05, Math.min(3, this.speed.valueAsNumber || 0.2));
        this.pending = true;
        this.status = { state: 'starting', active: true, repeat: 1, repeats, point: 0, points: this.points.length };
        this.renderControls();
        try {
            for (let repeat = 1; repeat <= repeats && token === this.directPlaybackToken; repeat++) {
                for (let index = 0; index < this.points.length && token === this.directPlaybackToken; index++) {
                    this.status = { state: 'running', active: true, repeat, repeats,
                        point: index + 1, points: this.points.length };
                    this.renderControls();
                    const startPositions = this.connection.getState()?.positions;
                    await this.streamDirectTarget(
                        this.points[index].positions, token, velocity, startPositions,
                    );
                    await this.waitForDirectTarget(
                        this.points[index].positions, token, velocity, startPositions,
                    );
                }
            }
            if (token === this.directPlaybackToken) this.status = {
                state: 'completed', active: false, repeat: repeats, repeats,
                point: this.points.length, points: this.points.length,
            };
        } catch (error) {
            if (token === this.directPlaybackToken) {
                this.status = { state: 'failed', active: false, error: error.message };
                this.showError(error.message);
            }
        } finally {
            this.pending = false;
            this.renderControls();
        }
    }

    async streamDirectTarget(target, token, velocity, startPositions = null) {
        const start = Array.isArray(startPositions) ? startPositions.slice(0, 6) : [];
        if (start.length !== 6 || !start.every(Number.isFinite) ||
            !Array.isArray(target) || target.length !== 6 || !target.every(Number.isFinite)) {
            throw new Error(i18n.t('teachingFeedbackRequired'));
        }
        const maximumDistance = target.reduce((largest, value, index) =>
            Math.max(largest, Math.abs(value - start[index])), 0);
        const durationMs = Math.max(250, maximumDistance / Math.max(0.05, velocity) * 1000);
        const steps = Math.max(1, Math.ceil(durationMs / DIRECT_STREAM_INTERVAL_MS));
        const send = positions => this.connection.moveJoints(
            Object.fromEntries(positions.map((value, joint) => [joint, value])),
            velocity,
            null,
        );

        // Anchor every new segment at fresh encoder feedback. This is the
        // handoff expected by StreamedPosVelController; subsequent minimum-
        // jerk samples stay below its discontinuity gate.
        await send(start);
        for (let step = 1; step <= steps; step++) {
            if (token !== this.directPlaybackToken) throw new Error(i18n.t('teachingStopped'));
            await new Promise(resolve => setTimeout(resolve, DIRECT_STREAM_INTERVAL_MS));
            const blend = minimumJerkProgress(step / steps);
            await send(start.map((value, joint) =>
                value + (target[joint] - value) * blend));
        }
    }

    async waitForDirectTarget(target, token, velocity, startPositions) {
        const timeoutMs = directPlaybackTimeoutMs(startPositions, target, velocity);
        const started = performance.now();
        let settledSamples = 0;
        let lastMetrics = null;
        let previousActual = null;
        while (token === this.directPlaybackToken && performance.now() - started < timeoutMs) {
            const state = this.connection.getState();
            const actual = state?.positions;
            if (directTargetReached(actual, target)) return;
            lastMetrics = directTargetMetrics(actual, target, state?.velocities);
            const positionDelta = directPositionDelta(previousActual, actual);
            // Encoder velocity contains small spikes even after the arm has
            // visibly stopped. Compare consecutive measured positions instead:
            // five stable 100 ms samples mean the endpoint has settled.
            if (lastMetrics &&
                lastMetrics.worstError <= DIRECT_SETTLED_TOLERANCE_RAD &&
                positionDelta <= DIRECT_STABLE_DELTA_RAD) {
                settledSamples += 1;
                if (settledSamples >= DIRECT_SETTLED_SAMPLES) return;
            } else {
                settledSamples = 0;
            }
            previousActual = Array.isArray(actual) ? actual.slice(0, 6) : null;
            await new Promise(resolve => setTimeout(resolve, 100));
            // Keep feeding the final nominal target so the runtime's
            // continuous load/endpoint trim can converge instead of receiving
            // only one terminal sample.
            if (token === this.directPlaybackToken) {
                const targets = Object.fromEntries(
                    target.map((value, joint) => [joint, value]));
                await this.connection.moveJoints(targets, velocity, null);
            }
        }
        if (token !== this.directPlaybackToken) throw new Error(i18n.t('teachingStopped'));
        const detail = lastMetrics
            ? `；J${lastMetrics.worstJoint} 误差 ${lastMetrics.worstError.toFixed(4)} rad`
            : '；未收到完整反馈';
        throw new Error(`示教点在 ${Math.ceil(timeoutMs / 1000)} 秒内未到位${detail}`);
    }

    async refreshStatus() {
        if (!this.connection.rosSessionId || this.refreshing) return;
        this.refreshing = true;
        try {
            const session = encodeURIComponent(this.connection.rosSessionId);
            this.status = await this.connection.request(`/api/teaching/playback?session_id=${session}`, {
                cache: 'no-store',
            });
            this.error = '';
        } catch (error) {
            this.error = error.message;
        } finally {
            this.refreshing = false;
            this.renderControls();
            this.schedulePoll();
        }
    }

    showError(message) {
        this.error = message;
        this.renderControls();
    }

    render() {
        this.list.replaceChildren();
        this.points.forEach((point, index) => {
            const item = document.createElement('li');
            const title = document.createElement('strong');
            title.textContent = i18n.format('teachingPointName', { index: index + 1 });
            const values = document.createElement('span');
            const source = point.source === 'measured'
                ? i18n.t('teachingSourceMeasured') : i18n.t('teachingSourceTarget');
            values.textContent = `${source} · ` + point.positions
                .map((value, joint) => `J${joint + 1} ${(value * 180 / Math.PI).toFixed(1)}°`)
                .join(' · ');
            const remove = document.createElement('button');
            remove.type = 'button';
            remove.className = 'teaching-remove';
            remove.textContent = '×';
            remove.title = i18n.t('teachingDeletePoint');
            remove.addEventListener('click', () => this.remove(index));
            const move = document.createElement('button');
            move.type = 'button';
            move.className = 'control-button teaching-move';
            move.textContent = i18n.format('teachingMoveToPoint', { index: index + 1 });
            move.addEventListener('click', () => this.moveTo(index));
            item.append(title, values, move, remove);
            this.list.append(item);
        });
        if (this.count) this.count.textContent = `${this.points.length}/100`;
        this.empty.hidden = this.points.length > 0;
        this.list.hidden = this.points.length === 0;
        this.renderControls();
    }

    renderControls() {
        const ros = this.connection.rosStatus || {};
        const connected = this.connection.isConnected();
        const directPositions = this.connection.getState()?.positions;
        const feedback = this.connection.isRosConnected()
            ? connected && ros.feedback_valid && Array.isArray(ros.measured_positions) && ros.measured_positions.length === 6
            : connected && Array.isArray(directPositions) && directPositions.length === 6 && directPositions.every(Number.isFinite);
        const ready = this.connection.isRosConnected()
            ? feedback && ros.control_ready && ros.control_allowed && ros.motors_enabled && ros.control_lease_valid
            // Keep the button actionable so clicking it can explain a missing
            // enable/hold state instead of appearing to do nothing.
            : feedback;
        const active = Boolean(this.status.active || ACTIVE_STATES.has(this.status.state));
        const target = this.targetProvider?.();
        const recordingTarget = !this.sdkUI?.active;
        const recordReady = recordingTarget
            ? Array.isArray(target) && target.length === 6 && target.every(Number.isFinite)
            : feedback;
        this.recordButton.disabled = this.pending || active || !recordReady || this.points.length >= 100;
        this.clearButton.disabled = this.pending || active || !this.points.length;
        this.playButton.disabled = this.pending || active || !ready || !this.points.length;
        // Direct playback remains pending while waiting for every waypoint;
        // the Stop button must stay usable throughout that interval.
        this.stopButton.disabled = !active || this.status.state === 'stopping';
        this.speed.disabled = this.repeats.disabled = this.pending || active;
        const gravityActive = Boolean(this.sdkUI?.active);
        if (this.gravityToggleButton) {
            this.gravityToggleButton.disabled = this.pending || !connected;
            this.gravityToggleButton.classList.toggle('danger', gravityActive);
            this.gravityToggleButton.textContent = i18n.t(gravityActive ? 'teachingGravityStop' : 'teachingGravityStart');
        }
        for (const button of this.list.querySelectorAll('.teaching-remove, .teaching-move')) {
            button.disabled = active || this.pending;
        }

        const { state = 'idle', repeat = 0, repeats = 0, point = 0, points = 0 } = this.status;
        const messages = {
            idle: 'teachingIdle', starting: 'teachingStarting', running: 'teachingRunning',
            stopping: 'teachingStopping', stopped: 'teachingStopped',
            completed: 'teachingCompleted', failed: 'teachingFailed',
        };
        this.message.textContent = this.error || i18n.format(messages[state] || 'teachingIdle', {
            repeat, repeats, point, points, error: this.status.error || '',
        });
        this.message.dataset.tone = this.error || state === 'failed' ? 'error'
            : state === 'completed' ? 'success' : '';
        const total = repeats * points;
        this.progress.hidden = total === 0 || !['running', 'starting', 'completed'].includes(state);
        this.progress.max = Math.max(1, total);
        this.progress.value = state === 'completed' ? total : Math.max(0, (repeat - 1) * points + point - 1);
    }
}
