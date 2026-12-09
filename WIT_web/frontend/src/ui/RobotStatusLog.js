import { i18n } from '../utils/i18n.js';

const MOTOR_IDS = [1, 2, 3, 4, 5, 6, 7];
const MAX_ENTRIES = 200;

export class RobotStatusLog {
    constructor(panelManager) {
        this.panelManager = panelManager;
        this.entries = [];
        this.nextSample = 0;
        this.recording = true;
        this.fileRecording = false;
        this.lastCsv = null;
        this.lastPng = null;
        this.angleUnit = 'rad';
        this.panel = document.getElementById('robot-log-panel');
        this.button = document.getElementById('toggle-robot-log');
        this.output = document.getElementById('robot-log-content');
        this.recordingButton = document.getElementById('toggle-robot-log-recording');
        this.plotButton = document.getElementById('plot-robot-log-recording');
        this.fileStatus = document.getElementById('robot-log-file-status');
        this.csvLink = document.getElementById('robot-log-csv-link');
        this.pngLink = document.getElementById('robot-log-png-link');
        this.recordingButton.addEventListener('click', () => this.toggleFileRecording());
        this.plotButton.addEventListener('click', () => this.plotLastCsv());
        this.button.addEventListener('click', () => {
            this.setVisible(this.panel.classList.contains('hidden'));
        });
        document.getElementById('close-robot-log').addEventListener('click', async () => {
            if (this.fileRecording) await this.stopFileRecording();
            this.setVisible(false);
            this.button.focus();
        });
        this.panelManager?.registerPanel(this.panel.id, undefined, true);
        this.panel.querySelectorAll('.robot-log-resize').forEach(handle => this.setupResize(handle));
        this.connectionChanged(false);
        this.refreshFileRecordingStatus();
    }

    async diagnosticRequest(path, options = {}) {
        const response = await fetch(path, {
            ...options,
            headers: { 'Content-Type': 'application/json', ...(options.headers || {}) },
        });
        const body = await response.json().catch(() => ({}));
        if (!response.ok) throw new Error(body.detail || `HTTP ${response.status}`);
        return body;
    }

    applyFileStatus(status) {
        this.fileRecording = Boolean(status?.active);
        this.lastCsv = status?.last_csv || this.lastCsv;
        this.lastPng = status?.last_png || this.lastPng;
        const key = this.fileRecording ? 'robotCsvStop' : 'robotCsvStart';
        this.recordingButton.dataset.i18n = key;
        this.recordingButton.textContent = i18n.t(key);
        this.plotButton.disabled = this.fileRecording || !this.lastCsv;
        const statusKey = status?.error ? 'robotCsvError'
            : this.fileRecording ? 'robotCsvRecording'
                : this.lastCsv ? 'robotCsvSaved' : 'robotCsvIdle';
        this.fileStatus.dataset.i18n = statusKey;
        this.fileStatus.textContent = i18n.format(statusKey, {
            file: status?.current_csv || this.lastCsv || '',
            error: status?.error || '',
        });
        this.csvLink.hidden = !this.lastCsv;
        if (this.lastCsv) this.csvLink.href = `/api/diagnostics/records/${encodeURIComponent(this.lastCsv)}`;
        this.pngLink.hidden = !this.lastPng;
        if (this.lastPng) this.pngLink.href = `/api/diagnostics/records/${encodeURIComponent(this.lastPng)}`;
    }

    async refreshFileRecordingStatus() {
        try {
            this.applyFileStatus(await this.diagnosticRequest('/api/diagnostics/record/status'));
        } catch (error) {
            this.applyFileStatus({ error: error.message });
        }
    }

    async toggleFileRecording() {
        if (this.fileRecording) return this.stopFileRecording();
        this.recordingButton.disabled = true;
        try {
            const status = await this.diagnosticRequest('/api/diagnostics/record/start', { method: 'POST' });
            this.applyFileStatus(status);
            this.add('robotCsvStarted', status.current_csv || '');
        } catch (error) {
            this.applyFileStatus({ error: error.message });
            this.add('robotLogError', error.message);
        } finally {
            this.recordingButton.disabled = false;
        }
    }

    async stopFileRecording() {
        this.recordingButton.disabled = true;
        try {
            const status = await this.diagnosticRequest('/api/diagnostics/record/stop', { method: 'POST' });
            this.applyFileStatus(status);
            if (status.last_csv) this.add('robotCsvSavedLog', status.last_csv);
        } catch (error) {
            this.applyFileStatus({ error: error.message });
            this.add('robotLogError', error.message);
        } finally {
            this.recordingButton.disabled = false;
        }
    }

    async plotLastCsv() {
        if (!this.lastCsv || this.fileRecording) return;
        this.plotButton.disabled = true;
        try {
            const status = await this.diagnosticRequest('/api/diagnostics/plot', {
                method: 'POST', body: JSON.stringify({ csv_name: this.lastCsv }),
            });
            this.applyFileStatus(status);
            if (status.last_png) this.add('robotCsvPlotReady', status.last_png);
        } catch (error) {
            this.applyFileStatus({ error: error.message });
            this.add('robotLogError', error.message);
        } finally {
            this.plotButton.disabled = this.fileRecording || !this.lastCsv;
        }
    }

    movePanel(left, top) {
        const { width, height } = this.panel.getBoundingClientRect();
        const x = Math.max(12, Math.min(left, window.innerWidth - width - 12));
        const header = document.getElementById('top-control-bar')?.getBoundingClientRect().bottom ?? 0;
        const y = Math.max(header + 8, Math.min(top, window.innerHeight - height - 12));
        this.panel.style.left = `${x}px`;
        this.panel.style.top = `${y}px`;
        this.panel.style.bottom = 'auto';
        this.panel.style.transform = 'none';
    }

    setupResize(handle) {
        const edge = handle.dataset.edge;
        const xDirection = edge === 'left' ? -1 : Number(edge === 'right' || edge === 'corner');
        const yDirection = edge === 'top' ? -1 : Number(edge === 'bottom' || edge === 'corner');
        let drag = null;
        handle.addEventListener('pointerdown', (event) => {
            if (event.button !== 0 || drag) return;
            event.preventDefault();
            const rect = this.panel.getBoundingClientRect();
            drag = { id: event.pointerId, x: event.clientX, y: event.clientY, rect };
            handle.setPointerCapture(event.pointerId);
        });
        handle.addEventListener('pointermove', (event) => {
            if (event.pointerId !== drag?.id) return;
            const { width, height, left, top } = drag.rect;
            let nextLeft = left;
            let nextTop = top;
            if (xDirection) {
                const maxWidth = (xDirection < 0 ? left + width : window.innerWidth - left) - 12;
                const nextWidth = Math.min(maxWidth, Math.max(280, width + xDirection * (event.clientX - drag.x)));
                this.panel.style.width = `${nextWidth}px`;
                if (xDirection < 0) nextLeft += width - nextWidth;
            }
            if (yDirection) {
                const available = (yDirection < 0 ? top + height : window.innerHeight - top) - 12;
                const maxHeight = Math.min(available, window.innerHeight - 80);
                const nextHeight = Math.min(maxHeight, Math.max(130, height + yDirection * (event.clientY - drag.y)));
                this.panel.style.height = `${nextHeight}px`;
                if (yDirection < 0) nextTop += height - nextHeight;
            }
            this.movePanel(nextLeft, nextTop);
        });
        handle.addEventListener('lostpointercapture', () => { drag = null; });
    }

    setVisible(visible) {
        this.panel.classList.toggle('hidden', !visible);
        this.button.classList.toggle('active', visible);
        this.button.setAttribute('aria-expanded', String(visible));
        if (visible) {
            this.panelManager?.bringToFront(this.panel);
            if (this.panel.style.left) {
                const { left, top } = this.panel.getBoundingClientRect();
                this.movePanel(left, top);
            }
            this.render(true);
        }
    }

    connectionChanged(connected) {
        this.nextSample = 0;
        this.add(connected ? 'robotLogConnected' : 'robotLogOffline');
    }

    takeSampleSlot() {
        const now = performance.now();
        if (!this.recording || now < this.nextSample) return false;
        this.nextSample = now + 1000;
        return true;
    }

    sampleHardware(motors) {
        if (!this.takeSampleSlot()) return;

        const vector = (field) => MOTOR_IDS.map((id) => {
            const motor = motors.get(id);
            const value = motor?.[field];
            return motor?.online ? value : null;
        });
        this.add('robotLogHardware', '', {
            positions: vector('position'), velocities: vector('velocity'), torques: vector('torque'),
        });
    }

    setAngleUnit(unit) {
        this.angleUnit = unit;
        this.render();
    }

    sampleModel(model, jointControls) {
        const joints = model?.joints;
        if (!joints?.size || !this.takeSampleSlot()) return;
        const arm = MOTOR_IDS.slice(0, 6).map((id) => {
            const joint = joints.get(`joint${id}`) ?? joints.get(`Joint_${id}`);
            return joint?.currentValue;
        });
        this.add('robotLogModel', '', {
            arm, gripper: jointControls.getModelGripperAngle(model),
        });
    }

    add(key, detail = '', values = {}) {
        if (!this.recording) return;
        const entry = { time: new Date(), key, detail, values };
        this.entries.push(entry);
        const overflow = this.entries.length > MAX_ENTRIES;
        if (overflow) this.entries.shift();
        if (this.panel.classList.contains('hidden')) return;

        const { scrollTop, scrollHeight, clientHeight, firstElementChild } = this.output;
        const follow = scrollHeight - scrollTop - clientHeight < 8;
        const removedHeight = overflow && !follow ? firstElementChild?.getBoundingClientRect().height ?? 0 : 0;
        if (overflow) firstElementChild?.remove();
        this.output.append(this.createRow(entry));
        this.output.scrollTop = follow ? this.output.scrollHeight : Math.max(0, scrollTop - removedHeight);
    }

    render(toBottom = false) {
        if (this.panel.classList.contains('hidden')) return;
        const { scrollTop, scrollHeight, clientHeight } = this.output;
        const follow = toBottom || scrollHeight - scrollTop - clientHeight < 8;
        this.output.replaceChildren(...this.entries.map(entry => this.createRow(entry)));
        this.output.scrollTop = follow ? this.output.scrollHeight : scrollTop;
    }

    createRow({ time, key, detail, values }) {
        const language = i18n.getCurrentLanguage();
        if (language !== this.timestampLanguage) {
            this.timestampLanguage = language;
            this.timestampFormat = new Intl.DateTimeFormat(language, {
                hour: 'numeric', minute: 'numeric', second: 'numeric', hour12: false,
            });
        }
        const degrees = this.angleUnit === 'deg';
        const unit = degrees ? '°' : 'rad';
        const angleScale = degrees ? 180 / Math.PI : 1;
        const format = (value, scale = 1) => Number.isFinite(value) ? (value * scale).toFixed(3) : '—';
        const formatAngle = value => format(value, angleScale);
        let message;
        let body = detail;
        if (key === 'robotLogModel') {
            const arm = values.arm.map((angle, index) => `J${index + 1}=${formatAngle(angle)}`).join('  ');
            message = i18n.format(key, { arm, gripper: formatAngle(values.gripper), unit });
        } else {
            message = i18n.t(key);
            if (key === 'robotLogHardware') {
                body = [
                    'J1–J6 / J7',
                    `${unit.padEnd(7)}${values.positions.map(formatAngle).join('  ')}`,
                    `${`${unit}/s`.padEnd(7)}${values.velocities.map(formatAngle).join('  ')}`,
                    `${'N·m'.padEnd(7)}${values.torques.map(value => format(value)).join('  ')}`,
                ].join('\n');
            }
        }
        const row = document.createElement('span');
        row.textContent = `[${this.timestampFormat.format(time)}] ${[message, body].filter(Boolean).join(' · ')}`;
        return row;
    }
}
