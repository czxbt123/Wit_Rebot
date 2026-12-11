import { i18n } from '../utils/i18n.js';


export class SdkUI {
    constructor(panelManager, connection) {
        this.panelManager = panelManager;
        this.connection = connection;
        this.panel = document.getElementById('floating-sdk-panel');
        this.toggle = document.getElementById('toggle-sdk');
        this.mode = document.getElementById('sdk-gravity-mode');
        this.csv = document.getElementById('sdk-gravity-csv');
        this.startButton = document.getElementById('sdk-gravity-start');
        this.stopButton = document.getElementById('sdk-gravity-stop');
        this.refreshButton = document.getElementById('sdk-refresh-state');
        this.status = document.getElementById('sdk-task-status');
        this.feedback = document.getElementById('sdk-joint-state');
        this.pending = false;
        this.active = false;

        this.toggle?.addEventListener('click', () => this.togglePanel());
        this.panel?.querySelector('.panel-close-btn')?.addEventListener('click', () => this.close());
        this.startButton?.addEventListener('click', () => this.startGravity());
        this.stopButton?.addEventListener('click', () => this.stopGravity());
        this.refreshButton?.addEventListener('click', () => this.refresh());
        this.renderControls();
    }

    togglePanel() {
        const open = this.panelManager.togglePanel(this.panel.id, 'flex', {
            anchorEl: this.toggle, align: 'right',
        });
        this.toggle?.classList.toggle('active', open);
        this.toggle?.setAttribute('aria-expanded', String(open));
        if (open) this.refresh();
    }

    close() {
        this.panelManager.hidePanel(this.panel.id);
        this.toggle?.classList.remove('active');
        this.toggle?.setAttribute('aria-expanded', 'false');
    }

    async startGravity(mode = this.mode?.value || 'damped') {
        if (!this.connection.isConnected()) throw new Error(i18n.t('sdkConnectFirst'));
        if (!window.confirm(i18n.t('sdkGravityConfirm'))) return null;
        this.pending = true;
        this.renderControls();
        try {
            let result;
            if (this.connection.isRosConnected()) {
                result = await this.connection.request('/api/demos/gravity', {
                    method: 'POST',
                    body: JSON.stringify({
                        session_id: this.connection.rosSessionId,
                        mode, motor_ids: [1, 2, 3, 4, 5, 6],
                        csv_enabled: Boolean(this.csv?.checked), safety_confirmed: true,
                    }),
                });
            } else {
                result = await this.connection.request('/api/sdk/gravity/start', {
                    method: 'POST',
                    body: JSON.stringify({
                        mode, motor_ids: [1, 2, 3, 4, 5, 6],
                        csv_enabled: Boolean(this.csv?.checked), safety_confirmed: true,
                    }),
                });
            }
            this.active = true;
            this.setStatus(i18n.t('sdkGravityRunning'), 'success');
            this.scheduleRefresh();
            return result;
        } catch (error) {
            this.setStatus(error.message, 'error');
            throw error;
        } finally {
            this.pending = false;
            this.renderControls();
        }
    }

    async stopGravity() {
        if (!this.connection.isConnected()) return null;
        this.pending = true;
        this.renderControls();
        try {
            const result = this.connection.isRosConnected()
                ? await this.connection.request('/api/demos/stop', {
                    method: 'POST', body: JSON.stringify({ session_id: this.connection.rosSessionId }),
                })
                : await this.connection.request('/api/sdk/gravity/stop', { method: 'POST' });
            this.active = false;
            this.setStatus(i18n.t('sdkGravityStopped'), '');
            return result;
        } catch (error) {
            this.setStatus(error.message, 'error');
            throw error;
        } finally {
            this.pending = false;
            this.renderControls();
        }
    }

    async refresh() {
        try {
            const value = await this.connection.request('/api/sdk/runtime/status', { cache: 'no-store' });
            this.active = Boolean(value.task?.active && value.task?.kind === 'gravity');
            const motors = value.motors || this.connection.getState()?.motors || [];
            if (this.feedback) {
                this.feedback.textContent = motors.length
                    ? motors.slice(0, 7).map((motor, index) => {
                        const position = Number(motor.position);
                        return `J${motor.motor_id ?? index + 1} ${Number.isFinite(position) ? position.toFixed(3) : '—'} rad`;
                    }).join('\n')
                    : i18n.t('sdkNoFeedback');
            }
            this.setStatus(this.active ? i18n.t('sdkGravityRunning') : i18n.t('sdkIdle'), this.active ? 'success' : '');
        } catch (error) {
            this.setStatus(error.message, 'error');
        } finally {
            this.renderControls();
            if (this.active) this.scheduleRefresh();
        }
    }

    scheduleRefresh() {
        clearTimeout(this.pollTimer);
        this.pollTimer = setTimeout(() => this.refresh(), 500);
    }

    updateConnection() {
        if (!this.connection.isConnected()) this.active = false;
        this.renderControls();
    }

    setStatus(message, tone = '') {
        if (!this.status) return;
        this.status.textContent = message;
        this.status.dataset.tone = tone;
    }

    renderControls() {
        const connected = this.connection.isConnected();
        if (this.startButton) this.startButton.disabled = this.pending || this.active || !connected;
        if (this.stopButton) this.stopButton.disabled = this.pending || !this.active || !connected;
        if (this.mode) this.mode.disabled = this.pending || this.active;
        if (this.csv) this.csv.disabled = this.pending || this.active;
        if (this.refreshButton) this.refreshButton.disabled = this.pending;
    }
}
