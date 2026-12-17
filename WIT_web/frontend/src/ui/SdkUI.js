import { i18n } from '../utils/i18n.js';

export function displayWidth(value) {
    let width = 0;
    for (const character of String(value)) {
        const code = character.codePointAt(0);
        width += (
            (code >= 0x1100 && code <= 0x115f)
            || (code >= 0x2e80 && code <= 0xa4cf)
            || (code >= 0xac00 && code <= 0xd7a3)
            || (code >= 0xf900 && code <= 0xfaff)
            || (code >= 0xfe10 && code <= 0xfe6f)
            || (code >= 0xff00 && code <= 0xff60)
            || (code >= 0x1f300 && code <= 0x1faff)
        ) ? 2 : 1;
    }
    return width;
}

export function padDisplay(value, width) {
    const text = String(value);
    return text + ' '.repeat(Math.max(0, width - displayWidth(text)));
}

export function renderFirmwareReport(value) {
    const versions = new Map((value.motors || []).map((motor) => [
        Number(motor.motor_id), String(motor.version || ''),
    ]));
    const lines = [
        'Wit_Rebot_HT 固件版本',
        '======================================================',
        `高擎 SDK              v${value.sdk_version || '未读取'}`,
        '------------------------------------------------------',
        `${padDisplay('关节', 12)}${padDisplay('电机 ID', 14)}固件版本`,
    ];
    for (let motorId = 1; motorId <= 7; motorId += 1) {
        const label = motorId === 7 ? 'J7 夹爪' : `J${motorId}`;
        const version = versions.get(motorId);
        lines.push(
            `${padDisplay(label, 12)}${padDisplay(motorId, 14)}`
            + `${version && version !== '0.0.0' ? `v${version}` : '未读取'}`,
        );
    }
    lines.push('======================================================');
    lines.push('只读查询：未使能电机，也未发送运动命令。');
    return lines.join('\n');
}

export class SdkUI {
    constructor(panelManager, connection) {
        this.panelManager = panelManager;
        this.connection = connection;
        this.panel = document.getElementById('floating-sdk-panel');
        this.toggle = document.getElementById('toggle-sdk');
        this.list = document.getElementById('sdk-script-list');
        this.count = document.getElementById('sdk-script-count');
        this.output = document.getElementById('sdk-output');
        this.status = document.getElementById('sdk-task-status');
        this.statusText = this.status?.querySelector('span:last-child');
        this.runButton = document.getElementById('sdk-run');
        this.stopButton = document.getElementById('sdk-stop');
        this.pending = false;
        this.active = false;
        this.demos = [];
        this.selected = null;
        this.toggle?.addEventListener('click', () => this.togglePanel());
        this.panel?.querySelector('.panel-close-btn')?.addEventListener('click', () => this.close());
        this.runButton?.addEventListener('click', () => this.runSelected());
        this.stopButton?.addEventListener('click', () => this.stopSelected());
        this.renderControls();
    }

    togglePanel() {
        const open = this.panelManager.togglePanel(this.panel.id, 'flex', {
            anchorEl: this.toggle, align: 'right',
        });
        this.toggle?.classList.toggle('active', open);
        this.toggle?.setAttribute('aria-expanded', String(open));
        if (open) {
            this.loadCatalog();
            this.refresh(false);
        }
    }

    close() {
        this.panelManager.hidePanel(this.panel.id);
        this.toggle?.classList.remove('active');
        this.toggle?.setAttribute('aria-expanded', 'false');
    }

    async loadCatalog() {
        try {
            const payload = await this.connection.request('/api/sdk/demos', { cache: 'no-store' });
            this.demos = Array.isArray(payload.demos) ? payload.demos : [];
            if (!this.selected || !this.demos.some(demo => demo.id === this.selected.id)) {
                this.selected = this.demos.find(demo => demo.web_runnable) || this.demos[0] || null;
            }
            this.renderCatalog();
        } catch (error) {
            this.appendOutput(`[ERROR] ${error.message}`, true);
        }
    }

    renderCatalog() {
        this.list?.replaceChildren();
        if (this.count) this.count.textContent = `(${this.demos.length})`;
        for (const demo of this.demos) {
            const button = document.createElement('button');
            button.type = 'button';
            button.className = 'sdk-script-item';
            button.classList.toggle('selected', demo.id === this.selected?.id);
            button.classList.toggle('unavailable', !demo.web_runnable);
            const command = String(demo.command || '');
            const script = command.match(/([^/\s]+\.py)(?:\s|$)/)?.[1] || `sdk_${demo.id}.py`;
            const title = i18n.getCurrentLanguage() === 'zh-CN' ? demo.name_zh : demo.name_en;
            const strong = document.createElement('strong');
            const description = document.createElement('span');
            strong.textContent = script;
            description.textContent = title;
            button.append(strong, description);
            button.addEventListener('click', () => {
                this.selected = demo;
                this.renderCatalog();
                this.showSelection();
            });
            this.list?.append(button);
        }
        this.showSelection(false);
        this.renderControls();
    }

    showSelection(replace = true) {
        if (!this.selected || !this.output) return;
        const title = i18n.getCurrentLanguage() === 'zh-CN'
            ? this.selected.name_zh : this.selected.name_en;
        const lines = [title, `$ ${this.selected.command}`];
        if (!this.selected.web_runnable) lines.push(i18n.t('sdkNeedsMigration'));
        if (replace) this.output.textContent = lines.join('\n');
        else if (!this.output.textContent.trim()) this.output.textContent = lines.join('\n');
    }

    async runSelected() {
        const demo = this.selected;
        if (!demo?.web_runnable || this.pending) return;
        this.pending = true;
        this.renderControls();
        this.appendOutput(`[ScriptRunner] Starting ${demo.command}`, true);
        try {
            if (demo.web_action === 'state') {
                await this.refresh(true);
                this.appendOutput('[ScriptRunner] Script finished');
                return;
            }
            if (demo.web_action === 'firmware') {
                if (!this.connection.isConnected()) throw new Error(i18n.t('sdkConnectFirst'));
                const value = await this.connection.request('/api/sdk/firmware', { cache: 'no-store' });
                this.appendOutput(renderFirmwareReport(value));
                this.setStatus(i18n.t('sdkCompleted'), 'success');
                return;
            }
            if (!this.connection.isConnected()) throw new Error(i18n.t('sdkConnectFirst'));
            if (demo.web_action === 'gravity') {
                await this.startGravity(demo.gravity_mode);
                return;
            }
        } catch (error) {
            this.appendOutput(`[ERROR] ${error.message}`);
            this.setStatus(error.message, 'error');
        } finally {
            this.pending = false;
            this.renderControls();
        }
    }

    async stopSelected() {
        if (this.active) await this.stopGravity();
    }

    async startGravity(mode = 'damped') {
        if (!this.connection.isConnected()) throw new Error(i18n.t('sdkConnectFirst'));
        if (!window.confirm(i18n.t('sdkGravityConfirm'))) return null;
        this.pending = true;
        this.renderControls();
        try {
            const body = JSON.stringify({
                mode, motor_ids: [1, 2, 3, 4, 5, 6],
                csv_enabled: false, safety_confirmed: true,
                ...(this.connection.isRosConnected() ? { session_id: this.connection.rosSessionId } : {}),
            });
            const result = await this.connection.request(
                this.connection.isRosConnected() ? '/api/demos/gravity' : '/api/sdk/gravity/start',
                { method: 'POST', body },
            );
            this.active = true;
            this.appendOutput('[ScriptRunner] Gravity compensation is running');
            this.setStatus(i18n.t('sdkGravityRunning'), 'success');
            this.scheduleRefresh();
            return result;
        } catch (error) {
            this.appendOutput(`[ERROR] ${error.message}`);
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
            this.appendOutput('[ScriptRunner] Script stopped');
            this.setStatus(i18n.t('sdkGravityStopped'), '');
            return result;
        } catch (error) {
            this.appendOutput(`[ERROR] ${error.message}`);
            this.setStatus(error.message, 'error');
            throw error;
        } finally {
            this.pending = false;
            this.renderControls();
        }
    }

    async refresh(showOutput = false) {
        try {
            const value = await this.connection.request('/api/sdk/runtime/status', { cache: 'no-store' });
            this.active = Boolean(value.task?.active && value.task?.kind === 'gravity');
            const motors = value.motors || this.connection.getState()?.motors || [];
            if (showOutput) {
                const lines = motors.length ? motors.slice(0, 7).map((motor, index) => {
                    const position = Number(motor.position);
                    return `J${motor.motor_id ?? index + 1}: ${Number.isFinite(position) ? position.toFixed(4) : '—'} rad`;
                }) : [i18n.t('sdkNoFeedback')];
                this.appendOutput(lines.join('\n'));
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
        this.pollTimer = setTimeout(() => this.refresh(false), 500);
    }

    updateConnection() {
        if (!this.connection.isConnected()) this.active = false;
        this.renderControls();
    }

    appendOutput(message, replace = false) {
        if (!this.output) return;
        this.output.textContent = replace ? message : `${this.output.textContent}\n${message}`.trim();
        this.output.scrollTop = this.output.scrollHeight;
    }

    setStatus(message, tone = '') {
        if (this.statusText) this.statusText.textContent = message;
        if (this.status) this.status.dataset.tone = tone;
    }

    renderControls() {
        const available = this.selected?.web_action !== 'firmware'
            || this.connection.supports('hardware_info');
        const runnable = available && Boolean(this.selected?.web_runnable);
        if (this.runButton) this.runButton.title = available ? '' : i18n.t('sdkRequiresHardwareInfo');
        if (this.runButton) this.runButton.disabled = this.pending || this.active || !runnable;
        if (this.stopButton) this.stopButton.disabled = this.pending || !this.active;
    }
}
