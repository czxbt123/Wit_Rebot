/**
 * ConnectionUI - Robot connection management UI
 * Simplified for cartesian impedance control (read-only visualization)
 */

export function getConnectionBadge(connectionType, connected, status = null) {
    const mode = connectionType === 'witd' ? 'WITD' : 'ROS';
    const ready = mode === 'ROS'
        ? Boolean(connected && status?.feedback_valid && status?.hardware_ready)
        : Boolean(connected);
    return { mode, ready, translationKey: ready ? 'realRobotReady' : 'realRobotNotReady' };
}
export class ConnectionUI {
    constructor(robotConnection, panelManager = null) {
        this.robotConnection = robotConnection;
        this.panelManager = panelManager;
        this.onConnect = null;      // (config) => void
        this.onDisconnect = null;   // () => void
        this.onModeChanged = null;  // (mode) => void
        this.onRosStatus = null;

        this.panel = null;
        this.statusIndicator = null;
        this.rosConnectBtn = null;
        this.rosDisconnectBtn = null;
        this.witdConnectBtn = null;
        this.witdDisconnectBtn = null;
        this.witdEnableBtn = null;
        this.witdDisableBtn = null;
        this.witdControlMode = null;
        this.accessorySaveBtn = null;
        this.rosEnableBtn = null;
        this.rosDisableBtn = null;
        this.rosMirrorCheckbox = null;
        this.rosControlCheckbox = null;
        this.rosAutoHomeCheckbox = null;
        this.actionPending = false;

    }

    /**
     * Create and inject connection UI elements
     */
    createUI() {
        this.createConnectionPanel();
        this.createRosControls();
        this.createTopBarIndicator();
        this.setupCallbacks();
        this.loadAccessoryConfiguration();
    }

    createRosControls() {
        const content = this.panel?.querySelector('.floating-panel-content');
        if (!content || content.querySelector('#ros-control-section')) return;
        const section = document.createElement('section');
        section.id = 'ros-control-section';
        section.className = 'ros-control-section';
        section.innerHTML = `
            <div class="ros-section-heading" data-i18n="robotConnection">机械臂连接</div>
            <div class="connection-mode-hint" data-i18n="connectionModesHint">普通连接不依赖 ROS 2；需要 MoveIt 时再选择 ROS 2。</div>
            <div class="connection-form">
                <label for="witd-address" data-i18n="witdAddress">WITD 地址</label>
                <input id="witd-address" value="127.0.0.1:8765" inputmode="url">
            </div>
            <div class="connection-form">
                <label for="witd-control-mode" data-i18n="directControlMode">普通连接控制模式</label>
                <select id="witd-control-mode" class="notranslate" translate="no">
                    <option value="pos_vel" class="notranslate" translate="no">POS_VEL</option>
                    <option value="mit" class="notranslate" translate="no">MIT</option>
                </select>
            </div>
            <div class="connection-buttons witd-connection-buttons">
                <button id="witd-connect-btn" class="control-button primary" data-i18n="connectDirect">普通连接</button>
                <button id="witd-disconnect-btn" class="control-button" data-i18n="disconnect" disabled>断开</button>
                <button id="witd-enable-btn" class="control-button primary" data-i18n="enableHold" disabled>使能并保持</button>
                <button id="witd-disable-btn" class="control-button" data-i18n="disableMotors" disabled>全部失能</button>
            </div>
            <details class="web-accessory-settings">
                <summary data-i18n="accessoryConfiguration">实机配件与负载</summary>
                <p data-i18n="accessoryConfigurationHint">模型与普通连接的质量、质心和惯量使用同一配置；修改前必须断开机械臂。</p>
                <label class="ros-option">
                    <input id="web-camera-enabled" type="checkbox">
                    <span data-i18n="cameraInstalled">已安装相机</span>
                </label>
                <div class="connection-form">
                    <label for="web-camera-model" data-i18n="cameraModel">相机型号</label>
                    <select id="web-camera-model"></select>
                </div>
                <label class="ros-option">
                    <input id="web-rings-enabled" type="checkbox">
                    <span data-i18n="fingerRingsInstalled">已安装夹爪指环</span>
                </label>
                <label class="ros-option">
                    <input id="web-handle-enabled" type="checkbox">
                    <span data-i18n="handleInstalled">已安装腕部握把</span>
                </label>
                <button id="web-accessory-save" class="control-button" data-i18n="saveAndApplyNextConnection">保存，下次连接应用</button>
            </details>
            <div class="connection-divider"><span data-i18n="orUseRos">或使用 ROS 2 / MoveIt</span></div>
            <div class="ros-state-grid" aria-live="polite">
                <div><span data-i18n="rosSession">ROS 会话</span><strong data-ros-state="session">未连接</strong></div>
                <div><span data-i18n="hardwareReady">真机就绪</span><strong data-ros-state="hardware">否</strong></div>
                <div><span data-i18n="motorsEnabled">电机使能</span><strong data-ros-state="enabled">否</strong></div>
                <div><span data-i18n="webAuthorization">网页控制授权</span><strong data-ros-state="authorization">否</strong></div>
            </div>
            <div class="connection-buttons ros-connection-buttons">
                <button id="ros-connect-btn" class="control-button primary" data-i18n="connectRos">Connect ROS</button>
                <button id="ros-disconnect-btn" class="control-button" data-i18n="disconnect" disabled>Disconnect</button>
                <button id="ros-enable-btn" class="control-button primary" data-i18n="enableMotors" disabled>使能</button>
                <button id="ros-disable-btn" class="control-button" data-i18n="disableMotors" disabled>失能</button>
            </div>
            <div class="ros-options">
                <label class="ros-option">
                    <input id="ros-mirror-feedback" type="checkbox" disabled>
                    <span data-i18n="rosMirrorFeedback">镜像 ROS 关节反馈到网页</span>
                </label>
                <label class="ros-option">
                    <input id="ros-allow-control" type="checkbox" disabled>
                    <span data-i18n="rosAllowControl">Allow Web control of the real robot</span>
                </label>
                <label class="ros-option">
                    <input id="ros-auto-home" type="checkbox" disabled>
                    <span data-i18n="rosAutoHomeDisable">主动断开时回安全零位</span>
                </label>
            </div>
            <div class="ros-feedback-kind" data-i18n="rosLiveFeedback">反馈：/joint_states（实际值）</div>
            <div class="ros-status-text" aria-live="polite" data-i18n="rosDisconnected">Not connected</div>
        `;
        const robotInfo = content.querySelector('.robot-info');
        content.insertBefore(section, robotInfo || null);
        this.rosConnectBtn = section.querySelector('#ros-connect-btn');
        this.rosDisconnectBtn = section.querySelector('#ros-disconnect-btn');
        this.witdConnectBtn = section.querySelector('#witd-connect-btn');
        this.witdDisconnectBtn = section.querySelector('#witd-disconnect-btn');
        this.witdEnableBtn = section.querySelector('#witd-enable-btn');
        this.witdDisableBtn = section.querySelector('#witd-disable-btn');
        this.witdControlMode = section.querySelector('#witd-control-mode');
        this.accessorySaveBtn = section.querySelector('#web-accessory-save');
        this.rosEnableBtn = section.querySelector('#ros-enable-btn');
        this.rosDisableBtn = section.querySelector('#ros-disable-btn');
        this.rosMirrorCheckbox = section.querySelector('#ros-mirror-feedback');
        this.rosControlCheckbox = section.querySelector('#ros-allow-control');
        this.rosAutoHomeCheckbox = section.querySelector('#ros-auto-home');
        this.rosConnectBtn.addEventListener('click', () => this.handleConnectRos());
        this.rosDisconnectBtn.addEventListener('click', () => this.handleDisconnectRos());
        this.witdConnectBtn.addEventListener('click', () => this.handleConnectWitd());
        this.witdDisconnectBtn.addEventListener('click', () => this.handleDisconnectWitd());
        this.witdEnableBtn.addEventListener('click', () => this.handleEnableWitd());
        this.witdDisableBtn.addEventListener('click', () => this.handleDisableWitd());
        this.witdControlMode.addEventListener('change', () => {
            try {
                this.robotConnection.setDirectMotorMode(this.witdControlMode.value);
            } catch (error) {
                this.witdControlMode.value = this.robotConnection.directMotorMode;
                this.showError(error.message);
            }
        });
        this.accessorySaveBtn.addEventListener('click', () => this.saveAccessoryConfiguration());
        this.rosEnableBtn.addEventListener('click', () => this.handleEnableRos());
        this.rosDisableBtn.addEventListener('click', () => this.handleDisableRos());
        this.rosMirrorCheckbox.addEventListener('change', () => {
            this.robotConnection.setRosMirror(this.rosMirrorCheckbox.checked);
        });
        this.rosControlCheckbox.addEventListener('change', () => this.handleRosControlToggle());
        window.i18n?.updatePageLanguage();
    }

    async loadAccessoryConfiguration() {
        const section = this.panel?.querySelector('#ros-control-section');
        if (!section) return;
        try {
            const payload = await this.robotConnection.request('/api/web/accessories');
            const config = payload.configuration;
            const select = section.querySelector('#web-camera-model');
            select.replaceChildren(...payload.camera_models.map((name) => {
                const option = document.createElement('option');
                option.value = name;
                option.textContent = name;
                return option;
            }));
            section.querySelector('#web-camera-enabled').checked = config.camera.enabled;
            select.value = config.camera.model;
            section.querySelector('#web-rings-enabled').checked = config.finger_rings.enabled;
            section.querySelector('#web-handle-enabled').checked = config.handle.enabled;
        } catch (error) {
            this.showError(error.message);
        }
    }

    async saveAccessoryConfiguration() {
        const section = this.panel?.querySelector('#ros-control-section');
        if (!section || this.actionPending) return;
        this.actionPending = true;
        this.accessorySaveBtn.disabled = true;
        try {
            await this.robotConnection.request('/api/web/accessories', {
                method: 'PUT',
                body: JSON.stringify({
                    camera_enabled: section.querySelector('#web-camera-enabled').checked,
                    camera_model: section.querySelector('#web-camera-model').value,
                    finger_rings_enabled: section.querySelector('#web-rings-enabled').checked,
                    handle_enabled: section.querySelector('#web-handle-enabled').checked,
                }),
            });
            window.location.reload();
        } catch (error) {
            this.showError(error.message);
        } finally {
            this.actionPending = false;
            this.accessorySaveBtn.disabled = false;
        }
    }

    /**
     * Create floating connection panel
     */
    createConnectionPanel() {
        let panelContainer = document.getElementById('floating-connection-panel');
        if (panelContainer) {
            this.panel = panelContainer;
            this.setupPanelElements();
            this.panelManager?.registerPanel('floating-connection-panel', undefined, true);
            return;
        }

        this.panel = document.createElement('div');
        this.panel.id = 'floating-connection-panel';
        this.panel.className = 'floating-panel';
        this.panel.innerHTML = `
            <div class="floating-panel-header">
                <span data-i18n="robotConnection">Robot Connection</span>
                <button class="panel-close-btn" title="Close">×</button>
            </div>
            <div class="floating-panel-content">
                <div class="robot-info" style="display: none;">
                    <div class="info-row">
                        <span class="info-label" data-i18n="robotLabel">Robot:</span>
                        <span class="info-value" id="robot-name">-</span>
                    </div>
                    <div class="info-row">
                        <span class="info-label" data-i18n="jointLabel">Joints:</span>
                        <span class="info-value" id="joint-count">-</span>
                    </div>
                    <div class="info-row">
                        <span class="info-label" data-i18n="modeLabel">Mode:</span>
                        <span class="info-value" id="connection-mode">-</span>
                    </div>
                </div>
            </div>
        `;

        document.body.appendChild(this.panel);
        this.setupPanelElements();
        this.panelManager?.registerPanel('floating-connection-panel', undefined, true);
    }

    /**
     * Setup panel element references and events
     */
    setupPanelElements() {
        const closeBtn = this.panel.querySelector('.panel-close-btn');

        if (closeBtn) {
            closeBtn.addEventListener('click', () => this.hidePanel());
        }
    }

    /**
     * Create top bar connection indicator
     */
    createTopBarIndicator() {
        const connection = document.getElementById('workspace-connection');
        if (!connection) return;

        if (document.getElementById('connection-indicator')) return;

        this.statusIndicator = document.createElement('button');
        this.statusIndicator.type = 'button';
        this.statusIndicator.id = 'connection-indicator';
        this.statusIndicator.className = 'tool-button';
        this.statusIndicator.innerHTML = `
            <span class="status-dot-small disconnected"></span>
            <span class="connection-label" data-i18n="robotConnection">Robot Connection</span>
        `;
        this.statusIndicator.title = window.i18n?.t('robotConnection') || 'Robot Connection';
        this.statusIndicator.addEventListener('click', () => this.togglePanel());
        this.statusIndicator.classList.toggle('active', this.panel ? !this.panel.classList.contains('hidden') : false);

        connection.append(this.statusIndicator);
        this.refreshTopBarConnectionStatus();
    }

    async runQuickAction(action) {
        if (this.actionPending) return;
        this.actionPending = true;
        this.updateQuickActions();
        try {
            await action();
        } catch (error) {
            this.showError(error.message);
        } finally {
            this.actionPending = false;
            this.updateQuickActions();
        }
    }

    updateQuickActions() {
        const section = this.panel?.querySelector('#ros-control-section');
        if (!section) return;
        const rosReady = this.robotConnection.isRosConnected() && this.robotConnection.canSendMotion();
        for (const button of section.querySelectorAll('.ros-quick-actions button')) {
            button.disabled = this.actionPending || !rosReady;
        }
    }

    /**
     * Setup robot connection callbacks
     */
    setupCallbacks() {
        this.robotConnection.onConnected = () => {
            if (this.robotConnection.connectionType === 'ros') {
                this.updateRosStatus(this.robotConnection.rosStatus || { state: 'connected', connected: true });
            } else {
                this.updateConnectionStatus(true);
            }
        };

        this.robotConnection.onDisconnected = (connectionType) => {
            if (connectionType === 'ros') this.updateRosStatus({ state: 'disconnected', connected: false });
            else this.updateConnectionStatus(false);
            if (this.onDisconnect) this.onDisconnect();
        };

        this.robotConnection.onConfigReceived = (config) => {
            this.updateRobotInfo(config);
            if (config.control_mode) this.onModeChanged?.(config.control_mode);
            if (this.onConnect) this.onConnect(config);
        };

        this.robotConnection.onError = (error) => {
            this.showError(error.message || 'Connection failed');
        };

        this.robotConnection.onRosStatus = (status) => {
            this.updateRosStatus(status);
            this.onRosStatus?.(status);
        };

        this.robotConnection.onModeChanged = (mode) => this.onModeChanged?.(mode);
    }

    async handleConnectWitd() {
        if (this.actionPending) return;
        this.actionPending = true;
        this.updateConnectionStatus(false);
        try {
            const address = this.panel?.querySelector('#witd-address')?.value?.trim() || '127.0.0.1:8765';
            await this.robotConnection.connect(address);
        } catch (error) {
            this.showError(error.message || window.i18n?.t('directConnectionFailed'));
        } finally {
            this.actionPending = false;
            this.updateConnectionStatus(this.robotConnection.connectionType === 'witd' && this.robotConnection.isConnected());
        }
    }

    async handleDisconnectWitd() {
        try {
            await this.robotConnection.disconnect();
        } catch (error) {
            this.showError(error.message);
        }
    }

    async handleEnableWitd() {
        const prompt = window.i18n?.t('directEnableConfirm') ||
            '确认机械臂已支撑、运动范围无障碍且急停可用？';
        if (!window.confirm(prompt)) return;
        await this.runQuickAction(() => this.robotConnection.enableHold(
            0.2, this.witdControlMode?.value || 'pos_vel'));
        this.updateConnectionStatus(this.robotConnection.isConnected());
    }

    async handleDisableWitd() {
        await this.runQuickAction(() => this.robotConnection.releaseArm());
        this.updateConnectionStatus(this.robotConnection.isConnected());
    }

    async handleConnectRos() {
        this.rosConnectBtn.disabled = true;
        this.updateRosStatus({ state: 'connecting', connected: false });
        try {
            this.rosMirrorCheckbox.checked = false;
            this.rosControlCheckbox.checked = false;
            this.rosAutoHomeCheckbox.checked = false;
            await this.robotConnection.connectRos(null);
        } catch (error) {
            this.updateRosStatus({ state: 'error', connected: false, error: error.message });
            this.showError(error.message || window.i18n?.t('rosConnectionFailed'));
        }
    }

    async handleDisconnectRos() {
        try {
            const returnHome = Boolean(this.rosAutoHomeCheckbox.checked);
            await this.robotConnection.disconnectRos(true, returnHome, returnHome);
        } catch (error) {
            this.updateRosStatus(this.robotConnection.rosStatus || {});
            this.showError(error.message);
        }
    }

    async handleEnableRos() {
        this.rosEnableBtn.disabled = true;
        try {
            await this.robotConnection.enableRos();
        } catch (error) {
            this.showError(error.message);
        } finally {
            this.updateRosStatus(this.robotConnection.rosStatus || {});
        }
    }

    async handleDisableRos() {
        this.rosDisableBtn.disabled = true;
        try {
            await this.robotConnection.disableRos();
        } catch (error) {
            this.showError(error.message);
        } finally {
            this.updateRosStatus(this.robotConnection.rosStatus || {});
        }
    }

    async handleRosControlToggle() {
        const allowed = this.rosControlCheckbox.checked;
        this.rosControlCheckbox.disabled = true;
        try {
            await this.robotConnection.setRosControlAllowed(allowed);
        } catch (error) {
            this.rosControlCheckbox.checked = !allowed;
            this.showError(error.message);
        } finally {
            this.updateRosStatus(this.robotConnection.rosStatus || {});
        }
    }

    updateRosStatus(status) {
        const section = this.panel?.querySelector('#ros-control-section');
        if (!section) return;
        const state = status?.state || 'disconnected';
        const keys = {
            disconnected: 'rosDisconnected', connecting: 'rosConnecting', connected: 'rosConnected',
            feedback_timeout: 'rosFeedbackTimeout', control_ready: 'rosControlReady',
            executing: 'rosExecuting', error: 'rosError',
        };
        const text = section.querySelector('.ros-status-text');
        const connected = Boolean(status?.connected && status?.ros_session);
        const key = keys[state] || 'rosDisconnected';
        text.dataset.i18n = key;
        text.textContent = window.i18n?.t(key) || key;
        if (status?.error && state === 'error') {
            text.textContent += `: ${status.error}`;
        }
        this.rosConnectBtn.disabled = state === 'connecting' || Boolean(status?.connected) ||
            (this.robotConnection.isConnected() && !this.robotConnection.isRosConnected());
        if (this.witdConnectBtn) {
            this.witdConnectBtn.disabled = Boolean(status?.connected) ||
                (this.robotConnection.isConnected() && !this.robotConnection.isRosConnected());
        }
        this.rosDisconnectBtn.disabled = !this.robotConnection.isRosConnected();
        this.rosMirrorCheckbox.disabled = !this.robotConnection.isRosConnected();
        this.rosAutoHomeCheckbox.disabled = !this.robotConnection.isRosConnected();
        const preAuthorized = this.robotConnection.isRosConnected() && status?.feedback_valid &&
            status?.hardware_ready && status?.motors_enabled && status?.control_ready &&
            status?.control_lease_valid;
        this.rosControlCheckbox.disabled = !preAuthorized;
        this.rosControlCheckbox.checked = Boolean(status?.control_allowed && preAuthorized);
        this.rosEnableBtn.disabled = !this.robotConnection.isRosConnected() ||
            !(status?.hardware_ready || status?.hardware_recoverable) ||
            status?.motors_enabled || !status?.feedback_valid;
        this.rosDisableBtn.disabled = !this.robotConnection.isRosConnected() || !status?.motors_enabled;
        const yes = window.i18n?.t('yes') || '是';
        const no = window.i18n?.t('no') || '否';
        const setState = (name, value, trueText = yes) => {
            const element = section.querySelector(`[data-ros-state="${name}"]`);
            if (!element) return;
            element.textContent = value ? trueText : no;
            element.classList.toggle('ready', Boolean(value));
        };
        setState('session', connected, window.i18n?.t('connected') || '已连接');
        setState('hardware', status?.hardware_ready);
        setState('enabled', status?.motors_enabled);
        setState('authorization', status?.web_control_authorized);
        const feedbackKind = section.querySelector('.ros-feedback-kind');
        const feedbackKey = connected && status?.hardware_state === 'missing' ? 'rosHardwareMissing'
            : status?.feedback_stale ? 'rosFeedbackStale' : 'rosLiveFeedback';
        const feedbackText = window.i18n?.t(feedbackKey) || feedbackKey;
        if (feedbackKind.dataset.i18n !== feedbackKey) feedbackKind.dataset.i18n = feedbackKey;
        if (feedbackKind.textContent !== feedbackText) feedbackKind.textContent = feedbackText;
        this.updateQuickActions();
        this.updateOverallConnectionStatus();
    }

    updateOverallConnectionStatus() {
        const connected = this.robotConnection.isConnected();
        const footer = document.getElementById('workspace-connection-state');
        if (footer) {
            const valid = this.robotConnection.connectionType !== 'ros' || this.robotConnection.hasValidRosFeedback();
            footer.querySelector('.status-dot-small').className = `status-dot-small ${connected && valid ? 'connected' : 'disconnected'}`;
            const key = connected && valid ? 'connected' : 'disconnected';
            const label = footer.querySelector('[data-i18n]');
            label.dataset.i18n = key;
            label.textContent = window.i18n?.t(key) || key;
        }
        this.refreshTopBarConnectionStatus();
    }

    refreshTopBarConnectionStatus() {
        if (!this.statusIndicator) return;
        const badge = getConnectionBadge(
            this.robotConnection.connectionType,
            this.robotConnection.isConnected(),
            this.robotConnection.rosStatus,
        );
        const stateText = window.i18n?.t(badge.translationKey) ||
            (badge.ready ? 'Real robot ready' : 'Real robot not ready');
        const text = `${badge.mode} · ${stateText}`;
        const dot = this.statusIndicator.querySelector('.status-dot-small');
        const label = this.statusIndicator.querySelector('.connection-label');
        if (dot) dot.className = `status-dot-small ${badge.ready ? 'connected' : 'disconnected'}`;
        if (label) {
            label.removeAttribute('data-i18n');
            label.textContent = text;
        }
        this.statusIndicator.title = text;
    }

    /**
     * Update connection status display
     */
    updateConnectionStatus(connected) {
        this.updateQuickActions();
        const footer = document.getElementById('workspace-connection-state');
        if (footer) {
            const key = connected ? 'connected' : 'disconnected';
            footer.querySelector('.status-dot-small').classList.toggle('connected', connected);
            footer.querySelector('.status-dot-small').classList.toggle('disconnected', !connected);
            const label = footer.querySelector('[data-i18n]');
            label.dataset.i18n = key;
            label.textContent = window.i18n.t(key);
        }
        const robotInfo = this.panel?.querySelector('.robot-info');

        if (this.rosConnectBtn) this.rosConnectBtn.disabled = connected;
        if (this.witdConnectBtn) this.witdConnectBtn.disabled = connected || this.actionPending;
        if (this.witdDisconnectBtn) this.witdDisconnectBtn.disabled = !connected;
        const enabled = connected && [...this.robotConnection.motors.values()]
            .some(motor => motor.enabled_hint);
        if (this.witdEnableBtn) this.witdEnableBtn.disabled = !connected || enabled || this.actionPending;
        if (this.witdDisableBtn) this.witdDisableBtn.disabled = !connected || !enabled || this.actionPending;
        if (this.witdControlMode) {
            this.witdControlMode.disabled = enabled || this.actionPending;
            this.witdControlMode.value = this.robotConnection.directMotorMode;
        }
        if (robotInfo) {
            robotInfo.style.display = connected ? 'block' : 'none';
        }

        this.refreshTopBarConnectionStatus();
        if (this.statusIndicator) {
            const panelOpen = this.panelManager?.isPanelVisible('floating-connection-panel') ||
                (this.panel && !this.panel.classList.contains('hidden'));
            this.statusIndicator.classList.toggle('active', Boolean(panelOpen));
        }
    }

    /**
     * Update robot info display
     */
    updateRobotInfo(config) {
        if (!config) return;

        const robotName = this.panel?.querySelector('#robot-name');
        const jointCount = this.panel?.querySelector('#joint-count');
        const connectionMode = this.panel?.querySelector('#connection-mode');

        if (robotName) {
            robotName.textContent = config.robot_name || window.i18n?.t('unknown') || 'Unknown';
        }
        if (jointCount) {
            jointCount.textContent = config.joints?.length || '-';
        }
        if (connectionMode) {
            const key = config.demo_mode ? 'demoMode' : 'liveRobot';
            connectionMode.setAttribute('data-i18n', key);
            connectionMode.textContent = window.i18n?.t(key) || (config.demo_mode ? 'Demo Mode' : 'Live Robot');
            connectionMode.className = `info-value ${config.demo_mode ? 'demo' : 'live'}`;
        }
    }

    /**
     * Show error message
     */
    showError(message) {
        this.onError?.(message);
        console.error('[ConnectionUI]', message);

        const toast = document.createElement('div');
        toast.className = 'error-toast';
        toast.textContent = message;
        document.body.appendChild(toast);

        setTimeout(() => {
            toast.classList.add('fade-out');
            setTimeout(() => toast.remove(), 300);
        }, 3000);
    }

    showSuccess(message) {
        console.info('[ConnectionUI]', message);
        const toast = document.createElement('div');
        toast.className = 'error-toast success-toast';
        toast.textContent = message;
        document.body.appendChild(toast);
        setTimeout(() => {
            toast.classList.add('fade-out');
            setTimeout(() => toast.remove(), 300);
        }, 3000);
    }

    togglePanel() {
        if (this.panel) {
            let visible;
            if (this.panelManager) {
                visible = this.panelManager.togglePanel('floating-connection-panel', 'flex', {
                    anchorEl: this.statusIndicator
                });
            } else {
                visible = !this.panel.classList.toggle('hidden');
            }
            this.statusIndicator?.classList.toggle('active', visible);
        }
    }

    showPanel() {
        if (this.panel) {
            if (this.panelManager) {
                this.panelManager.showPanel('floating-connection-panel', 'flex', {
                    anchorEl: this.statusIndicator
                });
            } else {
                this.panel.classList.remove('hidden');
            }
            this.statusIndicator?.classList.add('active');
        }
    }

    hidePanel() {
        if (this.panel) {
            if (this.panelManager) {
                this.panelManager.hidePanel('floating-connection-panel');
            } else {
                this.panel.classList.add('hidden');
            }
            this.statusIndicator?.classList.remove('active');
        }
    }

    isConnected() {
        return this.robotConnection.isConnected();
    }
}
