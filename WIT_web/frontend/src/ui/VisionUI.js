import * as THREE from 'three';


export class VisionUI {
    constructor(app, panelManager) {
        this.app = app;
        this.panelManager = panelManager;
        this.button = document.getElementById('toggle-vision');
        this.panel = document.getElementById('floating-vision-panel');
        this.modelToggle = document.getElementById('vision-model-toggle');
        this.rescanButton = document.getElementById('vision-rescan');
        this.disconnectButton = document.getElementById('vision-disconnect');
        this.deviceSelect = document.getElementById('vision-device-select');
        this.statusElement = document.getElementById('vision-camera-status');
        this.modelStatus = document.getElementById('vision-model-status');
        this.image = document.getElementById('vision-camera-image');
        this.placeholder = document.getElementById('vision-camera-placeholder');
        this.cameraGeometry = null;
        this.cameraMesh = null;
        this.loadingModel = null;
        this.statusTimer = null;
        this.connected = false;
        this.panelOpen = false;
        this.autoRecover = false;
        this.busy = false;
        this.nextRecoveryAt = 0;
        this.streamMode = null;
        this.setup();
    }

    t(key, fallback) {
        return window.i18n?.t(key) || fallback;
    }

    setup() {
        this.button?.addEventListener('click', () => this.togglePanel());
        this.panel?.querySelector('.panel-close-btn')?.addEventListener('click', () => this.hidePanel());
        this.modelToggle?.addEventListener('change', () => this.setModelVisible(this.modelToggle.checked));
        this.rescanButton?.addEventListener('click', () => {
            this.autoRecover = true;
            this.scanAndConnect(true);
        });
        this.deviceSelect?.addEventListener('change', () => {
            if (this.deviceSelect.value) this.connect(this.deviceSelect.value);
        });
        this.disconnectButton?.addEventListener('click', () => this.disconnect());
        window.addEventListener('pagehide', () => {
            if (this.connected) navigator.sendBeacon('/api/vision/camera/disconnect');
        });
        this.renderStatus({ state: 'disconnected', connected: false });
    }

    togglePanel() {
        if (this.panelManager.isPanelVisible('floating-vision-panel')) this.hidePanel();
        else {
            this.panelManager.showPanel('floating-vision-panel');
            this.panelOpen = true;
            this.autoRecover = true;
            this.button?.classList.add('active');
            this.button?.setAttribute('aria-expanded', 'true');
            this.startMonitoring();
            this.scanAndConnect();
        }
    }

    hidePanel() {
        this.panelManager.hidePanel('floating-vision-panel');
        this.panelOpen = false;
        this.button?.classList.remove('active');
        this.button?.setAttribute('aria-expanded', 'false');
        if (this.statusTimer) window.clearInterval(this.statusTimer);
        this.statusTimer = null;
    }

    async loadCameraGeometry() {
        if (this.cameraGeometry) return this.cameraGeometry;
        if (this.loadingModel) return this.loadingModel;
        this.modelStatus.textContent = this.t('visionModelLoading', 'Loading camera model…');
        this.loadingModel = (async () => {
            const response = await fetch('/api/vision/model/camera.stl', { cache: 'no-store' });
            if (!response.ok) throw new Error(await response.text() || `HTTP ${response.status}`);
            const { STLLoader } = await import('three/examples/jsm/loaders/STLLoader.js');
            const geometry = new STLLoader().parse(await response.arrayBuffer());
            geometry.computeVertexNormals();
            this.cameraGeometry = geometry;
            return geometry;
        })().finally(() => { this.loadingModel = null; });
        return this.loadingModel;
    }

    attachCameraModel() {
        if (!this.cameraGeometry || !this.app.currentModel) return false;
        const frame = this.app.currentModel.links?.get('camera_link')?.threeObject;
        if (!frame) return false;
        this.removeCameraModel();
        const material = new THREE.MeshPhongMaterial({ color: 0x151a20, shininess: 38 });
        this.cameraMesh = new THREE.Mesh(this.cameraGeometry, material);
        this.cameraMesh.name = 'Gemini Pro Plus camera';
        this.cameraMesh.castShadow = true;
        this.cameraMesh.receiveShadow = true;
        frame.add(this.cameraMesh);
        this.app.sceneManager.redraw();
        return true;
    }

    removeCameraModel() {
        if (!this.cameraMesh) return;
        this.cameraMesh.removeFromParent();
        this.cameraMesh.material?.dispose();
        this.cameraMesh = null;
        this.app.sceneManager.redraw();
    }

    async setModelVisible(visible) {
        if (!visible) {
            this.removeCameraModel();
            this.modelStatus.textContent = this.t('visionModelOff', '3D camera model is off');
            return;
        }
        try {
            await this.loadCameraGeometry();
            if (!this.modelToggle.checked) return;
            if (!this.attachCameraModel()) throw new Error(this.t('visionModelFrameMissing', 'Camera mount frame is unavailable'));
            this.modelStatus.textContent = this.t('visionModelOn', '3D camera model loaded');
        } catch (error) {
            this.modelToggle.checked = false;
            this.modelStatus.textContent = `${this.t('visionModelFailed', 'Camera model failed')}: ${error.message}`;
        }
    }

    onModelLoaded() {
        this.removeCameraModel();
        if (this.modelToggle?.checked && this.cameraGeometry) this.attachCameraModel();
    }

    async request(path, options = {}) {
        const response = await fetch(path, {
            ...options,
            headers: { 'Content-Type': 'application/json', ...(options.headers || {}) },
        });
        const data = await response.json().catch(() => ({}));
        if (!response.ok) throw new Error(data.detail || `HTTP ${response.status}`);
        return data;
    }

    setStateLabel(key, fallback, detail = '') {
        this.statusElement.dataset.i18n = key;
        this.statusElement.textContent = `${this.t(key, fallback)}${detail ? ` · ${detail}` : ''}`;
    }

    renderStatus(status) {
        const streamMode = status.previewing
            ? (status.state === 'demo' ? 'demo' : 'camera')
            : null;
        if (streamMode !== this.streamMode) {
            // The server-side MJPEG producer changes when the Demo takes or
            // releases the camera.  Reopen the same URL so a browser does not
            // remain attached to the completed previous generator.
            this.image.removeAttribute('src');
            this.streamMode = streamMode;
        }
        this.connected = Boolean(status.connected);
        this.rescanButton.disabled = this.busy || status.state === 'connecting';
        this.disconnectButton.disabled = !this.connected;
        if (status.state === 'scanning') this.setStateLabel('visionScanning', 'Scanning for cameras…');
        else if (status.state === 'selection_required') this.setStateLabel('visionSelectDevice', 'Multiple matching cameras found; select one');
        else if (status.state === 'connecting') this.setStateLabel('visionConnecting', 'Connecting…');
        else if (status.state === 'previewing') this.setStateLabel('visionPreviewing', 'Live color preview', status.device || '');
        else if (status.state === 'demo') this.setStateLabel(
            'visionPreviewing', 'Live color preview',
            [status.device, status.demo_stage].filter(Boolean).join(' · '),
        );
        else if (status.state === 'failed') this.setStateLabel('visionFailed', 'Connection failed', status.error || '');
        else this.setStateLabel('visionDisconnected', 'Camera disconnected');
        if (!status.previewing) {
            this.image.removeAttribute('src');
            this.image.hidden = true;
            this.placeholder.hidden = false;
        }
    }

    ensureStream() {
        if (!this.image.getAttribute('src')) this.image.src = `/api/vision/camera/stream?t=${Date.now()}`;
        this.image.hidden = false;
        this.placeholder.hidden = true;
    }

    showDeviceChoices(devices) {
        this.deviceSelect.replaceChildren();
        const prompt = document.createElement('option');
        prompt.value = '';
        prompt.textContent = this.t('visionSelectDevice', 'Select the camera mounted on the robot');
        this.deviceSelect.append(prompt);
        for (const device of devices) {
            const option = document.createElement('option');
            option.value = device.id;
            option.textContent = device.accessible ? device.label : `${device.label} — ${device.error}`;
            option.disabled = !device.accessible;
            this.deviceSelect.append(option);
        }
        this.deviceSelect.hidden = false;
    }

    async scanAndConnect(force = false) {
        if (!this.panelOpen || this.busy) return;
        this.busy = true;
        this.renderStatus({ state: 'scanning', connected: this.connected, previewing: false });
        try {
            // "Rescan" is an explicit reconnect operation.  Always tear down
            // the old helper first so a live-but-stale process or a vanished
            // /dev/v4l/by-id path cannot be returned as the current camera.
            if (force) {
                await this.request('/api/vision/camera/disconnect', {
                    method: 'POST', body: '{}',
                });
                this.image.removeAttribute('src');
            }
            const scan = await this.request('/api/vision/camera/devices');
            const current = await this.request('/api/vision/camera/status');
            if (current.previewing && !force) {
                this.deviceSelect.hidden = true;
                this.renderStatus(current);
                this.ensureStream();
                return;
            }
            if (!scan.devices?.length) throw new Error(scan.error || 'No matching camera found');
            const remembered = current.selected_device;
            const selected = scan.devices.find(device => device.id === remembered);
            if (scan.devices.length > 1 && !selected) {
                this.showDeviceChoices(scan.devices);
                this.renderStatus({ state: 'selection_required', connected: false, previewing: false });
                return;
            }
            this.deviceSelect.hidden = true;
            await this.connect((selected || scan.devices[0]).id, true);
        } catch (error) {
            this.renderStatus({ state: 'failed', connected: false, error: error.message });
            this.nextRecoveryAt = Date.now() + 2000;
        } finally {
            this.busy = false;
            this.rescanButton.disabled = false;
        }
    }

    async connect(device, nested = false) {
        if (!nested && this.busy) return;
        if (!nested) this.busy = true;
        this.renderStatus({ state: 'connecting', connected: false, previewing: false });
        try {
            const status = await this.request('/api/vision/camera/connect', {
                method: 'POST', body: JSON.stringify({ device }),
            });
            this.deviceSelect.hidden = true;
            this.renderStatus(status);
            this.ensureStream();
        } catch (error) {
            this.renderStatus({ state: 'failed', connected: false, error: error.message });
            this.nextRecoveryAt = Date.now() + 2000;
        } finally {
            if (!nested) this.busy = false;
        }
    }

    startMonitoring() {
        if (this.statusTimer) window.clearInterval(this.statusTimer);
        this.statusTimer = window.setInterval(() => this.refreshStatus(), 1000);
    }

    async refreshStatus() {
        try {
            const status = await this.request('/api/vision/camera/status');
            this.renderStatus(status);
            if (status.previewing) this.ensureStream();
            else if (this.panelOpen && this.autoRecover && Date.now() >= this.nextRecoveryAt) {
                this.nextRecoveryAt = Date.now() + 2000;
                this.scanAndConnect();
            }
        } catch (error) {
            this.renderStatus({ state: 'failed', connected: false, error: error.message });
        }
    }

    async disconnect() {
        this.autoRecover = false;
        try {
            const status = await this.request('/api/vision/camera/disconnect', { method: 'POST', body: '{}' });
            this.renderStatus(status);
        } catch (error) {
            this.renderStatus({ state: 'failed', connected: false, error: error.message });
        } finally { this.deviceSelect.hidden = true; }
    }
}
