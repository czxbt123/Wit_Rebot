/**
 * Digital Twin - Main Application Entry Point
 * Cartesian impedance visualization with force/torque 3D arrows
 */
import * as THREE from 'three';
import * as d3 from 'd3';
import { SceneManager } from './renderer/SceneManager.js';
import { TcpGizmo } from './renderer/TcpGizmo.js';
import { prepareRobotCollisionMeshes } from './robot/ModelGround.js';
import { UIController } from './ui/UIController.js';
import { FileHandler } from './controllers/FileHandler.js';
import { JointControlsUI } from './ui/JointControlsUI.js';
import { PanelManager } from './ui/PanelManager.js';
import { FileTreeView } from './views/FileTreeView.js';
import { ModelGraphView } from './views/ModelGraphView.js';
import { MeasurementController } from './controllers/MeasurementController.js';
import { i18n } from './utils/i18n.js';
import { getFileDisplayType, normalizePath } from './utils/FileUtils.js';
import { RobotConnection, robotConnection } from './robot/RobotConnection.js';
import { ConnectionUI } from './ui/ConnectionUI.js';
import { RobotStatusLog } from './ui/RobotStatusLog.js';
import { TeachingUI } from './ui/TeachingUI.js';
import { SdkUI } from './ui/SdkUI.js';
import { RosMirrorFeedback } from './robot/RosMirrorFeedback.js';
import { findParentJoint } from './utils/JointDragControls.js';

const SCENE_FRAME_STEP = 0.002;
const TCP_KEY_SPEED = SCENE_FRAME_STEP / 0.06;
const TCP_KEY_MAX_DT = 0.05;
const TCP_PREVIEW_LINEAR_STEP = 0.030;
const TCP_PREVIEW_JOINT_TRAVEL = Math.PI / 30;
const TCP_GIZMO_JOINT_TRAVEL = Math.PI / 9;
const WORKPIECE_JOG_CLEARANCE = 0.035;
const WORKPIECE_JOG_TRAVEL = 0.008;
const TCP_PREVIEW_RETRY_BUDGET_MS = 8;
const TCP_PREVIEW_MIN_STEP_SCALE = 1 / 32;
// IK and swept-mesh collision checks run on the browser main thread.  Running
// them at the display refresh rate starves pointer and render events on large
// meshes. Keep accepting only the newest pointer pose, but solve at 100 Hz so
// TCP dragging remains responsive without accumulating stale pointer events.
const TCP_PREVIEW_INTERVAL_MS = 1000 / 100;
const ARM_JOINTS = Array.from({ length: 6 }, (_, index) => `joint${index + 1}`);
const ARM_JOINT_NAMES = new Set(ARM_JOINTS);

window.d3 = d3;
window.i18n = i18n;

class DigitalTwinApp {
    constructor() {
        this.sceneManager = null;
        this.uiController = null;
        this.fileHandler = null;
        this.jointControlsUI = null;
        this.panelManager = null;
        this.fileTreeView = null;
        this.modelGraphView = null;
        this.measurementController = null;
        this.currentModel = null;
        this.currentModelFile = null;
        this.partOpenRequest = 0;
        this.partSelectionTimer = null;
        this.angleUnit = 'rad';
        this.sceneControlMode = 'joint';
        this.selectedJoint = null;
        this.selectedJointFrame = null;
        this.selectedFrameAxis = null;
        this.selectedFrameOperation = 'translate';
        this.sceneTcp = null;
        this.tcpFeedbackProbes = new Map();
        this.tcpTargetPreviewActive = false;
        this.pendingTcpDrag = null;
        this.tcpDragMoved = false;
        this.selectedJointPosition = new THREE.Vector3();
        this.fpsValue = null;
        this.fpsSampleStart = null;
        this.fpsFrameCount = 0;
        this.rosMirrorFeedback = new RosMirrorFeedback();

        // Robot connection
        this.robotConnection = robotConnection;
        this.connectionUI = null;
        this.teachingUI = null;
        this.sdkUI = null;
        this.robotConfig = null;
        this.isConnectedMode = false;
        this.pendingRobotState = null;
        this.endEffectorOffset = 0.07;  // Backend FK display offset; marker uses configured end_effector_link.
        this.endEffectorMarker = null;  // Red dot showing actual end effector position
        this.arrowOffset = new THREE.Vector3(0, 0, 0);

        // Force/torque 3D arrows (custom cylinder+cone for thick lines)
        this.forceArrow = null;
        this.torqueArrow = null;
        this.FORCE_SCALE = 5e-3;   // 10N → 50mm arrow
        this.TORQUE_SCALE = 1e-3;  // 4Nm → 4mm arrow
        this.FORCE_THRESHOLD = 0.5;
        this.TORQUE_THRESHOLD = 0.1;
        this.SHAFT_RADIUS = 0.005;  // 5mm thick shaft
        this.HEAD_LENGTH = 0.020;   // 20mm cone head
        this.HEAD_RADIUS = 0.010;   // 10mm cone radius
    }

    async init() {
        try {
            // Initialize i18n
            i18n.init();

            // Initialize scene manager
            const canvas = document.getElementById('canvas');
            if (!canvas) {
                console.error('Canvas element not found');
                return;
            }

            this.sceneManager = new SceneManager(canvas);
            window.sceneManager = this.sceneManager;

            // Initialize file handler
            this.fileHandler = new FileHandler();
            this.fileHandler.setupFileDrop();

            this.fileHandler.onFilesLoaded = (files) => {
                if (this.fileTreeView) {
                    this.fileTreeView.updateFileTree(files, this.fileHandler.getFileMap());
                }
            };

            this.fileHandler.onModelLoaded = (model, file, isMesh = false) => {
                this.handleModelLoaded(model, file, isMesh);
            };

            // Initialize joint controls UI with robot connection support
            this.jointControlsUI = new JointControlsUI(this.sceneManager);
            this.jointControlsUI.setRobotConnection(this.robotConnection);

            // Official Panthera Host structure graph, hosted inside the local
            // Motion Studio shell and fed by the locally served URDF.
            this.modelGraphView = new ModelGraphView(this.sceneManager);

            // Initialize file tree view
            this.fileTreeView = new FileTreeView();
            this.fileTreeView.onFileSelect = (fileInfo) => this.selectStructureFile(fileInfo);
            this.fileTreeView.onFileOpen = (fileInfo) => this.openStructureFile(fileInfo);
            this.fileTreeView.updateFileTree([], new Map());

            // Initialize panel manager
            this.panelManager = new PanelManager();
            this.panelManager.initAllPanels();
            this.panelManager.setModelGraphView(this.modelGraphView);

            // Initialize UI controller
            this.uiController = new UIController(this.sceneManager);
            this.uiController.setupAll({
                onAngleUnitChanged: (unit) => this.handleAngleUnitChanged(unit),
                onIgnoreLimitsChanged: (ignore) => this.handleIgnoreLimitsChanged(ignore),
                onLanguageChanged: (lang) => this.handleLanguageChanged(lang),
                onAxesModeChanged: (enabled) => this.setSceneControlMode(enabled ? 'gizmo' : 'joint'),
                onResetJoints: () => this.handleResetJoints(),
                onHomeJoints: () => this.handleHomeJoints(),
                onSetMotorZero: () => this.handleSetMotorZero()
            });

            this.measurementController = new MeasurementController(this.sceneManager);
            this.modelGraphView.setMeasurementController(this.measurementController);
            this.sceneManager.onMeasurementUpdate = () => {
                this.measurementController?.updateMeasurement();
            };

            // Set joint drag update callback
            // In connected mode: read-only, don't send commands
            this.sceneManager.onJointDragUpdate = (joint, angle, model) => {
                if (this.sceneManager.axesManager.showAxesEnabled || this.jointControlsUI.motionAnimationFrame !== null) return true;
                if (this.isConnectedMode && this.robotConnection && this.robotConnection.isConnected()) {
                    return true;  // Indicate connected - prevent local visualization update
                }
                return this.jointControlsUI.checkOfflineDrag(model, joint, angle);
            };
            this.sceneManager.onJointDragStart = () => {
                this.tcpKeyHold = null;
                this.tcpPreviewFailure = null;
            };
            this.sceneManager.onJointDragEnd = () => {
                this.finishTcpDrag();
                this.stopTcpLiveFollow(false);
                this.jointControlsUI.endOfflineDrag();
            };
            this.sceneManager.onJointSelected = (joint, frame, axis, operation) => {
                if (this.sceneControlMode === 'gizmo') {
                    if (joint?.type === 'revolute' &&
                        ARM_JOINT_NAMES.has(joint.name) && joint !== this.selectedJoint) {
                        this.finishGizmoDrags();
                        this.gizmoJointName = joint.name;
                        this.selectSceneJoint(joint, joint.threeObject);
                        this.updateGizmoJointLabel();
                        this.setGizmoStatus('gizmoReady');
                    }
                    return;
                }
                if (this.sceneControlMode === 'tcp' && frame !== this.sceneTcp?.frame) return;
                this.selectSceneJoint(joint, frame, axis, operation);
            };
            this.sceneManager.isTcpAxis = (frame) => this.sceneControlMode === 'tcp' && frame === this.sceneTcp?.frame;
            this.sceneManager.onTcpPositionDrag = (frame, target) => {
                if (!this.canPreviewTcpDrag(frame)) return;
                const drag = this.pendingTcpDrag ??= { frame, offset: new THREE.Vector3() };
                drag.target = target;
            };
            this.setupSceneJointControls();
            this.setupTcpGizmo(canvas);

            // Setup canvas click handler
            this.setupCanvasClickHandler(canvas);

            // Initialize connection UI
            this.robotStatusLog = new RobotStatusLog(this.panelManager);
            this.connectionUI = new ConnectionUI(this.robotConnection, this.panelManager);
            this.connectionUI.onError = (message) => this.robotStatusLog.add('robotLogError', message);
            this.connectionUI.createUI();
            this.sdkUI = new SdkUI(this.panelManager, this.robotConnection);
            this.teachingUI = new TeachingUI(
                this.robotConnection,
                this.panelManager,
                () => this.jointControlsUI.getTeachingTargetPositions(this.currentModel),
                this.sdkUI,
            );
            this.setupWorkspaceControls();

            this.connectionUI.onModeChanged = (mode) => {
                this.jointControlsUI.setControlMode(mode);
            };

            // Setup robot connection callbacks
            this.setupRobotConnectionCallbacks();

            // The offline view sleeps until input or a scene change needs another frame.
            this.fpsValue = document.getElementById('fps-value');
            document.addEventListener('visibilitychange', () => {
                this.fpsSampleStart = null;
                this.fpsFrameCount = 0;
                if (this.fpsValue) this.fpsValue.textContent = '—';
                if (!document.hidden) this.requestFrame();
            });
            this.sceneManager.onRedraw = () => this.requestFrame();
            setInterval(() => this.refreshPanels(), 100);
            this.requestFrame();

            console.log('[DigitalTwin] Application initialized');

            // Auto-load default URDF from arm_description folder
            this.loadDefaultURDF();

        } catch (error) {
            console.error('Initialization error:', error);
        }
    }

    /**
     * Load default URDF from arm_description folder
     */
    async loadDefaultURDF() {
        try {
            const response = await fetch('/api/arm_description_files');
            if (!response.ok) {
                console.log('[DigitalTwin] No default URDF available (backend not running or arm_description not found)');
                return;
            }

            const data = await response.json();
            if (!data.success || !data.files) {
                console.log('[DigitalTwin] No files found in arm_description');
                return;
            }

            console.log('[DigitalTwin] Loading default URDF from arm_description...');
            await this.fileHandler.loadFromServer(data.base_url, data.files);

        } catch (error) {
            console.log('[DigitalTwin] Default URDF not loaded:', error.message);
        }
    }

    /**
     * Setup robot connection callbacks
     */
    setupRobotConnectionCallbacks() {
        this.connectionUI.onRosStatus = (status) => {
            this.jointControlsUI.updateSendButtonState();
            if (status?.feedback_stale || !status?.feedback_valid) this.rosMirrorFeedback.freezeAtLatest();
            this.updateTcpFollowUi();
            this.teachingUI?.updateConnection(status);
        };
        // On connection established
        this.connectionUI.onConnect = (config) => {
            this.sceneManager.materialScene.release();
            this.robotStatusLog.connectionChanged(true);
            console.log('[DigitalTwin] Robot connected:', config);
            this.robotConfig = config;
            this.isConnectedMode = true;
            this.requestFrame();
            this.endEffectorOffset = config.end_effector_offset || 0;
            this.sdkUI?.updateConnection();

            // Enable connected mode in joint controls
            this.jointControlsUI.setConnectedMode(true, this.robotConnection.supports('zero_all'));
            this.jointControlsUI.setControlMode(config.control_mode || this.robotConnection.getMode());

            // If model loaded, sync joint configuration
            if (this.currentModel) {
                this.jointControlsUI.setupJointControls(this.currentModel, config);
            }

        };

        // On disconnection
        this.connectionUI.onDisconnect = () => {
            this.robotStatusLog.connectionChanged(false);
            console.log('[DigitalTwin] Robot disconnected');
            this.robotConfig = null;
            this.isConnectedMode = false;
            this.pendingRobotState = null;
            this.rosMirrorFeedback?.clear();
            this.tcpTargetPreviewActive = false;
            this.tcpFeedbackProbes?.clear();
            this.stopTcpLiveFollow(true);
            this.teachingUI?.updateConnection();
            this.sdkUI?.updateConnection();

            // Disable connected mode
            this.jointControlsUI.setConnectedMode(false);
            this.jointControlsUI.setControlMode('position');

            this.clearExternalWrench();
        };

        this.robotConnection.onStateUpdate = (state) => {
            if (this.robotConnection.isConnected()) {
                this.pendingRobotState = state;
                this.requestFrame();
                if (this.robotConnection.isRosMirrorEnabled()) {
                    this.rosMirrorFeedback.push(state, performance.now());
                }
            }
        };
    }

    flushRobotState() {
        if (!this.pendingRobotState || !this.isConnectedMode || !this.robotConnection.isConnected()) return;
        const state = this.pendingRobotState;
        this.pendingRobotState = null;
        // A TCP preview owns the model only while an unsent arm target still
        // exists.  Once Send succeeds (or the preview is cleared), immediately
        // resume rendering measured feedback; otherwise the robot can appear
        // frozen and teaching no longer looks like live hardware following.
        if (this.tcpTargetPreviewActive && !this.jointControlsUI.hasPendingArmTargets()) {
            this.tcpTargetPreviewActive = false;
        }
        this.robotStatusLog.sampleHardware(this.robotConnection.motors);
        if (this.currentModel) this.jointControlsUI.updateFromRobotState(state, {
            updateModel: !this.robotConnection.isRosMirrorEnabled() && !this.tcpTargetPreviewActive,
        });
        if (state.control_mode === 'impedance' && state.external_wrench) {
            this.updateExternalWrench(state.external_wrench);
        } else {
            this.clearExternalWrench();
        }
    }

    flushRosMirrorPose(timestamp) {
        if (!this.currentModel || !this.robotConnection.isRosMirrorEnabled() || this.tcpTargetPreviewActive) return;
        const pose = this.rosMirrorFeedback.sample(timestamp);
        if (!pose) return;
        const started = performance.now();
        this.jointControlsUI.updateModelFromRobotState(pose);
        this.rosMirrorFeedback.recordModelCost(performance.now() - started);
    }

    /**
     * Handle model loaded
     */
    handleModelLoaded(model, file, isMesh = false) {
        this.exitPartObservation();
        this.tcpDataOpen = false;
        this.setSceneControlMode('joint');
        this.gizmoJointName = null;
        this.tcpKeyboardAxis = null;
        // Clear old model
        if (this.currentModel) {
            this.sceneManager.removeModel(this.currentModel);
            this.currentModel = null;
        }

        this.currentModel = model;
        this.tcpFeedbackProbes.clear();
        this.tcpTargetPreviewActive = false;

        // Add to scene
        this.sceneManager.addModel(model);
        this.jointControlsUI.clearOfflineFrameProbe();
        const tcp = model.links?.get('tcp_link');
        const tcpJoint = findParentJoint(tcp, model);
        const hasArm = ARM_JOINTS.every(name => model.joints.get(name)?.type === 'revolute');
        const jointLimits = new Map(ARM_JOINTS.map(name => [name, { ...model.joints.get(name)?.limits }]));
        this.sceneTcp = tcpJoint ? { frame: tcp.threeObject, joint: tcpJoint, hasArm, jointLimits } : null;
        this.gizmoCollisionMeshes = hasArm && this.sceneTcp ? { pending: true } : null;
        if (this.gizmoCollisionMeshes) {
            const preparation = this.gizmoCollisionMeshes;
            prepareRobotCollisionMeshes(model).catch(error => {
                console.warn('TCP collision cache will be built on demand', error);
            }).finally(() => { preparation.pending = false; });
        }
        this.updateSceneTcpControl();

        // Hide drop zone
        const dropZone = document.getElementById('drop-zone');
        if (dropZone) {
            dropZone.classList.remove('show');
            dropZone.classList.remove('drag-over');
        }

        if (!isMesh) {
            // Normal model
            this.sceneManager.setGroundVisible(true);

            // Setup joint controls with robot config if connected
            if (this.isConnectedMode && this.robotConfig) {
                this.jointControlsUI.setupJointControls(model, this.robotConfig);
            } else {
                this.jointControlsUI.setupJointControls(model);
            }

            // Create end effector marker (small red dot at tool tip)
            this.createEndEffectorMarker();

            this.modelGraphView?.drawModelGraph(model);

            const jointsPanel = document.getElementById('joints-panel');
            if (jointsPanel) jointsPanel.style.display = 'block';

        } else {
            // Mesh file
            this.sceneManager.setGroundVisible(false);

            if (this.modelGraphView) {
                d3.select('#model-graph-svg').selectAll('*:not(defs)').remove();
                document.getElementById('graph-empty-state')?.classList.remove('hidden');
            }

            // Clear joint controls
            const jointContainer = document.getElementById('joint-controls');
            if (jointContainer) {
                jointContainer.innerHTML = '';
                const emptyState = document.createElement('div');
                emptyState.className = 'empty-state';
                emptyState.textContent = window.i18n?.t('noModel') || 'No model loaded';
                jointContainer.appendChild(emptyState);
            }

            const jointsPanel = document.getElementById('joints-panel');
            if (jointsPanel) jointsPanel.style.display = 'none';

        }

        // Update file tree
        if (this.fileTreeView && !this._isReloading) {
            this.fileTreeView.updateFileTree(
                this.fileHandler.getAvailableModels(),
                this.fileHandler.getFileMap(),
                true
            );
            this.fileTreeView.expandAndScrollToFile(file, this.fileHandler.getFileMap());
        }

        // Update model info
        this.updateModelInfo(model, file);

        // Render
        this.sceneManager.redraw();
        this.sceneManager.render();
    }

    /**
     * Setup canvas click handler
     */
    setupCanvasClickHandler(canvas) {
        let mouseDownPos = null;
        let mouseDownTime = 0;

        canvas.addEventListener('mousedown', (event) => {
            if (event.button === 0) {
                mouseDownPos = { x: event.clientX, y: event.clientY };
                mouseDownTime = Date.now();
            }
        }, true);

        canvas.addEventListener('mouseup', (event) => {
            if (event.button !== 0 || !this.sceneManager || !mouseDownPos || this.sceneManager.partPreview) return;

            const dx = event.clientX - mouseDownPos.x;
            const dy = event.clientY - mouseDownPos.y;
            const distance = Math.sqrt(dx * dx + dy * dy);
            const duration = Date.now() - mouseDownTime;

            if (distance < 5 && duration < 300) {
                const raycaster = new THREE.Raycaster();
                const mouse = new THREE.Vector2();

                const rect = canvas.getBoundingClientRect();
                mouse.x = ((event.clientX - rect.left) / rect.width) * 2 - 1;
                mouse.y = -((event.clientY - rect.top) / rect.height) * 2 + 1;

                raycaster.setFromCamera(mouse, this.sceneManager.camera);
                const intersects = raycaster.intersectObjects(this.sceneManager.scene.children, true);

                const modelIntersects = intersects.filter(intersect => {
                    const obj = intersect.object;
                    let current = obj;
                    while (current) {
                        const name = current.name || '';
                        if (name.includes('jointAxis') || name.includes('helper') ||
                            name.includes('grid') || name.includes('Ground') ||
                            name === 'groundPlane') {
                            return false;
                        }
                        current = current.parent;
                    }
                    return obj.isMesh && obj.visible;
                });

                if (modelIntersects.length === 0) {
                    this.sceneManager.selectFileLink(null);

                }
            }

            mouseDownPos = null;
        }, true);
    }

    updateTcpData() {
        if (!this.tcpDataPanel || this.tcpDataPanel.classList.contains('hidden')) return;
        const connected = this.robotConnection.isConnected();
        const state = this.robotConnection.getState();
        const measured = state?.measured_positions ?? state?.positions;
        const fresh = connected && this.robotConnection.hasValidFeedback() &&
            Array.isArray(measured) && measured.length === ARM_JOINTS.length && measured.every(Number.isFinite) &&
            (!Number.isFinite(state.feedback_age_ms) || state.feedback_age_ms <= 1000) &&
            Date.now() / 1000 - state.timestamp <= 1;
        let actualPose = fresh ? this.getTcpPoseForJointPositions(measured, 'actual') : null;
        let targetPose;
        if (connected) {
            const targetPositions = fresh ? [...measured] : null;
            if (targetPositions) {
                for (const [index, value] of this.jointControlsUI.pendingJointValues) {
                    if (index >= 0 && index < ARM_JOINTS.length && Number.isFinite(value)) targetPositions[index] = value;
                }
                targetPose = this.getTcpPoseForJointPositions(targetPositions, 'target');
            }
            if (this.tcpTargetPreviewActive && !this.jointControlsUI.hasPendingArmTargets()) {
                this.tcpTargetPreviewActive = false;
            }
        } else {
            targetPose = this.getModelTcpPose();
        }
        const toEuler = pose => {
            if (!pose) return null;
            const orientation = new THREE.Quaternion().fromArray(pose.quaternion);
            const { x, y, z } = new THREE.Euler().setFromQuaternion(orientation, 'ZYX');
            return [x, y, z].map(THREE.MathUtils.radToDeg);
        };
        const write = (ids, vector, precision) => ids.forEach((id, index) => {
            const field = document.getElementById(id);
            const value = vector ? vector[index].toFixed(precision) : '—';
            if (field.textContent !== value) field.textContent = value;
        });
        write(['fk-actual-pos-x', 'fk-actual-pos-y', 'fk-actual-pos-z'], actualPose?.position, 4);
        write(['fk-actual-roll', 'fk-actual-pitch', 'fk-actual-yaw'], toEuler(actualPose), 2);
        write(['fk-target-pos-x', 'fk-target-pos-y', 'fk-target-pos-z'], targetPose?.position, 4);
        write(['fk-target-roll', 'fk-target-pitch', 'fk-target-yaw'], toEuler(targetPose), 2);
        if (this.tcpActualPoseGroup.hidden === connected) this.tcpActualPoseGroup.hidden = !connected;
        const title = this.tcpTargetPoseGroup.querySelector(':scope > .fk-section-title');
        const titleKey = connected ? 'tcpTargetPose' : 'tcpModelPose';
        if (title.dataset.i18n !== titleKey) title.dataset.i18n = titleKey;
        const titleText = i18n.t(titleKey);
        if (title.textContent !== titleText) title.textContent = titleText;
        if (this.tcpExecuteButton.hidden === connected) this.tcpExecuteButton.hidden = !connected;
        const executeDisabled = this.robotConnection.rosFollowEnabled ||
            !this.jointControlsUI.canExecutePendingArm();
        if (this.tcpExecuteButton.disabled !== executeDisabled) this.tcpExecuteButton.disabled = executeDisabled;
        this.updateTcpFollowUi();
        const dragKey = this.gizmoTcpFrame?.value === 'tcp-tool' ? 'tcpDragReferenceTool' : 'tcpDragReferenceBase';
        if (this.tcpDragReference.dataset.i18n !== dragKey) {
            this.tcpDragReference.dataset.i18n = dragKey;
            this.tcpDragReference.textContent = i18n.t(dragKey);
        }
        const hardwareReady = this.robotConnection.connectionType === 'witd'
            ? this.robotConnection.hasValidDirectFeedback()
            : Boolean(this.robotConnection.rosStatus?.hardware_ready);
        const key = !connected ? 'tcpOfflinePose' : !actualPose ? 'tcpWaitingPose'
            : hardwareReady ? 'tcpLivePose' : 'tcpRosPoseUnconfirmed';
        if (this.tcpDataStatus.dataset.i18n !== key) {
            this.tcpDataStatus.dataset.i18n = key;
            this.tcpDataStatus.textContent = i18n.t(key);
            this.tcpDataStatusDot.classList.toggle('connected', connected && Boolean(actualPose));
        }
        if (!fresh) this.clearExternalWrench();
    }

    // ========== External Wrench Visualization ==========

    /**
     * Clear external wrench display and hide arrows
     */
    clearExternalWrench() {
        this.displayedWrench = null;
        ['fk-force-x','fk-force-y','fk-force-z','fk-force-mag'].forEach(id => {
            const el = document.getElementById(id); if (el && el.textContent !== '—') el.textContent = '—';
        });
        ['fk-torque-x','fk-torque-y','fk-torque-z','fk-torque-mag'].forEach(id => {
            const el = document.getElementById(id); if (el && el.textContent !== '—') el.textContent = '—';
        });
        for (const arrow of [this.forceArrow, this.torqueArrow]) {
            if (!arrow?.visible) continue;
            arrow.visible = false;
            this.sceneManager.redraw();
        }
    }

    /**
     * Process external wrench data: update display + 3D arrows
     * @param {number[]} wrench - [Fx, Fy, Fz, Mx, My, Mz]
     */
    updateExternalWrench(wrench) {
        if (!wrench || wrench.length < 6) return;
        if (this.displayedWrench?.every((value, index) => value === wrench[index])) return;
        this.displayedWrench = wrench.slice(0, 6);

        const [Fx, Fy, Fz, Mx, My, Mz] = wrench;
        const forceMag = Math.sqrt(Fx * Fx + Fy * Fy + Fz * Fz);
        const torqueMag = Math.sqrt(Mx * Mx + My * My + Mz * Mz);

        // Update numeric displays
        this.updateForceDisplay(Fx, Fy, Fz, forceMag);
        this.updateTorqueDisplay(Mx, My, Mz, torqueMag);

        // Update 3D arrows
        this.updateForceArrow(Fx, Fy, Fz, forceMag);
        this.updateTorqueArrow(Mx, My, Mz, torqueMag);
        this.sceneManager.redraw();
    }

    /**
     * Update force values in FK panel with color coding
     */
    updateForceDisplay(Fx, Fy, Fz, mag) {
        const elFx = document.getElementById('fk-force-x');
        const elFy = document.getElementById('fk-force-y');
        const elFz = document.getElementById('fk-force-z');
        const elMag = document.getElementById('fk-force-mag');

        if (elFx) elFx.textContent = Fx.toFixed(2);
        if (elFy) elFy.textContent = Fy.toFixed(2);
        if (elFz) elFz.textContent = Fz.toFixed(2);
        if (elMag) elMag.textContent = mag.toFixed(2);

        // Color coding based on magnitude
        const colorClass = mag < 2 ? 'force-low' : mag < 5 ? 'force-med' : 'force-high';
        [elFx, elFy, elFz, elMag].forEach(el => {
            if (el) {
                el.classList.remove('force-low', 'force-med', 'force-high');
                el.classList.add(colorClass);
            }
        });
    }

    /**
     * Update torque values in FK panel with color coding
     */
    updateTorqueDisplay(Mx, My, Mz, mag) {
        const elMx = document.getElementById('fk-torque-x');
        const elMy = document.getElementById('fk-torque-y');
        const elMz = document.getElementById('fk-torque-z');
        const elMag = document.getElementById('fk-torque-mag');

        if (elMx) elMx.textContent = Mx.toFixed(2);
        if (elMy) elMy.textContent = My.toFixed(2);
        if (elMz) elMz.textContent = Mz.toFixed(2);
        if (elMag) elMag.textContent = mag.toFixed(2);

        // Color coding based on magnitude
        const colorClass = mag < 0.5 ? 'torque-low' : mag < 2 ? 'torque-med' : 'torque-high';
        [elMx, elMy, elMz, elMag].forEach(el => {
            if (el) {
                el.classList.remove('torque-low', 'torque-med', 'torque-high');
                el.classList.add(colorClass);
            }
        });
    }

    /**
     * Create a custom thick arrow (cylinder shaft + cone head)
     * Default orientation: +Y axis. Use quaternion to point along desired direction.
     */
    _createArrowGroup() {
        const group = new THREE.Group();

        // Shaft: unit-height cylinder, scaled at update time
        const shaftGeo = new THREE.CylinderGeometry(this.SHAFT_RADIUS, this.SHAFT_RADIUS, 1.0, 8);
        const shaftMat = new THREE.MeshBasicMaterial({ depthTest: false, depthWrite: false });
        const shaft = new THREE.Mesh(shaftGeo, shaftMat);
        shaft.renderOrder = 998;
        group.add(shaft);

        // Head: cone
        const headGeo = new THREE.ConeGeometry(this.HEAD_RADIUS, this.HEAD_LENGTH, 8);
        const headMat = new THREE.MeshBasicMaterial({ depthTest: false, depthWrite: false });
        const head = new THREE.Mesh(headGeo, headMat);
        head.renderOrder = 998;
        group.add(head);

        group.renderOrder = 998;
        return group;
    }

    /**
     * Update arrow group properties (direction, length, color)
     * Position is managed by updateEndEffectorMarker() in the animate loop.
     */
    _updateArrowGroup(group, dir, length, colorHex) {
        // Head takes at most 30% of total length, scales down for short arrows
        const headLen = Math.min(this.HEAD_LENGTH, length * 0.3);
        const shaftLength = length - headLen;  // always length*0.7 for small arrows, no clamp needed
        const headScale = headLen / this.HEAD_LENGTH;

        // Shaft: scale Y to desired length, position at half height
        const shaft = group.children[0];
        shaft.scale.y = shaftLength;
        shaft.position.set(0, shaftLength / 2, 0);
        shaft.material.color.setHex(colorHex);

        // Head: scale proportionally + position above shaft
        const head = group.children[1];
        head.scale.set(headScale, headScale, headScale);
        head.position.set(0, shaftLength + headLen / 2, 0);
        head.material.color.setHex(colorHex);

        // Orient group: rotate from +Y to dir
        const quat = new THREE.Quaternion();
        quat.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dir);
        group.quaternion.copy(quat);

        group.visible = true;
    }

    /**
     * Create or update force arrow (orange→red gradient)
     */
    updateForceArrow(Fx, Fy, Fz, mag) {
        if (!this.endEffectorMarker) return;

        if (mag < this.FORCE_THRESHOLD) {
            if (this.forceArrow) this.forceArrow.visible = false;
            return;
        }

        // Robot frame (Z-up) → THREE.js scene (Y-up), negated
        const dir = new THREE.Vector3(-Fx, -Fz, Fy).normalize();
        const length = mag * this.FORCE_SCALE;
        const color = this._lerpColor(0xff8800, 0xff2200, Math.min(mag / 10, 1));

        if (!this.forceArrow) {
            this.forceArrow = this._createArrowGroup();
            this.forceArrow.userData.isForceArrow = true;
            this.sceneManager.scene.add(this.forceArrow);
        }

        this._updateArrowGroup(this.forceArrow, dir, length, color);
    }

    /**
     * Create or update torque arrow (cyan→blue gradient)
     */
    updateTorqueArrow(Mx, My, Mz, mag) {
        if (!this.endEffectorMarker) return;

        if (mag < this.TORQUE_THRESHOLD) {
            if (this.torqueArrow) this.torqueArrow.visible = false;
            return;
        }

        // Robot frame (Z-up) → THREE.js scene (Y-up), negated
        const dir = new THREE.Vector3(-Mx, -Mz, My).normalize();
        const length = mag * this.TORQUE_SCALE;
        const color = this._lerpColor(0x44ddff, 0x2244ff, Math.min(mag / 5, 1));

        if (!this.torqueArrow) {
            this.torqueArrow = this._createArrowGroup();
            this.torqueArrow.userData.isTorqueArrow = true;
            this.sceneManager.scene.add(this.torqueArrow);
        }

        this._updateArrowGroup(this.torqueArrow, dir, length, color);
    }

    /**
     * Linearly interpolate between two hex colors
     */
    _lerpColor(color1, color2, t) {
        const c1 = new THREE.Color(color1);
        const c2 = new THREE.Color(color2);
        c1.lerp(c2, t);
        return c1.getHex();
    }

    // ========== Model Info & Misc ==========

    /**
     * Update model info display
     */
    updateModelInfo(model, file) {
        const statusInfo = document.getElementById('status-info');
        if (!statusInfo || !model) return;
        this.currentModelFile = file;
        const t = (key, fallback) => i18n.t(key) || fallback;

        let info = `<strong>${file.name}</strong><br>`;

        const fileType = file.name.split('.').pop().toLowerCase();
        info += `${t('type', 'Type')}: ${fileType.toUpperCase()}<br>`;

        if (model.links) {
            info += `${t('links', 'Links')}: ${model.links.size}<br>`;
        }

        if (model.joints) {
            const controllableJoints = Array.from(model.joints.values()).filter(j => j.type !== 'fixed').length;
            info += `${t('joints', 'Joints')}: ${model.joints.size} (${controllableJoints} ${t('controllable', 'controllable')})<br>`;
        }

        if (model.constraints && model.constraints.size > 0) {
            info += `<span style="color: #00aaff; font-weight: bold;">${t('constraints', 'Constraints')}: ${model.constraints.size}</span><br>`;
        }

        if (model.rootLink) {
            info += `${t('rootLink', 'Root Link')}: ${model.rootLink}`;
        }

        if (this.isConnectedMode) {
            const mode = this.robotConfig?.demo_mode ? t('demo', 'Demo') : t('live', 'Live');
            info += `<br><span style="color: #00ff88;">${i18n.format('connectedMode', { mode })}</span>`;
        }

        statusInfo.innerHTML = info;
        statusInfo.className = 'success';
    }

    setStructureHint(key) {
        const hint = document.getElementById('model-file-hint');
        hint.dataset.i18n = key;
        hint.textContent = i18n.t(key);
    }

    exitPartObservation() {
        clearTimeout(this.partSelectionTimer);
        this.partSelectionTimer = null;
        this.partOpenRequest++;
        this.sceneManager.hidePartPreview();
        if (this.sceneManager.fileSelectedLink) this.sceneManager.selectFileLink(null);
        this.setStructureHint('modelFileActions');
    }

    selectStructureFile(fileInfo) {
        clearTimeout(this.partSelectionTimer);
        if (this.sceneManager.partPreview) {
            // A double-click can replace the isolated part without flashing the assembly.
            this.partSelectionTimer = setTimeout(() => this.highlightStructureFile(fileInfo), 300);
        } else {
            this.highlightStructureFile(fileInfo);
        }
    }

    highlightStructureFile(fileInfo) {
        this.exitPartObservation();
        if (getFileDisplayType(fileInfo.ext) !== 'mesh') return;

        const normalizeMeshPath = (path) => normalizePath(path.replace(/^package:\/\//, '')).replace(/^(\.\/)+/, '');
        const selected = normalizeMeshPath(fileInfo.path || fileInfo.name);
        const links = [...(this.currentModel?.links?.values() || [])].filter(link => {
            const urdf = link.threeObject?.urdfNode;
            const references = urdf
                ? [...urdf.querySelectorAll('visual > geometry > mesh, collision > geometry > mesh')]
                    .map(mesh => mesh.getAttribute('filename'))
                : [...(link.visuals || []), ...(link.collisions || [])]
                    .map(({ geometry }) => geometry?.filename || geometry?.mesh);
            return references.some(reference => {
                if (typeof reference !== 'string') return false;
                const path = normalizeMeshPath(reference);
                return selected === path || selected.endsWith('/' + path) || path.endsWith('/' + selected);
            });
        });

        if (links.length === 1) this.sceneManager.selectFileLink(links[0]);
        else this.setStructureHint('modelFileOutsideModel');
    }

    async openStructureFile(fileInfo) {
        clearTimeout(this.partSelectionTimer);
        const category = getFileDisplayType(fileInfo.ext);
        if (category === 'model') {
            this.exitPartObservation();
            if (fileInfo.file !== this.currentModelFile) await this.fileHandler.loadFile(fileInfo.file);
        } else if (category === 'mesh') {
            const request = ++this.partOpenRequest;
            await this.fileHandler.loadMeshAsModel(fileInfo.file, fileInfo.name, mesh => {
                if (request !== this.partOpenRequest) {
                    this.sceneManager.disposePartMesh(mesh);
                    return;
                }
                this.sceneManager.showPartPreview(mesh);
                this.setStructureHint('modelFilePreviewActions');
            });
        }
    }

    handleAngleUnitChanged(unit) {
        this.angleUnit = unit;
        this.robotStatusLog?.setAngleUnit(unit);
        if (this.jointControlsUI) {
            this.jointControlsUI.setAngleUnit(unit);
        }
    }

    handleResetJoints() {
        this.finishGizmoDrags();
        if (this.currentModel && this.jointControlsUI) {
            this.sceneManager.materialScene.reset();
            this.jointControlsUI.resetAllJoints(this.currentModel);
            this.sceneManager.redraw();
        }
    }

    async handleHomeJoints() {
        if (!this.robotConnection?.isConnected()) {
            this.robotConnection?.reportError(new Error(i18n.t('robotNotConnected')));
            return;
        }
        if (!window.confirm(i18n.t('homePositionConfirm'))) return;
        try {
            await this.robotConnection.returnHome(this.jointControlsUI?.commandVelocity ?? 0.2);
        } catch (error) {
            this.robotConnection.reportError(error);
        }
    }

    async handleSetMotorZero() {
        if (!this.robotConnection?.isConnected()) {
            this.robotConnection?.reportError(new Error(i18n.t('robotNotConnected')));
            return;
        }
        if (!window.confirm(i18n.t('setMotorZeroConfirm'))) return;
        try {
            const result = await this.robotConnection.setAllMotorZeros();
            this.connectionUI?.showSuccess(result?.message || i18n.t('setMotorZeroSuccess'));
        } catch (error) {
            this.robotConnection.reportError(error);
        }
    }

    handleIgnoreLimitsChanged(ignore) {
        if (this.jointControlsUI && this.currentModel) {
            this.jointControlsUI.updateAllSliderLimits(this.currentModel, ignore);
        }
    }

    handleLanguageChanged(lang) {
        i18n.setLanguage(lang);
        if (this.gizmoStatus?.dataset.status) this.setGizmoStatus(this.gizmoStatus.dataset.status, this.gizmoStatusDetail);
        if (this.sceneControlMode === 'gizmo') this.updateGizmoJointLabel();
        this.robotStatusLog?.render();
        this.teachingUI?.render();
        this.sceneManager.redraw();

        if (this.currentModel && this.currentModelFile) {
            this.updateModelInfo(this.currentModel, this.currentModelFile);
        }

        this.jointControlsUI?.updateMotionSpeedDisplay();
        this.jointControlsUI?.updatePositionModeLock();

        if (this.fileTreeView && this.fileHandler) {
            this.fileTreeView.updateFileTree(
                this.fileHandler.getAvailableModels(),
                this.fileHandler.getFileMap(),
                true
            );
        }
    }

    getModelTcpPose() {
        const model = this.currentModel;
        const base = model?.links.get(model.rootLink)?.threeObject;
        const tcp = this.sceneTcp?.frame;
        if (!base || !tcp) return null;
        return this.getRelativeTcpPose(base, tcp);
    }

    getRelativeTcpPose(base, tcp) {
        base.updateWorldMatrix(true, false);
        tcp.updateWorldMatrix(true, false);
        const relative = base.matrixWorld.clone().invert().multiply(tcp.matrixWorld);
        const position = new THREE.Vector3();
        const quaternion = new THREE.Quaternion();
        relative.decompose(position, quaternion, new THREE.Vector3());
        return { position: position.toArray(), quaternion: quaternion.toArray() };
    }

    getTcpPoseForJointPositions(positions, key) {
        if (!this.currentModel || !Array.isArray(positions) || positions.length !== ARM_JOINTS.length ||
            !positions.every(Number.isFinite)) return null;
        let cache = this.tcpFeedbackProbes.get(key);
        if (!cache || cache.source !== this.currentModel) {
            const model = this.jointControlsUI.cloneJointModel(this.currentModel);
            cache = {
                source: this.currentModel,
                model,
                base: model.links.get(model.rootLink)?.threeObject,
                tcp: model.links.get('tcp_link')?.threeObject,
                positions: null,
                pose: null,
            };
            this.tcpFeedbackProbes.set(key, cache);
        }
        if (!cache.base || !cache.tcp) return null;
        if (!cache.positions || positions.some((value, index) => value !== cache.positions[index])) {
            ARM_JOINTS.forEach((name, index) =>
                this.jointControlsUI.applyJointToModel(cache.model, name, positions[index], false, false));
            cache.model.threeObject.updateMatrixWorld(true);
            cache.positions = [...positions];
            cache.pose = this.getRelativeTcpPose(cache.base, cache.tcp);
        }
        return cache.pose;
    }

    setupSceneJointControls() {
        this.sceneJointControls = document.getElementById('scene-joint-controls');
        this.jointFrameDock = document.getElementById('joint-frame-dock');
        this.tcpControlsDock = document.getElementById('tcp-controls-dock');
        this.sceneJointReadout = document.getElementById('scene-joint-readout');
        this.sceneJointHint = document.getElementById('scene-joint-hint');
        this.sceneTcpButton = document.getElementById('toggle-tcp-control');
        this.sceneTcpActions = document.getElementById('scene-tcp-actions');
        this.tcpDataPanel = document.getElementById('floating-fk-panel');
        this.tcpDataStatus = this.tcpDataPanel.querySelector('.fk-status-text');
        this.tcpDataStatusDot = this.tcpDataPanel.querySelector('.fk-status-dot');
        this.tcpActualPoseGroup = document.getElementById('tcp-actual-pose');
        this.tcpTargetPoseGroup = document.getElementById('tcp-target-pose');
        this.tcpDragReference = document.getElementById('tcp-drag-reference');
        this.tcpExecuteButton = document.getElementById('tcp-execute-target');
        this.tcpLiveFollowCheckbox = document.getElementById('tcp-live-follow');
        this.tcpLiveFollowStatus = document.getElementById('tcp-live-follow-status');
        this.jointControlsUI.onExecuteTcpTarget = () => this.executePendingTcpTarget();
        this.tcpLiveFollowPreferred = this.tcpLiveFollowCheckbox.checked;
        this.tcpLiveFollowCheckbox.addEventListener('change', async () => {
            const enabled = this.tcpLiveFollowCheckbox.checked;
            this.tcpLiveFollowPreferred = enabled;
            try {
                await this.robotConnection.setRosFollowEnabled(enabled);
            } catch (error) {
                this.tcpLiveFollowCheckbox.checked = false;
                this.tcpLiveFollowPreferred = false;
                this.robotConnection.reportError(error);
            }
            this.updateTcpFollowUi();
        });
        this.tcpExecuteButton.addEventListener('click', () => this.executePendingTcpTarget());
        this.tcpDataPanel.querySelector('.panel-close-btn').addEventListener('click', () => {
            this.toggleSceneTcpControl();
            this.sceneTcpButton.focus();
        });
        this.sceneTcpButtons = [...this.sceneTcpActions.querySelectorAll('[data-tcp-axis]')];
        this.sceneTcpButton.addEventListener('click', () => this.toggleSceneTcpControl());
        for (const button of this.sceneTcpButtons) {
            button.addEventListener('click', () => {
                const tcp = this.sceneTcp;
                if (this.sceneControlMode !== 'tcp' || !tcp || this.selectedJointFrame !== tcp.frame) return;
                this.tcpKeyHold = null;
                this.tcpKeyboardAxis = button.dataset.tcpAxis;
                this.selectSceneJoint(tcp.joint, tcp.frame, this.tcpKeyboardAxis);
            });
        }
        this.sceneJointButtons = [...this.sceneJointControls.querySelectorAll('[data-joint-step]')];
        for (const button of this.sceneJointButtons) {
            button.addEventListener('click', () => this.nudgeSceneJoint(Number(button.dataset.jointStep)));
        }
        window.addEventListener('keydown', (event) => {
            if (!this.selectedJoint || event.defaultPrevented || event.altKey || event.ctrlKey ||
                event.metaKey || event.target.closest?.('input, textarea, select, [contenteditable]')) return;
            if (event.key === 'Escape') {
                if (['tcp', 'gizmo'].includes(this.sceneControlMode)) this.setSceneControlMode('joint');
                else this.selectSceneJoint(null);
                return;
            }
            if (this.sceneControlMode === 'tcp') {
                const direction = { ArrowUp: 1, ArrowDown: -1 }[event.key];
                if (!direction || !this.tcpKeyboardAxis) return;
                event.preventDefault();
                if (event.repeat) return;
                this.tcpKeyHold = null;
                if (this.stepTcpFromKeyboard(direction * SCENE_FRAME_STEP)) {
                    this.tcpKeyHold = { key: event.key, direction, previous: performance.now() };
                    this.requestFrame();
                }
                return;
            }
            if (this.sceneControlMode === 'gizmo') return;
            const direction = { ArrowLeft: -1, ArrowDown: -1, ArrowRight: 1, ArrowUp: 1 }[event.key];
            if (direction && this.nudgeSceneJoint(direction)) event.preventDefault();
        });
        window.addEventListener('keyup', event => {
            if (event.key === this.tcpKeyHold?.key) this.tcpKeyHold = null;
        });
        window.addEventListener('blur', () => {
            this.tcpKeyHold = null;
            this.finishGizmoDrags();
            this.stopTcpLiveFollow(false);
        });
        document.addEventListener('visibilitychange', () => {
            if (document.hidden) {
                this.tcpKeyHold = null;
                this.finishGizmoDrags();
                this.stopTcpLiveFollow(false);
            }
        });
        document.addEventListener('focusin', event => {
            if (event.target.closest?.('input, textarea, select, [contenteditable]')) this.tcpKeyHold = null;
        });
    }

    stepTcpFromKeyboard(distance) {
        const tcp = this.sceneTcp;
        if (!tcp || !this.tcpKeyboardAxis || !this.canPreviewTcpDrag(tcp.frame) ||
            this.sceneManager.dragControls?.manipulating) return false;
        this.finishTcpDrag();
        if (this.selectedJointFrame !== tcp.frame || this.selectedFrameAxis !== this.tcpKeyboardAxis) {
            this.selectSceneJoint(tcp.joint, tcp.frame, this.tcpKeyboardAxis);
        }
        return this.moveSceneFrame(tcp.frame, distance);
    }

    updateTcpKeyHold(timestamp) {
        const hold = this.tcpKeyHold;
        if (!hold) return;
        const dt = Math.min(TCP_KEY_MAX_DT, (timestamp - hold.previous) / 1000);
        const distance = TCP_KEY_SPEED * dt;
        if (distance < 0.00025) return;
        hold.previous = timestamp;
        this.stepTcpFromKeyboard(hold.direction * distance);
    }

    toggleSceneTcpControl() {
        if (!this.sceneTcp) return;
        if (this.sceneControlMode === 'gizmo') {
            this.setSceneControlMode('joint');
            return;
        }
        this.setSceneControlMode('gizmo');
        if (!this.panelManager.isPanelVisible('floating-joints-panel')) {
            this.panelManager.showPanel('floating-joints-panel');
            document.getElementById('toggle-joints-panel')?.classList.add('active');
        }
    }

    async executePendingTcpTarget() {
        if (!this.jointControlsUI.canExecutePendingArm()) return false;
        // Cartesian execution is intentionally reserved for the red/green/blue
        // translation arrows.  Center free-drag, rotation rings and joint-ring
        // edits retain their ordinary joint-endpoint meaning.
        if (this.jointControlsUI.pendingArmTargetSource !== 'tcp-axis') {
            await this.jointControlsUI.sendPendingJointPositions({ skipTcpPath: true });
            this.updateTcpData();
            return true;
        }
        if (this.robotConnection.connectionType !== 'witd') {
            await this.jointControlsUI.sendPendingJointPositions({ skipTcpPath: true });
            this.updateTcpData();
            return true;
        }
        const state = this.robotConnection.getState();
        // POS_VEL may hold a target a few hundredths of a radian away from
        // loaded feedback. Starting the new command from measured feedback
        // would step the latched target backwards and make the arm twitch.
        // Preserve command continuity and let feedback follow smoothly.
        const commandStart = state?.target_positions?.length === 6
            ? state.target_positions : (state?.measured_positions ?? state?.positions);
        const targetPose = this.getModelTcpPose();
        this.tcpExecuteButton.disabled = true;
        try {
            const plan = this.jointControlsUI.planTcpCartesianPath(
                this.currentModel, this.sceneTcp?.frame?.name || 'tcp_link', targetPose,
                commandStart, this.jointControlsUI.commandVelocity,
            );
            await this.robotConnection.moveCartesianJointPath(
                plan.points, this.jointControlsUI.commandVelocity, plan.intervalMs,
            );
            this.jointControlsUI.clearPendingJointTargets();
            this.tcpTargetPreviewActive = false;
            return true;
        } catch (error) {
            this.robotConnection.reportError(error);
            return false;
        } finally {
            this.updateTcpData();
        }
    }

    updateSceneTcpControl() {
        if (!this.sceneTcpButton) return;
        const active = this.sceneControlMode === 'gizmo';
        this.sceneTcpButton.disabled = !this.sceneTcp;
        this.sceneTcpButton.classList.toggle('active', active);
        this.sceneTcpButton.setAttribute('aria-pressed', String(active));
        this.sceneTcpButton.setAttribute('aria-expanded', String(active));
        this.sceneTcpActions.hidden = true;
        const dock = this.jointFrameDock;
        if (this.sceneJointControls.parentElement !== dock) dock.append(this.sceneJointControls);
        if (this.tcpDataPanel.classList.contains('hidden') === active) {
            this.tcpDataPanel.classList.toggle('hidden', !active);
            if (active) this.updateTcpData();
        }
    }

    bindWorkspaceSplitter(splitter, size, resize, byHeight) {
        const grid = document.getElementById('workspace-grid');
        const position = event => byHeight ? event.clientY : event.clientX;
        let drag = null;

        splitter.addEventListener('pointerdown', event => {
            if (event.button !== 0 || drag) return;
            drag = { id: event.pointerId, start: position(event), size: size() };
            splitter.setPointerCapture(event.pointerId);
            splitter.classList.add('dragging');
            grid.classList.add('resizing-panels');
            event.preventDefault();
        });
        splitter.addEventListener('pointermove', event => {
            if (drag?.id === event.pointerId) resize(drag.size + position(event) - drag.start);
        });
        splitter.addEventListener('lostpointercapture', () => {
            drag = null;
            splitter.classList.remove('dragging');
            grid.classList.remove('resizing-panels');
        });
        splitter.addEventListener('keydown', event => {
            const offset = (byHeight ? { ArrowUp: -16, ArrowDown: 16 } : { ArrowLeft: -16, ArrowRight: 16 })[event.key];
            if (!offset) return;
            event.preventDefault();
            resize(size() + offset);
        });
    }

    setupWorkspaceSplitters() {
        const grid = document.getElementById('workspace-grid');
        for (const splitter of grid.querySelectorAll('.workspace-center > .workspace-splitter')) {
            const sidebar = document.getElementById(splitter.dataset.controls);
            const direction = sidebar.id === 'workspace-left' ? 1 : -1;
            this.bindWorkspaceSplitter(splitter, () => sidebar.getBoundingClientRect().width * direction,
                value => grid.style.setProperty(splitter.dataset.panelSize, `${Math.max(0, value * direction)}px`), false);
        }

        const sidebars = [...grid.querySelectorAll('[data-panel-dock]')];
        let previous = [];
        const update = () => {
            const stacks = sidebars.map(sidebar => [...sidebar.children].filter(
                panel => panel.matches('.floating-panel:not(.hidden)'),
            ));
            if (stacks.every((stack, index) => stack.length === previous[index]?.length &&
                stack.every((panel, i) => panel === previous[index][i]))) return;
            previous = stacks;
            for (const [index, sidebar] of sidebars.entries()) {
                sidebar.querySelectorAll('.dock-splitter').forEach(splitter => splitter.remove());
                const stack = stacks[index];
                for (const panel of sidebar.querySelectorAll(':scope > .floating-panel')) {
                    panel.classList.toggle('dock-fill', panel === stack.at(-1));
                }
                for (let i = 1; i < stack.length; i++) {
                    const [upper, lower] = [stack[i - 1], stack[i]];
                    const splitter = document.createElement('div');
                    splitter.className = 'workspace-splitter dock-splitter';
                    splitter.tabIndex = 0;
                    splitter.setAttribute('role', 'separator');
                    splitter.setAttribute('aria-orientation', 'horizontal');
                    splitter.setAttribute('aria-controls', `${upper.id} ${lower.id}`);
                    splitter.setAttribute('aria-label', 'Resize docked panels / 调整停靠面板高度');
                    lower.before(splitter);
                    const height = panel => panel.getBoundingClientRect().height;
                    this.bindWorkspaceSplitter(splitter, () => height(upper), value => {
                        const sizes = stack.map(height);
                        const total = sizes[i - 1] + sizes[i];
                        const min = Math.min(total / 2, sidebar.clientHeight * 0.15, 112);
                        sizes[i - 1] = THREE.MathUtils.clamp(value, min, total - min);
                        sizes[i] = total - sizes[i - 1];
                        stack.forEach((panel, index) =>
                            panel.style.setProperty('--dock-panel-basis', `${sizes[index]}px`));
                    }, true);
                }
            }
        };
        const observer = new MutationObserver(update);
        for (const sidebar of sidebars) observer.observe(sidebar, { childList: true });
        for (const id of ['floating-joints-panel', 'floating-files-panel', 'floating-connection-panel',
            'robot-log-panel', 'floating-fk-panel', 'floating-sdk-panel']) {
            const panel = document.getElementById(id);
            if (panel) observer.observe(panel, { attributes: true, attributeFilter: ['class'] });
        }
        update();
    }

    setupWorkspaceControls() {
        this.setupWorkspaceSplitters();
        const leaveObservation = (event) => {
            const tool = event.target.closest(
                '#top-control-bar button, [data-open-tool], [data-view-action], .floating-panel :is(button, input, select, textarea, a)'
            );
            if (!tool || (tool.closest('#floating-files-panel') && !tool.matches('.panel-close-btn'))) return;
            this.exitPartObservation();
        };
        const workspace = document.getElementById('canvas-container');
        workspace.addEventListener('pointerdown', leaveObservation, true);
        workspace.addEventListener('click', leaveObservation, true);
        workspace.addEventListener('keydown', (event) => {
            if (event.key !== 'Escape' || !this.sceneManager.partPreview) return;
            event.preventDefault();
            this.exitPartObservation();
        }, true);

        const xrayButtons = [
            document.getElementById('toggle-xray-mode'),
            ...document.querySelectorAll('[data-xray-toggle]'),
        ].filter(Boolean);
        const setXray = (enabled) => {
            this.sceneManager.xrayEnabled = Boolean(enabled);
            for (const button of xrayButtons) {
                button.classList.toggle('active', Boolean(enabled));
                button.setAttribute('aria-pressed', String(Boolean(enabled)));
            }
            this.sceneManager.updateVisualTransparency();
            this.sceneManager.redraw();
        };
        for (const button of xrayButtons) {
            button.addEventListener('click', () => setXray(!this.sceneManager.xrayEnabled));
        }

        for (const button of document.querySelectorAll('[data-open-tool]')) {
            const tool = document.getElementById(button.dataset.openTool);
            const sync = () => {
                button.disabled = tool.disabled;
                button.setAttribute('aria-pressed', String(tool.classList.contains('active')));
            };
            button.addEventListener('click', () => tool.click());
            new MutationObserver(sync).observe(tool, { attributeFilter: ['class', 'disabled'] });
            sync();
        }
        const viewport = document.getElementById('robot-viewport');
        const { camera, controls } = this.sceneManager;
        viewport.querySelector('[data-view-action="fit"]').addEventListener('click', () => {
            this.sceneManager.updateEnvironment(true);
        });
        for (const [action, factor] of [['in', 0.8], ['out', 1.25]]) {
            viewport.querySelector(`[data-view-action="${action}"]`).addEventListener('click', () => {
                const offset = camera.position.clone().sub(controls.target);
                const distance = THREE.MathUtils.clamp(offset.length() * factor, controls.minDistance, controls.maxDistance);
                camera.position.copy(controls.target).add(offset.setLength(distance));
                controls.update();
                this.sceneManager.redraw();
            });
        }
        const fullscreen = viewport.querySelector('[data-view-action="fullscreen"]');
        fullscreen.disabled = !document.fullscreenEnabled;
        fullscreen.addEventListener('click', async () => {
            try {
                if (document.fullscreenElement === viewport) await document.exitFullscreen();
                else await viewport.requestFullscreen();
            } catch (error) {
                console.warn('Unable to switch viewport fullscreen:', error);
            }
        });
        document.addEventListener('fullscreenchange', () => {
            fullscreen.setAttribute('aria-pressed', String(document.fullscreenElement === viewport));
        });
    }

    selectSceneJoint(joint, frame, axis, operation = 'translate') {
        const sameFrame = frame === this.selectedJointFrame;
        if (joint && joint === this.selectedJoint && this.sceneManager?.axesManager.showAxesEnabled &&
            (!axis || (sameFrame && axis === this.selectedFrameAxis && operation === this.selectedFrameOperation))) {
            return;
        }
        this.selectedJoint = joint || null;
        this.selectedJointFrame = joint ? frame || joint.threeObject : null;
        this.selectedFrameAxis = this.selectedJointFrame ? axis || null : null;
        this.selectedFrameOperation = operation;
        this.pendingTcpDrag = null;
        this.tcpDragMoved = false;
        const manager = this.sceneManager;
        if (manager) {
            const linkName = this.selectedJointFrame?.name || null;
            manager.axesManager.selectLinkAxes(linkName, this.selectedFrameAxis, this.selectedFrameOperation);
            if (!joint) manager.axesManager.restoreAllJointAxes();
            manager.updateVisualTransparency();
            manager.redraw();
        }
        this.updateSceneTcpControl();
        this.updateSceneJointReadout();
    }

    nudgeSceneJoint(direction) {
        const joint = this.selectedJoint;
        const drag = this.sceneManager?.dragControls;
        if (!joint || !drag || drag.manipulating || this.robotConnection.isConnected() ||
            this.jointControlsUI.motionAnimationFrame !== null) return false;
        if (this.sceneManager.axesManager.showAxesEnabled) {
            if (!this.selectedFrameAxis || this.selectedFrameOperation === 'free') return false;
            const step = this.selectedFrameOperation === 'rotate' ? Math.PI / 180 : SCENE_FRAME_STEP;
            return this.moveSceneFrame(this.selectedJointFrame, direction * step, this.selectedFrameOperation);
        }
        const step = joint.type === 'prismatic' ? 0.001 : Math.PI / 180;
        drag.updateJoint(joint, joint.currentValue + direction * step);
        this.updateSceneJointReadout();
        return true;
    }

    canPreviewTcpDrag(frame) {
        return this.sceneManager.isTcpAxis(frame) && this.canEditTcpPose() && !this.gizmoCollisionMeshes?.pending;
    }

    canEditTcpPose() {
        const idle = this.jointControlsUI.motionAnimationFrame === null;
        if (!idle) return false;
        if (!this.robotConnection.isConnected()) return !this.isConnectedMode;
        return this.robotConnection.hasValidFeedback();
    }

    syncConnectedTcpPreviewModel() {
        if (!this.robotConnection.isConnected() || !this.currentModel) return;
        const state = this.robotConnection.getState();
        const positions = state?.measured_positions ?? state?.positions;
        if (!Array.isArray(positions) || positions.length !== ARM_JOINTS.length || !positions.every(Number.isFinite)) return;
        const target = [...positions];
        for (const [index, value] of this.jointControlsUI.pendingJointValues) {
            if (index >= 0 && index < target.length && Number.isFinite(value)) target[index] = value;
        }
        ARM_JOINTS.forEach((name, index) =>
            this.jointControlsUI.applyJointToModel(this.currentModel, name, target[index], false, false));
        this.currentModel.threeObject.updateMatrixWorld(true);
        this.tcpTargetPreviewActive = this.jointControlsUI.hasPendingArmTargets();
        this.sceneManager.redraw();
    }

    stageTcpTargetPreview(operation = null) {
        if (!this.robotConnection.isConnected()) return;
        const source = operation === 'translate' ? 'tcp-axis'
            : operation === 'free' ? 'tcp-free'
                : operation === 'rotate' ? 'tcp-rotate' : 'joint';
        if (this.jointControlsUI.stageArmTargetsFromModel(this.currentModel, source)) {
            this.tcpTargetPreviewActive = true;
            const dragging = Boolean(this.jointGizmo?.drag || this.tcpGizmo?.drag);
            if (dragging && this.tcpLiveFollowPreferred &&
                this.robotConnection.canFollowMotion()) {
                if (!this.robotConnection.rosFollowEnabled) {
                    this.robotConnection.setRosFollowEnabled(true).catch((error) => {
                        this.tcpLiveFollowPreferred = false;
                        this.robotConnection.reportError(error);
                        this.updateTcpFollowUi();
                    });
                }
                const positions = ARM_JOINTS.map(name =>
                    Number(this.currentModel?.joints.get(name)?.currentValue));
                this.robotConnection.queueRosFollow(
                    positions, this.jointControlsUI.commandVelocity
                );
            }
        }
    }

    updateTcpFollowUi() {
        if (!this.tcpLiveFollowCheckbox || !this.tcpLiveFollowStatus) return;
        const available = this.robotConnection.canFollowMotion();
        if (this.robotConnection.rosFollowEnabled && !available) {
            this.robotConnection.clearRosFollowState(true);
        }
        const preferred = Boolean(this.tcpLiveFollowPreferred);
        const checked = available && preferred;
        if (this.tcpLiveFollowCheckbox.checked !== checked) this.tcpLiveFollowCheckbox.checked = checked;
        if (this.tcpLiveFollowCheckbox.disabled === available) this.tcpLiveFollowCheckbox.disabled = !available;
        const key = available && this.tcpLiveFollowPreferred ? 'tcpLiveFollowReady'
            : available ? 'tcpLiveFollowOff'
                : this.robotConnection.connectionType === 'witd' ? 'tcpDirectExecuteReady' : 'tcpLiveFollowUnavailable';
        if (this.tcpLiveFollowStatus.dataset.i18n !== key) this.tcpLiveFollowStatus.dataset.i18n = key;
        const text = i18n.t(key);
        if (this.tcpLiveFollowStatus.textContent !== text) this.tcpLiveFollowStatus.textContent = text;

    }

    stopTcpLiveFollow(disableMode = false) {
        if (!this.robotConnection.rosFollowEnabled && !this.robotConnection.rosStatus?.follow_active) return;
        this.robotConnection.stopRosFollow(disableMode).catch((error) => this.robotConnection.reportError(error));
        if (disableMode) {
            this.tcpLiveFollowPreferred = false;
            if (this.tcpLiveFollowCheckbox) this.tcpLiveFollowCheckbox.checked = false;
        }
    }

    finishTcpDrag() {
        this.pendingTcpDrag = null;
        if (this.tcpDragMoved) this.jointControlsUI.refreshOfflinePreview();
        this.tcpDragMoved = false;
    }

    flushTcpDrag() {
        const drag = this.pendingTcpDrag;
        if (!drag) return;
        if (!this.canPreviewTcpDrag(drag.frame)) {
            this.finishTcpDrag();
            return;
        }
        const current = drag.frame.getWorldPosition(new THREE.Vector3());
        const remaining = drag.target.clone().add(drag.offset).sub(current);
        const distance = remaining.length();
        if (distance <= 0.00008) return;
        const axis = remaining.divideScalar(distance);
        const step = Math.min(distance, TCP_PREVIEW_LINEAR_STEP);
        const result = this.tryTcpPreview(drag.frame, step,
            delta => ({ target: current.clone().addScaledVector(axis, delta) }), drag.retry);
        drag.retry = result.retry;
        if (result.accepted) {
            this.tcpDragMoved = true;
            this.tcpPreviewFailure = null;
        } else if (!result.retry) {
            this.tcpPreviewFailure = result.failure;
            drag.offset.copy(current).sub(drag.target);
        }
    }

    moveSceneFrame(frame, distance, operation = 'translate') {
        if (this.sceneControlMode === 'joint' ||
            (operation === 'rotate' && this.sceneControlMode !== 'tcp') || !this.currentModel ||
            frame !== this.selectedJointFrame || !this.selectedFrameAxis ||
            this.isConnectedMode || this.robotConnection.isConnected() ||
            this.jointControlsUI.motionAnimationFrame !== null) return false;
        if (Math.abs(distance) < (operation === 'rotate' ? 0.002 : 0.00025)) return true;
        frame.updateWorldMatrix(true, false);
        const axis = new THREE.Vector3().setComponent('XYZ'.indexOf(this.selectedFrameAxis), 1)
            .transformDirection(frame.matrixWorld);
        const result = this.jointControlsUI.moveOfflineFrame(this.currentModel, frame, axis, distance, false, operation);
        this.updateSceneJointReadout();
        return result.status === 'ok';
    }

    setupTcpGizmo(canvas) {
        const { scene, camera, controls } = this.sceneManager;
        this.gizmoOptions = document.getElementById('tcp-gizmo-options');
        this.gizmoTcpFrame = document.getElementById('gizmo-tcp-frame');
        this.gizmoSnap = document.getElementById('joint-gizmo-snap');
        this.gizmoAllRings = document.getElementById('gizmo-all-rings');
        this.gizmoJointLabelName = document.getElementById('gizmo-current-joint-name');
        this.gizmoStatus = document.getElementById('tcp-gizmo-status');
        this.tcpDebugToggle = document.getElementById('tcp-debug-toggle');
        this.tcpDebugReadout = document.getElementById('tcp-debug-readout');
        const poseAxes = opacity => {
            const axes = new THREE.AxesHelper(1);
            axes.material.transparent = true;
            axes.material.opacity = opacity;
            axes.material.depthTest = false;
            axes.material.depthWrite = false;
            axes.renderOrder = 15;
            axes.visible = false;
            scene.add(axes);
            return axes;
        };
        this.targetTcpAxes = poseAxes(0.42);
        this.actualTcpAxes = poseAxes(1);
        const finish = () => {
            this.sceneManager.endInteractiveDrag();
            this.stopTcpLiveFollow(false);
            this.jointControlsUI.endOfflineDrag();
            this.jointControlsUI.refreshOfflinePreview();
        };
        const redraw = () => this.sceneManager.redraw();
        // Register the joint ring first so it takes precedence where the handles overlap.
        this.jointGizmo = new TcpGizmo(scene, camera, controls, canvas, (drag) => {
            this.sceneManager.beginInteractiveDrag();
            drag.joint = this.selectedJoint;
            drag.startAngle = drag.joint.currentValue;
            drag.snap = THREE.MathUtils.degToRad(Number(this.gizmoSnap.value));
            if (!this.robotConnection.isConnected()) this.jointControlsUI.syncGizmoSliders(this.currentModel, drag.joint.name);
            this.setGizmoStatus('gizmoReady');
        }, finish, redraw);
        this.jointGizmo.root.name = 'Joint rotation gizmo';
        this.tcpGizmo = new TcpGizmo(scene, camera, controls, canvas, (drag) => {
            this.sceneManager.beginInteractiveDrag();
            if (!this.robotConnection.isConnected()) this.jointControlsUI.syncGizmoSliders(this.currentModel);
            drag.accepted = this.readTcpPose(this.sceneTcp.frame);
            drag.origin.copy(drag.accepted.target);
            drag.orientation = drag.accepted.orientation;
            this.tcpGizmoReport = null;
            this.setGizmoStatus('gizmoReady');
        }, finish, redraw);
        this.jointGizmo.canBegin = () => !this.tcpGizmo.drag;
        this.tcpGizmo.canBegin = () => !this.jointGizmo.drag;
        this.tcpGizmo.onClick = (drag, direction) => {
            if (!this.canEditTcpPose()) return;
            const step = drag.operation === 'rotate' ? Math.PI / 180 : SCENE_FRAME_STEP;
            this.applyTcpGizmoStep(drag, this.sceneTcp.frame, direction * step, { click: true });
        };
        this.tcpGizmo.onRelease = drag => {
            if (!this.canEditTcpPose()) return;
            // Do not lose the last pointer sample merely because it arrived
            // inside the preview rate-limit window.
            this.trackTcpGizmo(drag, this.sceneTcp.frame, { force: true });
            if (!drag.complete && this.gizmoStatus.dataset.status === 'tcpIkTracking') {
                const failure = drag.retry?.failure;
                this.setGizmoStatus(failure ? this.tcpFailureKey(failure) : 'tcpIkNotConverged', failure?.contacts?.[0]);
            }
            if (this.tcpDebugToggle?.checked && this.tcpGizmoReport) {
                const { requested, accepted, actual, error, requestError } = this.tcpGizmoReport;
                console.info('[TCP] Drag result', {
                    status: this.gizmoStatus.dataset.status,
                    reason: this.gizmoStatus.textContent,
                    requestedWorld: { positionM: requested.target.toArray(), quaternionXYZW: requested.orientation.toArray() },
                    targetWorld: { positionM: accepted.target.toArray(), quaternionXYZW: accepted.orientation.toArray() },
                    actualWorld: { positionM: actual.target.toArray(), quaternionXYZW: actual.orientation.toArray() },
                    error,
                    requestError,
                    jointsRad: Object.fromEntries(ARM_JOINTS.map(name => [name, this.currentModel.joints.get(name).currentValue])),
                });
            }
        };

        this.gizmoTcpFrame.addEventListener('change', () => {
            this.tcpGizmo.finish();
            this.tcpGizmoReport = null;
            this.setGizmoStatus('gizmoReady');
            this.sceneManager.redraw();
        });
        for (const checkbox of [this.gizmoAllRings, this.tcpDebugToggle].filter(Boolean)) {
            checkbox.addEventListener('change', redraw);
        }
        this.gizmoSnap.addEventListener('change', () => this.jointGizmo.finish());
    }

    finishGizmoDrags() {
        this.jointGizmo?.finish();
        this.tcpGizmo?.finish();
    }

    updateGizmoJointLabel() {
        this.gizmoJointLabelName.textContent = this.selectedJoint?.name ?? i18n.t('gizmoJointUnselected');
    }

    updateSingleJointDrag(drag) {
        const { joint, startAngle, snap, amount } = drag;
        const physical = this.sceneTcp.jointLimits.get(joint.name);
        const lower = Math.max(physical.lower, joint.limits.lower);
        const upper = Math.min(physical.upper, joint.limits.upper);
        const current = joint.currentValue;
        if (current < lower || current > upper) {
            this.setGizmoStatus('gizmoLimit', joint.name);
            drag.blockedAmount = amount;
            return;
        }

        const desired = startAngle + (snap ? Math.round(amount / snap) * snap : amount);
        const target = THREE.MathUtils.clamp(desired, lower, upper);
        const remaining = target - current;
        if (Math.abs(remaining) < 1e-7) {
            if (desired !== target) this.setGizmoStatus('gizmoLimit', joint.name);
            return;
        }
        const freeStep = snap || 0.018;
        const nearWorkpiece = this.sceneManager.materialScene.physics?.hasNearbyFreeWorkpiece(WORKPIECE_JOG_CLEARANCE);
        const step = nearWorkpiece ? Math.min(freeStep, WORKPIECE_JOG_TRAVEL) : freeStep;
        const candidate = Math.abs(remaining) <= step ? target : current + Math.sign(remaining) * step;
        const { accepted, contacts } = this.jointControlsUI.sampleOfflineJointDrag(this.currentModel, joint, candidate, true);
        if (accepted !== current && (!contacts || !snap)) {
            this.jointControlsUI.commitGizmoJoint(this.currentModel, joint, accepted);
            this.stageTcpTargetPreview('joint');
        }
        if (contacts) {
            drag.blockedAmount = amount;
            this.setGizmoStatus('gizmoCollision', contacts[0]);
        } else if (candidate === target && target !== desired) {
            this.setGizmoStatus('gizmoLimit', joint.name);
        } else {
            this.setGizmoStatus('gizmoReady');
        }
    }

    setGizmoStatus(key, detail = '') {
        const value = detail ? `${i18n.t(key)} · ${detail}` : i18n.t(key);
        if (this.gizmoStatus.textContent !== value) this.gizmoStatus.textContent = value;
        if (this.gizmoStatus.dataset.status !== key) this.gizmoStatus.dataset.status = key;
        this.gizmoStatusDetail = detail;
    }

    tcpFailureKey(failure) {
        if (failure.status === 'collision') return 'gizmoCollision';
        if (failure.status === 'limit') return 'gizmoLimit';
        if (failure.status === 'notConverged') return 'tcpIkNotConverged';
        return 'gizmoUnreachable';
    }

    updateTcpGizmo() {
        if (!this.tcpGizmo) return;
        const active = this.sceneControlMode === 'gizmo';
        const visible = active && !this.sceneManager.partPreview;
        const joint = visible ? this.selectedJoint : null;
        this.sceneManager.axesManager.setArmJointRingsVisible(visible && this.gizmoAllRings.checked, joint);
        const jointNode = joint?.threeObject;
        const tcp = visible ? this.sceneTcp?.frame : null;
        const base = this.currentModel?.links.get(this.currentModel.rootLink)?.threeObject;
        const reference = this.gizmoTcpFrame.value === 'tcp-tool' ? tcp : base;
        const enabled = Boolean(tcp && reference) && this.canEditTcpPose();
        const preparing = this.gizmoCollisionMeshes?.pending;
        const canDrag = enabled && !preparing;
        this.jointGizmo.update(jointNode, jointNode, canDrag && Boolean(jointNode), jointNode?.axis);
        if (!canDrag) this.tcpGizmo.finish();
        const drag = this.tcpGizmo.drag;
        if (drag && canDrag) this.trackTcpGizmo(drag, tcp);
        if (!drag && tcp && this.tcpGizmoReport) {
            const change = this.tcpPoseError(this.tcpGizmoReport.actual, this.readTcpPose(tcp));
            if (change.positionMm > 0.08 || change.rotationDeg > 0.05) this.tcpGizmoReport = null;
        }
        const target = drag?.accepted ?? this.tcpGizmoReport?.accepted;
        this.tcpGizmo.update(reference ? tcp : null, reference, canDrag, null, target);
        this.updateTcpDebug(tcp, target);
        if (!active) return;
        if (!enabled) {
            this.setGizmoStatus('gizmoReadOnly');
            return;
        }
        if (preparing) {
            this.setGizmoStatus('gizmoPreparing');
            return;
        }
        if (['gizmoReadOnly', 'gizmoPreparing'].includes(this.gizmoStatus.dataset.status)) {
            this.setGizmoStatus('gizmoReady');
        }

        const jointDrag = this.jointGizmo.drag;
        if (jointDrag && jointDrag.blockedAmount !== jointDrag.amount) {
            this.updateSingleJointDrag(jointDrag);
        }
    }

    tcpDragTarget(drag, amount) {
        const target = drag.origin.clone();
        const orientation = drag.orientation.clone();
        if (drag.operation === 'rotate') {
            orientation.premultiply(new THREE.Quaternion().setFromAxisAngle(drag.axis, amount));
        } else {
            target.addScaledVector(drag.axis, amount);
        }
        return { target, orientation };
    }

    readTcpPose(tcp) {
        return {
            target: tcp.getWorldPosition(new THREE.Vector3()),
            orientation: tcp.getWorldQuaternion(new THREE.Quaternion()),
        };
    }

    tcpPoseError(requested, actual) {
        return {
            positionMm: requested.target.distanceTo(actual.target) * 1000,
            rotationDeg: THREE.MathUtils.radToDeg(requested.orientation.angleTo(actual.orientation)),
        };
    }

    updateTcpGizmoRequest(drag) {
        // Once IK reaches a joint limit, collision boundary or unreachable
        // region, do not spend every pointer event solving the same impossible
        // outward motion. Keep the accepted pose pinned to the boundary and
        // resume immediately when the user reverses direction (or changes the
        // free-drag direction materially).
        if (drag.limitBlock) {
            if (drag.operation === 'free') {
                const rawDelta = drag.displacement.clone().sub(drag.limitBlock.lastDisplacement);
                const along = rawDelta.dot(drag.limitBlock.direction);
                const lateral = rawDelta.clone().addScaledVector(drag.limitBlock.direction, -along).length();
                if (along >= -1e-6 && lateral < 0.0005) {
                    drag.limitBlock.lastDisplacement.copy(drag.displacement);
                    drag.offset = drag.accepted.target.clone().sub(drag.origin).sub(drag.displacement);
                    drag.requested = { target: drag.accepted.target.clone(), orientation: drag.accepted.orientation.clone() };
                    drag.complete = true;
                    return;
                }
            } else {
                const rawDelta = drag.amount - drag.limitBlock.lastInput;
                if (drag.limitBlock.direction * rawDelta >= -1e-7) {
                    drag.limitBlock.lastInput = drag.amount;
                    drag.offset = (drag.applied ?? 0) - drag.amount;
                    drag.requestedAmount = drag.applied ?? 0;
                    drag.requested = this.tcpDragTarget(drag, drag.requestedAmount);
                    drag.complete = true;
                    return;
                }
            }
            drag.limitBlock = null;
        }
        if (drag.operation === 'free') {
            if (drag.lastDisplacement?.equals(drag.displacement)) return;
            drag.lastDisplacement = drag.displacement.clone();
            const target = drag.origin.clone().add(drag.displacement);
            if (drag.offset) target.add(drag.offset);
            drag.requested = { target, orientation: drag.orientation };
        } else {
            if (drag.lastInput === drag.amount) return;
            drag.lastInput = drag.amount;
            drag.requestedAmount = drag.amount + (drag.offset ?? 0);
            drag.requested = this.tcpDragTarget(drag, drag.requestedAmount);
        }
        drag.complete = false;
    }

    tcpGizmoSegment(drag) {
        if (drag.operation === 'free') {
            const origin = drag.accepted.target;
            const direction = drag.requested.target.clone().sub(origin);
            const step = direction.length();
            direction.normalize();
            if (drag.direction && drag.direction.dot(direction) < 0.97) drag.retry = null;
            drag.direction = direction;
            return {
                step,
                targetAt: delta => ({
                    target: origin.clone().addScaledVector(direction, delta),
                    orientation: drag.orientation,
                }),
            };
        }
        const current = drag.applied ?? 0;
        return { step: drag.requestedAmount - current, targetAt: delta => this.tcpDragTarget(drag, current + delta) };
    }

    trackTcpGizmo(drag, tcp, { force = false } = {}) {
        if (!drag.moved) return;
        this.updateTcpGizmoRequest(drag);
        if (drag.complete) return;

        const now = performance.now();
        if (!force && now < (drag.nextPreviewAt ?? 0)) return;
        drag.nextPreviewAt = now + TCP_PREVIEW_INTERVAL_MS;

        let actual = this.readTcpPose(tcp);
        let requestError = this.tcpPoseError(drag.requested, actual);
        let result;
        if (requestError.positionMm > 0.08 || requestError.rotationDeg > 0.05) {
            const { step, targetAt } = this.tcpGizmoSegment(drag);
            const maxStep = drag.operation === 'rotate' ? Math.PI / 18 : TCP_PREVIEW_LINEAR_STEP;
            const boundedStep = Math.max(-maxStep, Math.min(maxStep, step));
            result = this.tryTcpPreview(tcp, boundedStep, targetAt, drag.retry, { exact: true });
            drag.retry = result.retry;
            if (result.accepted) {
                drag.accepted = targetAt(result.accepted);
                if (drag.operation !== 'free') drag.applied = (drag.applied ?? 0) + result.accepted;
            }
            actual = this.readTcpPose(tcp);
            requestError = this.tcpPoseError(drag.requested, actual);
        }
        const error = this.tcpPoseError(drag.accepted, actual);
        this.tcpGizmoReport = { requested: drag.requested, accepted: drag.accepted, actual, error, requestError };
        if (requestError.positionMm <= 0.08 && requestError.rotationDeg <= 0.05) {
            drag.complete = true;
            drag.retry = null;
            this.setGizmoStatus('tcpIkSuccess');
            return;
        }
        if (!result?.failure) {
            this.setGizmoStatus('tcpIkTracking');
            return;
        }
        drag.complete = true;
        drag.offset = drag.operation === 'free'
            ? drag.accepted.target.clone().sub(drag.origin).sub(drag.displacement)
            : (drag.applied ?? 0) - drag.amount;
        this.setGizmoStatus(this.tcpFailureKey(result.failure), result.failure.contacts?.[0]);
        if (drag.operation === 'free') {
            const direction = drag.requested.target.clone().sub(drag.accepted.target);
            if (direction.lengthSq() > 1e-12) {
                drag.limitBlock = {
                    direction: direction.normalize(),
                    lastDisplacement: drag.displacement.clone(),
                };
            }
        } else {
            drag.limitBlock = {
                direction: Math.sign(drag.requestedAmount - (drag.applied ?? 0)) || 1,
                lastInput: drag.amount,
            };
        }
    }

    updateTcpDebug(tcp, displayTarget) {
        const visible = Boolean(tcp && this.tcpDebugToggle?.checked);
        for (const axes of [this.targetTcpAxes, this.actualTcpAxes]) {
            if (axes.visible !== visible) {
                axes.visible = visible;
                this.sceneManager.redraw();
            }
        }
        if (this.tcpDebugReadout.hidden === visible) this.tcpDebugReadout.hidden = !visible;
        if (!visible) return;
        const actual = this.readTcpPose(tcp);
        const target = displayTarget ?? actual;
        const error = this.tcpPoseError(target, actual);
        const requestError = this.tcpGizmoReport?.requestError;
        for (const [axes, pose, length] of [[this.targetTcpAxes, target, 0.66], [this.actualTcpAxes, actual, 0.38]]) {
            const scale = this.tcpGizmo.root.scale.x * length;
            if (!axes.position.equals(pose.target) || !axes.quaternion.equals(pose.orientation) || axes.scale.x !== scale) {
                axes.position.copy(pose.target);
                axes.quaternion.copy(pose.orientation);
                axes.scale.setScalar(scale);
                this.sceneManager.redraw();
            }
        }
        this.tcpDebugDisplay = { error, requestError };
    }

    refreshTcpDebugReadout() {
        if (!this.tcpDebugDisplay || this.tcpDebugReadout.hidden) return;
        const { error, requestError } = this.tcpDebugDisplay;
        const format = e => `${e.positionMm.toFixed(2)} mm / ${e.rotationDeg.toFixed(2)}°`;
        const text = `${i18n.t('tcpAcceptedError')} ${format(error)}` +
            (requestError ? ` · ${i18n.t('tcpRequestError')} ${format(requestError)}` : '');
        if (this.tcpDebugReadout.textContent !== text) this.tcpDebugReadout.textContent = text;
        const title = i18n.t('tcpPoseError');
        if (this.tcpDebugReadout.title !== title) this.tcpDebugReadout.title = title;
    }

    applyTcpGizmoStep(drag, tcp, step, options) {
        const current = drag.applied ?? 0;
        const targetAt = delta => this.tcpDragTarget(drag, current + delta);
        const result = this.tryTcpPreview(tcp, step, targetAt, drag.retry, options);
        drag.retry = result.retry;
        if (result.accepted) {
            drag.applied = current + result.accepted;
            this.setGizmoStatus('gizmoReady');
            return true;
        }
        if (!result.retry && result.failure) {
            this.setGizmoStatus(this.tcpFailureKey(result.failure), result.failure.contacts?.[0]);
        }
        return false;
    }

    tryTcpPreview(frame, step, targetAt, retry, { click = false, exact = false } = {}) {
        const jointLimits = this.sceneTcp.hasArm ? this.sceneTcp.jointLimits : null;
        const maxJointTravel = exact ? TCP_GIZMO_JOINT_TRAVEL : click ? Math.PI / 60 : TCP_PREVIEW_JOINT_TRAVEL;
        const deadline = performance.now() + TCP_PREVIEW_RETRY_BUDGET_MS;
        const direction = Math.sign(step);
        const magnitude = Math.abs(step);
        const resume = retry?.direction === direction &&
            (!exact || (magnitude >= retry.magnitude * 0.75 && magnitude <= retry.magnitude * 1.5));
        let failure = resume ? retry.failure : null;
        const minScale = exact ? 1 / 256 : click ? 0.125 : TCP_PREVIEW_MIN_STEP_SCALE;
        for (let scale = resume ? retry.scale : 1; scale >= minScale; scale /= 2) {
            const delta = step * scale;
            const tcpTarget = { ...targetAt(delta), maxJointTravel, jointLimits, exact };
            const result = this.jointControlsUI.moveOfflineFrame(this.currentModel, frame, null, 0, true,
                'translate', null, { tcpTarget });
            if (result.status === 'ok' && (result.values?.size || !failure)) {
                if (result.values?.size) {
                    this.stageTcpTargetPreview(this.tcpGizmo?.drag?.operation ?? 'translate');
                }
                return { accepted: delta, rejected: failure };
            }
            if (result.status !== 'ok' && (!failure || result.status === 'collision')) failure = result;
            if (!click && scale > minScale && performance.now() >= deadline) {
                return { retry: { scale: scale / 2, direction, magnitude, failure } };
            }
        }
        return { failure };
    }

    updateSceneJointReadout() {
        if (!this.sceneJointControls) return;
        const joint = this.selectedJoint;
        const frame = this.selectedJointFrame;
        const hidden = this.sceneControlMode === 'gizmo' || !frame || !joint;
        if (this.sceneJointControls.hidden !== hidden) this.sceneJointControls.hidden = hidden;
        if (hidden) return;

        const position = frame.getWorldPosition(this.selectedJointPosition);
        this.currentModel?.links.get(this.currentModel.rootLink)?.threeObject?.worldToLocal(position);
        const rotary = joint.type !== 'prismatic';
        const degrees = rotary && this.angleUnit === 'deg';
        const value = degrees ? THREE.MathUtils.radToDeg(joint.currentValue) : joint.currentValue;
        const unit = degrees ? '°' : rotary ? 'rad' : 'm';
        const frameLabel = frame.name && frame.name !== joint.name ? ` / ${frame.name}` : '';
        const coords = position.toArray().map((number, index) =>
            `${'XYZ'[index]} ${number.toFixed(3)}`).join(' · ');
        const axisLabel = this.selectedFrameOperation === 'free' ? ` · ${i18n.t('tcpFreeMove')}`
            : this.selectedFrameAxis ? ` · ${this.selectedFrameAxis}` : '';
        const tcpActive = this.sceneControlMode === 'tcp';
        const title = tcpActive ? `TCP${axisLabel}` : `${joint.name}${frameLabel}${axisLabel} · ${value.toFixed(3)} ${unit}`;
        const content = `${title}\n${coords} m`;
        if (this.sceneJointReadout.textContent !== content) this.sceneJointReadout.textContent = content;
        const connected = this.robotConnection.isConnected();
        const coordinateMode = this.sceneManager.axesManager.showAxesEnabled;
        const locked = connected || this.jointControlsUI.motionAnimationFrame !== null ||
            (coordinateMode && !this.selectedFrameAxis);
        for (const button of this.sceneJointButtons) {
            const disabled = locked || this.selectedFrameOperation === 'free';
            if (button.disabled !== disabled) button.disabled = disabled;
        }
        if (tcpActive) {
            for (const button of this.sceneTcpButtons) {
                if (button.disabled !== locked) button.disabled = locked;
                const pressed = button.dataset.tcpAxis === this.tcpKeyboardAxis;
                if (button.getAttribute('aria-pressed') === String(pressed)) continue;
                button.setAttribute('aria-pressed', String(pressed));
                button.classList.toggle('active', pressed);
            }
        }
        if (this.sceneJointControls.dataset.connected !== String(connected)) {
            this.sceneJointControls.dataset.connected = String(connected);
        }
        const hint = this.sceneJointHint;
        const failure = tcpActive ? this.tcpPreviewFailure : null;
        const hintKey = failure ? this.tcpFailureKey(failure) : tcpActive ? 'tcpAxisDragHint' : !coordinateMode ? 'sceneJointKeys'
            : this.selectedFrameAxis ? 'sceneFrameAxisKeys' : 'sceneFrameSelectAxis';
        const detail = failure?.contacts?.[0];
        const hintText = detail ? `${i18n.t(hintKey)} · ${detail}` : i18n.t(hintKey);
        if (hint.dataset.i18n !== hintKey) hint.dataset.i18n = hintKey;
        if (hint.textContent !== hintText) hint.textContent = hintText;
    }

    setSceneControlMode(mode) {
        if ((mode === 'tcp' && !this.sceneTcp) || (mode === 'gizmo' && !this.sceneTcp?.hasArm)) return;
        const wasGizmo = this.sceneControlMode === 'gizmo';
        this.tcpKeyHold = null;
        this.tcpPreviewFailure = null;
        this.tcpGizmoReport = null;
        this.tcpDataOpen = mode === 'gizmo';
        this.finishGizmoDrags();
        if (this.gizmoOptions) {
            this.gizmoOptions.hidden = mode !== 'gizmo';
        }
        this.selectSceneJoint(null);
        this.sceneControlMode = mode;
        if (mode === 'gizmo') {
            this.syncConnectedTcpPreviewModel();
            const joint = this.currentModel?.joints.get(this.gizmoJointName);
            this.selectSceneJoint(joint, joint?.threeObject);
            this.updateGizmoJointLabel();
            this.setGizmoStatus('gizmoReady');
        }
        const frameMode = mode === 'gizmo';
        this.sceneManager.axesManager.setLinkAxesEnabled(mode !== 'joint');
        if (frameMode !== wasGizmo) {
            this.jointControlsUI.setGizmoSliderMode(frameMode);
        }
        if (!frameMode) this.tcpTargetPreviewActive = false;
        this.updateSceneTcpControl();
        this.sceneManager.updateVisualTransparency();
        this.sceneManager.redraw();
    }

    requestFrame() {
        if (!this.sceneManager || this.animationFrame != null || document.hidden) return;
        this.animationFrame = requestAnimationFrame(timestamp => this.animate(timestamp));
    }

    animate(timestamp) {
        const scene = this.sceneManager;
        const connected = this.robotConnection.isConnected();
        try {
            this.flushRobotState();
            this.flushRosMirrorPose(timestamp);
            scene.dragControls?.flushPointerMove();
            this.flushTcpDrag();
            this.updateTcpKeyHold(timestamp);
            scene.update(timestamp, !this.isConnectedMode && !connected);
            this.updateEndEffectorMarker();
            this.updateTcpGizmo();
            const renderStarted = performance.now();
            if (scene.render(true)) this.fpsFrameCount++;
            if (this.robotConnection.isRosMirrorEnabled()) {
                this.rosMirrorFeedback.recordRenderCost(performance.now() - renderStarted);
                window.__rosMirrorMetrics = this.rosMirrorFeedback.snapshot();
            }
        } finally {
            this.animationFrame = null;
            if (connected || this.tcpKeyHold || this.pendingTcpDrag ||
                this.tcpGizmo?.drag || this.jointGizmo?.drag || scene.needsAnimationFrame()) {
                this.requestFrame();
            }
        }
    }

    refreshPanels() {
        if (document.hidden) return;
        const timestamp = performance.now();
        this.jointControlsUI.sampleJointSpeed(this.currentModel, timestamp);
        if (!this.robotConnection.isConnected() && this.robotStatusLog.recording) {
            this.robotStatusLog.sampleModel(this.currentModel, this.jointControlsUI);
        }
        this.jointControlsUI.flushDragSliders();
        this.updateSceneJointReadout();
        this.updateTcpData();
        this.refreshTcpDebugReadout();
        this.updateFps(timestamp);
    }

    updateFps(timestamp) {
        if (!this.fpsValue || document.hidden) return;
        if (this.fpsSampleStart === null) {
            this.fpsSampleStart = timestamp;
            return;
        }

        const elapsed = timestamp - this.fpsSampleStart;
        if (elapsed < 1000) return;

        const value = String(Math.round(this.fpsFrameCount * 1000 / elapsed));
        if (this.fpsValue.textContent !== value) this.fpsValue.textContent = value;
        this.fpsSampleStart = timestamp;
        this.fpsFrameCount = 0;
    }

    /**
     * Create the end effector marker (small red sphere)
     */
    createEndEffectorMarker() {
        // Remove existing marker
        if (this.endEffectorMarker) {
            if (this.endEffectorMarker.parent) {
                this.endEffectorMarker.parent.remove(this.endEffectorMarker);
            }
            if (this.endEffectorMarker.geometry) this.endEffectorMarker.geometry.dispose();
            if (this.endEffectorMarker.material) this.endEffectorMarker.material.dispose();
            this.endEffectorMarker = null;
        }

        // Remove existing arrows if model is being reloaded
        if (this.forceArrow) {
            this.sceneManager.scene.remove(this.forceArrow);
            this.forceArrow.traverse(c => { if (c.geometry) c.geometry.dispose(); if (c.material) c.material.dispose(); });
            this.forceArrow = null;
        }
        if (this.torqueArrow) {
            this.sceneManager.scene.remove(this.torqueArrow);
            this.torqueArrow.traverse(c => { if (c.geometry) c.geometry.dispose(); if (c.material) c.material.dispose(); });
            this.torqueArrow = null;
        }

        // Create small red sphere - render on top to always be visible
        const geometry = new THREE.SphereGeometry(0.005, 16, 16);  // 5mm radius
        const material = new THREE.MeshBasicMaterial({
            color: 0xff0000,
            depthTest: false,
            depthWrite: false
        });

        this.endEffectorMarker = new THREE.Mesh(geometry, material);
        this.endEffectorMarker.renderOrder = 999;
        this.endEffectorMarker.userData.isEndEffectorMarker = true;

        this.sceneManager.scene.add(this.endEffectorMarker);
        console.log('[DigitalTwin] End effector marker created');
    }

    updateEndEffectorMarker() {
        if (!this.endEffectorMarker || !this.currentModel) return;
        const visible = !['tcp', 'gizmo'].includes(this.sceneControlMode) && !this.sceneManager.partPreview;
        if (this.endEffectorMarker.visible !== visible) {
            this.endEffectorMarker.visible = visible;
            this.sceneManager.redraw();
        }
        if (this.sceneManager.partPreview) {
            if (this.forceArrow) this.forceArrow.visible = false;
            if (this.torqueArrow) this.torqueArrow.visible = false;
            return;
        }
        if (!visible && !this.forceArrow && !this.torqueArrow) return;

        const frame = this.sceneTcp?.frame;
        if (!frame) {
            if (!this._loggedMissingLink) {
                console.warn('[DigitalTwin] End effector link not found');
                this._loggedMissingLink = true;
            }
            return;
        }

        // Get world position of end effector link
        const position = new THREE.Vector3();
        frame.getWorldPosition(position);

        // Marker shows the fixed tool center, not the sliding finger links.
        this.endEffectorMarker.position.copy(position);

        if (!this.forceArrow?.visible && !this.torqueArrow?.visible) return;
        const arrowPosition = position;
        if (this.arrowOffset.lengthSq() > 0) {
            const displayOffset = this.arrowOffset.clone().applyQuaternion(frame.getWorldQuaternion(new THREE.Quaternion()));
            arrowPosition.add(displayOffset);
        }

        if (this.forceArrow) this.forceArrow.position.copy(arrowPosition);
        if (this.torqueArrow) this.torqueArrow.position.copy(arrowPosition);
    }
}

// Create and start application
const app = new DigitalTwinApp();
app.init();

// Expose to global (for debugging)
window.app = app;
