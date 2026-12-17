/**
 * JointControlsUI - Joint control UI module with robot connection support
 * Extended for Digital Twin to support robot synchronization
 */
import { ModelLoaderFactory } from '../loaders/ModelLoaderFactory.js';
import { XMLUpdater } from '../utils/XMLUpdater.js';
import * as THREE from 'three';
import { frameRotationStep, frameTranslationStep, solveFrameRotation, solveFrameTranslation } from '../robot/CartesianFrameMotion.js';
import { solveTcpJog, tcpJogPositionTolerance, tcpJogAngleTolerance } from '../robot/CartesianFrameMotion.js';
import { createEnvironmentCollisionChecker } from '../robot/ModelGround.js';

const GRIPPER_FINGER_TRAVEL_METERS = 0.04;
const OFFLINE_ANGLE_STEP = Math.PI / 180;
const OFFLINE_LINEAR_STEP = 0.001;
const GRIPPER_HOLD_CLEARANCE = 0.00004;
const WORKPIECE_APPROACH_SPEED = 0.30;
const SPEED_SAMPLE_INTERVAL_MS = 120;
const SPEED_SAMPLE_MAX_GAP_MS = 500;
const SPEED_DISPLAY_ZERO_ENTER_RAD_S = 0.02;
const SPEED_DISPLAY_ZERO_EXIT_RAD_S = 0.03;
const TCP_PATH_INTERVAL_MS = 50;
const TCP_PATH_MAX_POINTS = 800;

export function minimumJerkBlend(value) {
    const t = Math.max(0, Math.min(1, Number(value) || 0));
    return t * t * t * (10 + t * (-15 + 6 * t));
}

export class JointControlsUI {
    constructor(sceneManager) {
        this.sceneManager = sceneManager;
        this.angleUnit = 'rad';
        this.initialJointValues = new Map();
        this.codeEditorManager = null;
        this.isUpdatingFromEditor = false;

        // Robot connection support
        this.robotConnection = null;
        this.isConnectedMode = false;
        this.controlMode = 'position';
        this.isUpdatingFromRobot = false;  // Prevent feedback loops
        this.jointIndexMap = new Map();  // joint name -> index mapping
        this.pendingJointValues = new Map(); // joint index -> staged value
        this.pendingArmTargetSource = null; // 'tcp-axis', 'tcp-free', 'tcp-rotate', or 'joint'
        this.onExecuteTcpTarget = null;
        // Desired ceiling exposed by Motion Studio. Per-joint runtime and
        // URDF/MoveIt limits remain authoritative and may reduce this value.
        // One canonical default is shared by joint commands and TCP staging.
        // setupJointControls() is called again after model/language/view changes,
        // so starting at the old 1.0 value made those actions silently raise the
        // operator's 0.3 rad/s limit.
        this.commandVelocity = 0.3;
        this.commandVelocityMaximum = 3.0;
        this.velocityInput = null;
        this.velocityValue = null;
        this.velocityLabel = null;
        this.jointSpeedOutput = null;
        this.jointSpeed = null;
        this.jointSpeedDisplay = null;
        this.jointSpeedSample = null;
        this.feedbackDisplayValues = new Map();
        this.sendPositionsButton = null;
        this.robotJointConfigs = [];
        this.gripperConfig = null;
        this.gripperUiLimits = { min: 0, max: 2.0 };
        this.dragPreview = null;
        this.dragPreviewHideTimer = null;
        this.previewRenderer = null;
        this.previewScene = null;
        this.previewCamera = null;
        this.previewModel = null;
        this.previewModelSource = null;
        this.previewAnimationFrame = null;
        this.previewCameraLocked = false;
        this.motionAnimationFrame = null;
        this.offlineDrag = null;
        this.pendingCollisionContacts = [];

    }

    /**
     * Set robot connection for real-time synchronization
     */
    setRobotConnection(robotConnection) {
        this.robotConnection = robotConnection;
    }

    /**
     * Enable/disable connected mode
     * In connected mode, slider changes are staged until Send Position is clicked
     */
    setConnectedMode(enabled, canSetZero = false) {
        this.isConnectedMode = enabled;
        this.jointSpeedSample = null;
        this.jointSpeedDisplay = null;
        this.feedbackDisplayValues.clear();
        this.showJointSpeed(null);
        this.updateMotionSpeedDisplay();

        // Update UI to reflect mode
        const container = document.getElementById('joint-controls');
        if (container) {
            container.classList.toggle('connected-mode', enabled);
        }

        this.updatePositionModeLock();
        this.updateSendButtonState();
        for (const id of ['home-joints-btn', 'set-zero-btn']) {
            const button = document.getElementById(id);
            if (button) button.disabled = !enabled || (id === 'set-zero-btn' && !canSetZero);
        }
    }

    isGripperName(name) {
        return name === 'gripper';
    }

    isGripperControlName(name) {
        return this.isGripperName(name) || this.isFingerJointName(name);
    }

    isFingerJointName(name) {
        return ['L_finger_joint', 'R_finger_joint', 'finger_left', 'finger_right'].includes(name);
    }

    hasGripperModel(model) {
        const names = model?.joints ? new Set(model.joints.keys()) : new Set();
        return (
            (names.has('L_finger_joint') && names.has('R_finger_joint')) ||
            (names.has('finger_left') && names.has('finger_right')) ||
            names.has('gripper_center_joint')
        );
    }

    createGripperJoint(config = null) {
        const lower = Number.isFinite(config?.min) ? config.min : this.gripperUiLimits.min;
        const upper = Number.isFinite(config?.max) ? config.max : this.gripperUiLimits.max;
        const currentValue = Number.isFinite(config?.currentValue)
            ? this.clampValue(config.currentValue, lower, upper) : lower;
        return {
            name: 'gripper',
            type: 'prismatic',
            limits: { lower, upper },
            currentValue,
            isVirtualGripper: true
        };
    }

    clampValue(value, lower, upper) {
        return Math.max(lower, Math.min(upper, value));
    }

    toDisplayAngle(value) {
        return this.angleUnit === 'deg' ? value * 180 / Math.PI : value;
    }

    fromDisplayAngle(value) {
        return this.angleUnit === 'deg' ? value * Math.PI / 180 : value;
    }

    /**
     * Quantise telemetry for human-readable fields with hysteresis.  The raw
     * value still drives the model and control calculations; only the text
     * readout is stabilised so encoder noise cannot toggle the last digit.
     */
    stableFeedbackDisplay(key, value, quantum) {
        if (!Number.isFinite(value)) return value;
        const previous = this.feedbackDisplayValues.get(key);
        if (Number.isFinite(previous) && Math.abs(value - previous) < quantum * 0.75) {
            return previous;
        }
        let snapped = Math.round(value / quantum) * quantum;
        if (Math.abs(snapped) < quantum * 0.5) snapped = 0;
        this.feedbackDisplayValues.set(key, snapped);
        return snapped;
    }

    applyOfflineZeroState(model) {
        if (!model) return;

        document.querySelectorAll('.joint-slider').forEach(slider => {
            const jointName = slider.getAttribute('data-joint');
            const joint = model.joints.get(jointName);
            const lower = parseFloat(slider.min);
            const upper = parseFloat(slider.max);
            const zeroValue = this.clampValue(0.0, lower, upper);

            slider.value = zeroValue;
            this.initialJointValues.set(jointName, zeroValue);
            this.applyJointToModel(model, jointName, zeroValue, true);

            if (joint) {
                joint.currentValue = zeroValue;
            }

            const control = slider.closest('.joint-control');
            if (control && control._updateDisplay) control._updateDisplay();
        });
    }

    gripperToFingerPosition(value) {
        const min = this.gripperUiLimits.min;
        const max = this.gripperUiLimits.max;
        const range = max - min || 1;
        const normalized = Math.max(0, Math.min(1, (value - min) / range));
        return normalized * GRIPPER_FINGER_TRAVEL_METERS;
    }

    getFingerJointPair(model) {
        const pairs = [
            ['L_finger_joint', 'R_finger_joint'],
            ['finger_left', 'finger_right'],
        ];
        return pairs.find(([left, right]) => model?.joints?.has(left) && model.joints.has(right)) || null;
    }

    getFingerOpenings(model) {
        const pair = this.getFingerJointPair(model);
        if (!pair) return null;
        const [leftName, rightName] = pair;
        const left = model.joints.get(leftName);
        const right = model.joints.get(rightName);
        // The canonical HT display URDF has fixed finger joints. Their visual
        // offset starts at zero and is animated locally from the virtual J7.
        const leftValue = Number.isFinite(left?.currentValue) ? left.currentValue : 0;
        const rightValue = Number.isFinite(right?.currentValue) ? right.currentValue : 0;
        return [leftValue, -rightValue];
    }

    setFingerOpenings(model, [left, right]) {
        const pair = this.getFingerJointPair(model);
        if (!pair) return;
        // Set the mimicked joint last so an offline contact can hold either jaw independently.
        for (const [name, target] of [[pair[0], left], [pair[1], -right]]) {
            const joint = model.getJoint?.(name) || model.joints.get(name);
            if (!joint) continue;
            if (joint.type === 'fixed' && (name === 'finger_left' || name === 'finger_right')) {
                const node = joint.threeObject;
                if (!node?.position?.set) continue;
                if (!Array.isArray(node.userData?.webGripperOrigin)) {
                    node.userData ||= {};
                    node.userData.webGripperOrigin = [node.position.x, node.position.y, node.position.z];
                }
                const [x, y, z] = node.userData.webGripperOrigin;
                node.position.set(x, y + target, z);
                joint.currentValue = target;
            } else {
                ModelLoaderFactory.setJointAngle(model, name, target, true, false);
            }
        }
    }

    getModelGripperAngle(model) {
        const openings = this.getFingerOpenings(model);
        if (!openings) return undefined;
        const { min, max } = this.gripperUiLimits;
        const fraction = (openings[0] + openings[1]) / (2 * GRIPPER_FINGER_TRAVEL_METERS);
        return this.clampValue(min + fraction * (max - min), min, max);
    }

    applyJointToModel(model, jointName, value, ignoreLimits = false, updateWorld = true) {
        if (!model) return;

        if (this.isGripperName(jointName)) {
            const fingerPos = this.gripperToFingerPosition(value);
            this.setFingerOpenings(model, [fingerPos, fingerPos]);
            if (updateWorld) model.threeObject?.updateMatrixWorld(true);
            return;
        }

        ModelLoaderFactory.setJointAngle(model, jointName, value, ignoreLimits, updateWorld);
    }

    /**
     * Update current backend control mode.
     * Joint commands are only allowed in Position mode.
     */
    setControlMode(mode) {
        this.controlMode = mode || 'position';
        this.updatePositionModeLock();
        this.updateSendButtonState();
    }

    isPositionModeLocked() {
        return this.isConnectedMode && this.controlMode !== 'position';
    }

    isControlLocked() {
        return this.isPositionModeLocked();
    }

    isGripperManualMode() {
        // Non-position modes intentionally lock the full Joints panel.
        return false;
    }

    canEditJointInCurrentMode(jointName) {
        // Offline mode is a fully interactive model preview. Connection is
        // required only when a command is sent to real hardware.
        if (!this.isConnectedMode) return true;
        if (this.controlMode === 'position') return true;
        return this.isGripperName(jointName) && this.isGripperManualMode();
    }

    getJointNameByIndex(jointIndex) {
        for (const [name, index] of this.jointIndexMap.entries()) {
            if (index === jointIndex) return name;
        }
        return null;
    }

    prunePendingJointValuesForMode() {
        if (!this.isControlLocked()) return;

        if (!this.isGripperManualMode()) {
            this.pendingJointValues.clear();
            return;
        }

        for (const [jointIndex] of this.pendingJointValues.entries()) {
            const jointName = this.getJointNameByIndex(jointIndex);
            if (!this.isGripperName(jointName)) {
                this.pendingJointValues.delete(jointIndex);
            }
        }
    }

    updatePositionModeLock() {
        const panel = document.getElementById('floating-joints-panel');
        const container = document.getElementById('joint-controls');
        const locked = this.isControlLocked();
        const gripperOnly = this.isPositionModeLocked() && this.isGripperManualMode();
        const fullyLocked = locked && !gripperOnly;

        if (panel) {
            panel.classList.toggle('position-mode-locked', fullyLocked);
            panel.classList.toggle('gripper-only-mode', gripperOnly);
            const content = panel.querySelector('.floating-panel-content');
            if (content) {
                content.setAttribute(
                    'data-lock-message',
                    window.i18n?.t('positionModeOnly') || 'Joint editing is available in Position mode only'
                );
            }
        }

        if (container) {
            container.setAttribute('aria-disabled', fullyLocked.toString());
            container.querySelectorAll('.joint-control').forEach(control => {
                const slider = control.querySelector('.joint-slider');
                const jointName = slider ? slider.getAttribute('data-joint') : null;
                const jointLocked = !this.canEditJointInCurrentMode(jointName);
                control.classList.toggle('joint-control-locked', jointLocked);
                control.querySelectorAll('input').forEach(element => {
                    element.disabled = jointLocked;
                });
            });
        }

        if (this.velocityInput) this.velocityInput.disabled = fullyLocked;
        if (this.velocityValue) this.velocityValue.disabled = fullyLocked;

        this.prunePendingJointValuesForMode();

        if (fullyLocked) {
            this.hideDragPreview();
        }

        this.updateSendButtonState();
    }

    /**
     * Update UI from robot state (called when receiving robot data)
     */
    updateFromRobotState(state, { updateSliders = true, updateModel = true } = {}) {
        if (!state || !state.positions) return;

        this.isUpdatingFromRobot = true;

        try {
            const positions = state.positions;
            const model = this.sceneManager?.currentModel;
            let poseChanged = false;

            document.querySelectorAll('.joint-slider').forEach((slider) => {
                const jointName = slider.getAttribute('data-joint');
                const jointIndex = Number(slider.getAttribute('data-joint-index'));
                let robotPosition;

                if (this.isGripperName(jointName)) {
                    if (state.gripper_position === undefined) return;
                    robotPosition = state.gripper_position;
                } else {
                    if (jointIndex >= positions.length) return;
                    robotPosition = positions[jointIndex];
                }

                const pendingPosition = this.pendingJointValues.get(jointIndex);
                const displayPosition = pendingPosition !== undefined ? pendingPosition : robotPosition;
                const control = slider.closest('.joint-control');

                // Check if value input is currently focused (user is typing)
                const valueInput = control?.querySelector('.joint-value-input');
                const isInputFocused = valueInput && document.activeElement === valueInput;

                // Keep staged slider values visible, but keep the 3D model on real robot state.
                if (updateSliders) slider.value = displayPosition;

                // Only update value display if user is NOT typing
                if (updateSliders && control && control._updateDisplay && !isInputFocused) {
                    control._updateDisplay(displayPosition);
                }

                if (updateModel && jointName && model && Number.isFinite(robotPosition)) {
                    const getPosition = () => this.isGripperName(jointName) && model.joints
                        ? this.getModelGripperAngle(model) : model.joints?.get(jointName)?.currentValue;
                    const previous = getPosition();
                    if (Math.abs(previous - robotPosition) <= 1e-7) return;
                    this.applyJointToModel(model, jointName, robotPosition, false, false);
                    poseChanged ||= previous === undefined || Math.abs(previous - getPosition()) > 1e-7;
                }
            });

            if (poseChanged) this.sceneManager.redraw();
        } finally {
            this.isUpdatingFromRobot = false;
        }
    }

    /** Update only the Three.js joints, avoiding DOM work on every render frame. */
    updateModelFromRobotState(state) {
        const model = this.sceneManager?.currentModel;
        if (!model || !Array.isArray(state?.positions)) return;
        let poseChanged = false;
        for (let index = 0; index < Math.min(6, state.positions.length); index += 1) {
            const value = state.positions[index];
            const name = this.robotJointConfigs[index]?.name || `joint${index + 1}`;
            const previous = model.joints?.get(name)?.currentValue;
            if (!Number.isFinite(value) || (Number.isFinite(previous) && Math.abs(previous - value) <= 1e-7)) continue;
            this.applyJointToModel(model, name, value, false, false);
            poseChanged = true;
        }
        if (Number.isFinite(state.gripper_position)) {
            const previous = this.getModelGripperAngle(model);
            if (!Number.isFinite(previous) || Math.abs(previous - state.gripper_position) > 1e-7) {
                this.applyJointToModel(model, 'gripper', state.gripper_position, false, false);
                poseChanged = true;
            }
        }
        if (poseChanged) this.sceneManager.redraw();
    }

    /**
     * Set code editor manager reference
     */
    setCodeEditorManager(codeEditorManager) {
        this.codeEditorManager = codeEditorManager;
    }

    /**
     * Update XML content in editor (URDF format only)
     */
    updateEditorXML(jointName, limits) {
        if (this.isUpdatingFromEditor) return;
        if (!this.codeEditorManager) return;

        const editor = this.codeEditorManager.getEditor();
        if (!editor) return;

        const currentContent = editor.getValue();
        if (!currentContent || !currentContent.includes('<robot')) return;

        this.isUpdatingFromEditor = true;

        try {
            const updatedXML = XMLUpdater.updateURDFJointLimits(currentContent, jointName, limits);
            if (updatedXML !== currentContent) {
                const cursorPos = editor.view.state.selection.main.head;
                editor.setValue(updatedXML);
                try {
                    const maxPos = editor.view.state.doc.length;
                    const newPos = Math.min(cursorPos, maxPos);
                    editor.view.dispatch({
                        selection: { anchor: newPos, head: newPos }
                    });
                } catch (e) {}
            }
        } catch (error) {
            console.error('Failed to update editor XML:', error);
        } finally {
            setTimeout(() => { this.isUpdatingFromEditor = false; }, 100);
        }
    }

    /**
     * Setup joint controls
     */
    setupJointControls(model, robotConfig = null) {
        const container = document.getElementById('joint-controls');
        if (!container) return;

        container.innerHTML = '';
        const motionControls = document.getElementById('workspace-motion-controls') || container;
        if (motionControls !== container) motionControls.replaceChildren();
        this.pendingJointValues.clear();
        this.sendPositionsButton = null;
        this.velocityInput = null;
        this.velocityValue = null;
        this.velocityLabel = null;
        this.jointSpeedOutput = null;
        this.destroyDragPreview();

        // Build joint index mapping if robot config provided
        this.jointIndexMap.clear();
        this.robotJointConfigs = [];
        this.gripperConfig = null;
        if (robotConfig && robotConfig.joints) {
            this.robotJointConfigs = robotConfig.joints.filter(jc => jc.kind !== 'gripper');
            this.gripperConfig = robotConfig.joints.find(jc => jc.kind === 'gripper' || jc.name === 'gripper') || null;
            const configuredVelocityLimits = robotConfig.joints
                .filter(jc => jc.kind !== 'gripper')
                .map(jc => Number(jc.velocity_max))
                .filter(value => Number.isFinite(value) && value > 0);
            this.commandVelocityMaximum = configuredVelocityLimits.length > 0
                ? Math.min(...configuredVelocityLimits) : 1.0;
            this.commandVelocity = Math.min(
                this.commandVelocity, this.commandVelocityMaximum
            );
            robotConfig.joints.forEach((jc) => {
                this.jointIndexMap.set(jc.name, jc.index);
            });
        }

        if (!model || !model.joints || model.joints.size === 0) {
            const emptyState = document.createElement('div');
            emptyState.className = 'empty-state';
            emptyState.dataset.i18n = 'noModel';
            emptyState.textContent = window.i18n ? window.i18n.t('noModel') : 'No model loaded';
            container.appendChild(emptyState);
            return;
        }

        let controlsToCreate = [];
        if (this.robotJointConfigs.length > 0) {
            controlsToCreate = this.robotJointConfigs.flatMap(({ name, index }) => {
                const joint = model.joints.get(name);
                return joint?.type === 'revolute' ? [{ joint, index }] : [];
            });

            if (this.gripperConfig) {
                controlsToCreate.push({
                    joint: this.createGripperJoint(this.gripperConfig),
                    index: this.gripperConfig.index
                });
            }
        } else {
            let fallbackIndex = 0;
            model.joints.forEach((joint, name) => {
                if (joint.type === 'fixed' || this.isGripperControlName(name)) return;
                controlsToCreate.push({ joint, index: fallbackIndex++ });
            });
            if (this.hasGripperModel(model)) {
                controlsToCreate.push({
                    joint: this.createGripperJoint(),
                    index: fallbackIndex
                });
            }
        }

        if (controlsToCreate.length === 0) {
            const emptyState = document.createElement('div');
            emptyState.className = 'empty-state';
            emptyState.dataset.i18n = 'noControllableJoints';
            emptyState.textContent = window.i18n ? window.i18n.t('noControllableJoints') : 'No controllable joints';
            container.appendChild(emptyState);
            return;
        }

        motionControls.appendChild(this.createSendPositionControl());
        this.updatePositionModeLock();
        this.updateSendButtonState();

        // Save initial joint values
        this.initialJointValues.clear();
        controlsToCreate.forEach(({ joint, index }) => {
            const limits = joint.limits || {};
            const lower = limits.lower !== undefined ? limits.lower : -Math.PI;
            const upper = limits.upper !== undefined ? limits.upper : Math.PI;
            const initialValue = robotConfig ?
                (joint.currentValue !== undefined ? joint.currentValue : lower) :
                this.clampValue(0.0, lower, upper);
            this.initialJointValues.set(joint.name, initialValue);
            if (!robotConfig) {
                this.applyJointToModel(model, joint.name, initialValue, true);
                if (!this.isGripperName(joint.name)) {
                    joint.currentValue = initialValue;
                }
            }

            if (!this.jointIndexMap.has(joint.name)) {
                this.jointIndexMap.set(joint.name, index);
            }
        });

        // Create controls for each joint
        controlsToCreate.forEach(({ joint, index }) => {
            const control = this.createJointControl(joint, model, index);
            container.appendChild(control);
        });

        if (!robotConfig) {
            this.applyOfflineZeroState(model);
        }

        this.updatePositionModeLock();
    }

    /**
     * Create joint control element
     */
    createJointControl(joint, model, jointIndex) {
        const div = document.createElement('div');
        div.className = 'joint-control';
        if (this.isGripperName(joint.name)) div.classList.add('gripper-control');
        div.setAttribute('data-joint-index', jointIndex);
        const isGripper = this.isGripperName(joint.name);

        // Header row: name + value
        const header = document.createElement('div');
        header.className = 'joint-header';

        const name = document.createElement('div');
        name.className = 'joint-name';
        name.textContent = isGripper
            ? (window.i18n?.t('gripperJ7') || 'Gripper J7')
            : joint.name;
        if (isGripper) name.dataset.i18n = 'gripperJ7';
        name.title = joint.name;

        header.appendChild(name);

        // Slider row
        const sliderRow = document.createElement('div');
        sliderRow.className = 'joint-slider-row';

        const limits = joint.limits || {};
        let lower = limits.lower !== undefined ? limits.lower : -Math.PI;
        let upper = limits.upper !== undefined ? limits.upper : Math.PI;

        if (joint.type === 'continuous') {
            lower = -Math.PI;
            upper = Math.PI;
        }

        const slider = document.createElement('input');
        slider.type = 'range';
        slider.className = 'joint-slider';
        slider.setAttribute('data-joint', joint.name);
        slider.setAttribute('data-joint-index', jointIndex);
        slider.min = lower;
        slider.max = upper;

        let initialValue = this.initialJointValues.get(joint.name);
        if (initialValue === undefined) {
            initialValue = joint.currentValue !== undefined ? joint.currentValue : (lower + upper) / 2;
        }
        slider.value = initialValue;
        slider.step = (upper - lower) / 1000;

        // Min/max labels
        const minLabel = document.createElement('input');
        minLabel.type = 'number';
        minLabel.className = 'joint-limit-min editable-limit';
        minLabel.step = '0.01';
        minLabel.title = 'Click to edit min limit';

        const maxLabel = document.createElement('input');
        maxLabel.type = 'number';
        maxLabel.className = 'joint-limit-max editable-limit';
        maxLabel.step = '0.01';
        maxLabel.title = 'Click to edit max limit';

        // Value input
        const valueInput = document.createElement('input');
        valueInput.type = 'number';
        valueInput.className = 'joint-value-input';
        valueInput.setAttribute('data-joint-input', joint.name);
        valueInput.step = this.angleUnit === 'deg' ? '0.1' : '0.0001';

        const valueUnit = document.createElement('span');
        valueUnit.className = 'joint-value-unit';
        valueUnit.textContent = this.angleUnit === 'deg' ? '°' : 'rad';

        const setInputValue = (input, value) => {
            if (input.value !== value) input.value = value;
        };

        const updateLabels = () => {
            const currentMin = parseFloat(slider.min);
            const currentMax = parseFloat(slider.max);
            if (this.angleUnit === 'deg') {
                setInputValue(minLabel, this.toDisplayAngle(currentMin).toFixed(1));
                setInputValue(maxLabel, this.toDisplayAngle(currentMax).toFixed(1));
            } else {
                setInputValue(minLabel, currentMin.toFixed(2));
                setInputValue(maxLabel, currentMax.toFixed(2));
            }
        };

        const updateValueInput = (feedbackValue = undefined) => {
            const value = Number.isFinite(feedbackValue) ? feedbackValue : parseFloat(slider.value);
            const displayValue = this.toDisplayAngle(value);
            const quantum = this.angleUnit === 'deg' ? 0.1 : 0.0001;
            const stableValue = Number.isFinite(feedbackValue)
                ? this.stableFeedbackDisplay(`joint:${joint.name}:${this.angleUnit}`, displayValue, quantum)
                : displayValue;
            const decimals = this.angleUnit === 'deg' ? 1 : 4;
            const text = stableValue.toFixed(decimals);
            setInputValue(valueInput, Number(text) === 0 ? (0).toFixed(decimals) : text);
        };

        updateLabels();
        updateValueInput();

        // Min limit change handler
        minLabel.addEventListener('change', () => {
            let inputValue = parseFloat(minLabel.value);
            if (isNaN(inputValue)) { updateLabels(); return; }

            let valueInRad = this.fromDisplayAngle(inputValue);
            const currentMax = parseFloat(slider.max);
            if (valueInRad >= currentMax) { updateLabels(); return; }

            slider.min = valueInRad;
            slider.step = (slider.max - slider.min) / 1000;

            if (joint.limits) joint.limits.lower = valueInRad;
            if (!isGripper) this.updateEditorXML(joint.name, { lower: valueInRad });

            const currentValue = parseFloat(slider.value);
            if (currentValue < valueInRad) {
                slider.value = valueInRad;
                this.handleJointChange(joint.name, valueInRad, jointIndex, model, { markPending: true });
            }
            updateLabels();
        });

        // Max limit change handler
        maxLabel.addEventListener('change', () => {
            let inputValue = parseFloat(maxLabel.value);
            if (isNaN(inputValue)) { updateLabels(); return; }

            let valueInRad = this.fromDisplayAngle(inputValue);
            const currentMin = parseFloat(slider.min);
            if (valueInRad <= currentMin) { updateLabels(); return; }

            slider.max = valueInRad;
            slider.step = (slider.max - slider.min) / 1000;

            if (joint.limits) joint.limits.upper = valueInRad;
            if (!isGripper) this.updateEditorXML(joint.name, { upper: valueInRad });

            const currentValue = parseFloat(slider.value);
            if (currentValue > valueInRad) {
                slider.value = valueInRad;
                this.handleJointChange(joint.name, valueInRad, jointIndex, model, { markPending: true });
            }
            updateLabels();
        });

        // Build slider container
        const sliderContainer = document.createElement('div');
        sliderContainer.className = 'joint-slider-container';
        sliderContainer.appendChild(slider);

        const valueInputContainer = document.createElement('div');
        valueInputContainer.className = 'joint-value-input-container';
        valueInputContainer.appendChild(valueInput);
        valueInputContainer.appendChild(valueUnit);

        sliderRow.appendChild(minLabel);
        sliderRow.appendChild(sliderContainer);
        sliderRow.appendChild(maxLabel);
        sliderRow.appendChild(valueInputContainer);

        // Slider events with robot integration
        slider.addEventListener('mousedown', () => {
            if (this.sceneManager.axesManager) {
                this.sceneManager.axesManager.showOnlyJointAxis(joint);
            }
        });

        slider.addEventListener('mouseup', () => {
            if (this.sceneManager.axesManager) {
                this.sceneManager.axesManager.restoreAllJointAxes();
            }
        });

        slider.addEventListener('pointerdown', () => {
            this.showDragPreview(joint.name, parseFloat(slider.value), slider);
            window.addEventListener('pointerup', () => this.hideDragPreview(), { once: true });
        });

        // Main slider input handler
        slider.addEventListener('input', () => {
            if (this.isUpdatingFromRobot) return;  // Don't send back to robot

            const value = parseFloat(slider.value);
            this.handleJointChange(joint.name, value, jointIndex, model, { markPending: true });
            this.updateDragPreview(joint.name, value, slider);
            updateValueInput();
        });

        // Stage a typed value before the user clicks Send Position.
        valueInput.addEventListener('input', () => {
            if (this.isUpdatingFromRobot) return;

            let inputValue = parseFloat(valueInput.value);
            if (!Number.isFinite(inputValue)) return;

            let valueInRad = this.fromDisplayAngle(inputValue);
            const currentMin = parseFloat(slider.min);
            const currentMax = parseFloat(slider.max);
            valueInRad = Math.max(currentMin, Math.min(currentMax, valueInRad));

            slider.value = valueInRad;
            this.handleJointChange(joint.name, valueInRad, jointIndex, model, { markPending: true });
        });
        valueInput.addEventListener('change', updateValueInput);

        // Save update function for external updates
        div._updateDisplay = (feedbackValue = undefined) => {
            updateValueInput(feedbackValue);
            updateLabels();
            valueInput.step = this.angleUnit === 'deg' ? '0.1' : '0.0001';
            valueUnit.textContent = this.angleUnit === 'deg' ? '°' : 'rad';
        };

        div.appendChild(header);
        div.appendChild(sliderRow);

        return div;
    }

    /**
     * Create the command button for staged joint positions.
     */
    createSendPositionControl() {
        const row = document.createElement('div');
        row.className = 'joint-send-control';

        const velocityControl = document.createElement('div');
        velocityControl.className = 'joint-velocity-control';

        const velocityHeader = document.createElement('div');
        velocityHeader.className = 'joint-velocity-header';

        const velocityLabel = document.createElement('span');
        velocityLabel.className = 'joint-velocity-label';

        const velocityValue = document.createElement('input');
        velocityValue.type = 'number';
        velocityValue.className = 'joint-velocity-value';
        velocityValue.step = '0.01';

        const velocitySlider = document.createElement('input');
        velocitySlider.type = 'range';
        velocitySlider.className = 'joint-velocity-slider';
        velocitySlider.min = '0.1';
        velocitySlider.max = this.commandVelocityMaximum.toString();
        velocitySlider.step = '0.05';
        velocitySlider.value = this.commandVelocity.toString();

        const applyVelocity = (value, updateSlider = true) => {
            const min = parseFloat(velocitySlider.min);
            const max = parseFloat(velocitySlider.max);
            const fallback = Number.isFinite(this.commandVelocity) ? this.commandVelocity : 0.3;
            const nextValue = Number.isNaN(value) ? fallback : Math.max(min, Math.min(max, value));
            this.commandVelocity = nextValue;
            velocityValue.value = this.toDisplayAngle(this.commandVelocity).toFixed(2);
            if (updateSlider) velocitySlider.value = this.commandVelocity.toString();
        };

        velocitySlider.addEventListener('input', () => {
            applyVelocity(parseFloat(velocitySlider.value), false);
        });

        velocityValue.addEventListener('change', () => {
            const value = parseFloat(velocityValue.value);
            if (value <= Number(velocityValue.min)) applyVelocity(Number(velocitySlider.min));
            else if (value >= Number(velocityValue.max)) applyVelocity(Number(velocitySlider.max));
            else applyVelocity(this.fromDisplayAngle(value));
        });

        velocityValue.addEventListener('keydown', (event) => {
            if (event.key === 'Enter') {
                velocityValue.blur();
            }
        });

        velocityHeader.appendChild(velocityLabel);
        velocityHeader.appendChild(velocityValue);
        velocityControl.appendChild(velocityHeader);
        velocityControl.appendChild(velocitySlider);

        const speedRow = document.createElement('div');
        speedRow.className = 'joint-velocity-header joint-speed-readout';
        const speedLabel = document.createElement('span');
        speedLabel.dataset.i18n = 'currentJointSpeed';
        speedLabel.textContent = window.i18n.t('currentJointSpeed');
        speedLabel.className = 'joint-velocity-label';
        const speedValue = document.createElement('span');
        speedValue.className = 'joint-speed-value';
        speedRow.append(speedLabel, speedValue);
        velocityControl.appendChild(speedRow);
        this.jointSpeedOutput = speedValue;
        this.showJointSpeed(this.jointSpeed);

        const button = document.createElement('button');
        button.type = 'button';
        button.className = 'control-button joint-send-button';
        button.dataset.i18n = 'sendPosition';
        button.textContent = window.i18n?.t('sendPosition') || 'Send Position';
        button.disabled = true;
        button.addEventListener('click', () => this.sendPendingJointPositions());

        row.appendChild(velocityControl);
        row.appendChild(button);
        const hint = document.createElement('small');
        hint.className = 'joint-send-hint';
        row.appendChild(hint);
        this.velocityInput = velocitySlider;
        this.velocityValue = velocityValue;
        this.velocityLabel = velocityLabel;
        this.updateMotionSpeedDisplay();
        this.sendPositionsButton = button;
        this.sendPositionHint = hint;
        this.updateSendButtonState();

        return row;
    }

    updateMotionSpeedDisplay() {
        if (!this.velocityValue) return;
        const unit = this.angleUnit === 'deg' ? '°/s' : 'rad/s';
        const label = window.i18n.format('jointMotionSpeed', { unit });
        const help = window.i18n.t(this.isConnectedMode ? 'jointMotionSpeedHardware' : 'jointMotionSpeedOffline');
        this.velocityLabel.textContent = label;
        this.velocityInput.title = help;
        this.velocityValue.title = help;
        this.velocityInput.setAttribute('aria-label', label);
        this.velocityValue.setAttribute('aria-label', label);
        this.velocityValue.min = this.toDisplayAngle(Number(this.velocityInput.min)).toFixed(2);
        this.velocityValue.max = this.toDisplayAngle(Number(this.velocityInput.max)).toFixed(2);
        this.velocityValue.value = this.toDisplayAngle(this.commandVelocity).toFixed(2);
    }

    showJointSpeed(speed) {
        this.jointSpeed = speed;
        if (!this.jointSpeedOutput) return;
        const unit = this.angleUnit === 'deg' ? '°/s' : 'rad/s';
        let displaySpeed = speed;
        if (Number.isFinite(speed)) {
            const magnitude = Math.abs(speed);
            const zeroThreshold = this.jointSpeedDisplay === 0
                ? SPEED_DISPLAY_ZERO_EXIT_RAD_S : SPEED_DISPLAY_ZERO_ENTER_RAD_S;
            displaySpeed = magnitude < zeroThreshold ? 0 : magnitude;
            this.jointSpeedDisplay = displaySpeed;
        } else {
            this.jointSpeedDisplay = null;
        }
        const value = displaySpeed === null ? '—' : `${this.toDisplayAngle(displaySpeed).toFixed(2)} ${unit}`;
        if (this.jointSpeedOutput.textContent !== value) this.jointSpeedOutput.textContent = value;
    }

    sampleJointSpeed(model, timestamp) {
        if (!this.jointSpeedOutput) return;
        const connected = this.isConnectedMode && this.robotConnection?.isConnected();
        const sample = this.jointSpeedSample;
        const sameSource = sample?.model === model && sample.connected === connected;
        const elapsed = sameSource ? timestamp - sample.timestamp : Infinity;
        if (elapsed < SPEED_SAMPLE_INTERVAL_MS) return;

        let speed = null;
        const positions = new Map();
        if (connected) {
            for (let id = 1; id <= 6; id++) {
                const motor = this.robotConnection.motors.get(id);
                if (!motor?.online || !Number.isFinite(motor.velocity)) continue;
                speed = Math.max(speed ?? 0, Math.abs(motor.velocity));
            }
        } else if (model) {
            for (const [name, joint] of model.joints) {
                if ((joint.type !== 'revolute' && joint.type !== 'continuous') ||
                    this.isGripperControlName(name) || !Number.isFinite(joint.currentValue)) continue;
                positions.set(name, joint.currentValue);
                const previous = sample?.positions.get(name);
                if (elapsed <= SPEED_SAMPLE_MAX_GAP_MS && previous !== undefined) {
                    speed = Math.max(speed ?? 0, Math.abs(joint.currentValue - previous) * 1000 / elapsed);
                }
            }
        }
        this.jointSpeedSample = { model, connected, timestamp, positions };
        this.showJointSpeed(speed);
    }

    /**
     * Show a small floating position preview next to the joint row while dragging.
     */
    showDragPreview(jointName, value, anchorEl) {
        if (!this.dragPreview) {
            this.dragPreview = document.createElement('div');
            this.dragPreview.className = 'joint-drag-preview';
            this.dragPreview.innerHTML = `
                <canvas class="joint-drag-preview-canvas"></canvas>
            `;
            document.body.appendChild(this.dragPreview);
            this.setupPreviewRenderer();
        }
        this.dragPreview.classList.remove('hidden');

        if (this.dragPreviewHideTimer) {
            clearTimeout(this.dragPreviewHideTimer);
            this.dragPreviewHideTimer = null;
        }

        this.updateDragPreview(jointName, value, anchorEl);
        requestAnimationFrame(() => {
            this.dragPreview.classList.add('visible');
        });
    }

    updateDragPreview(jointName, value, anchorEl) {
        if (!this.dragPreview || Number.isNaN(value)) return;

        const control = anchorEl.closest('.joint-control');
        const rect = (control || anchorEl).getBoundingClientRect();
        this.dragPreview.style.left = `${rect.right + 24}px`;
        this.dragPreview.style.top = `${rect.top + rect.height / 2}px`;

        this.updatePreviewModel(jointName, value);
        this.renderPreview();
    }

    hideDragPreview() {
        if (!this.dragPreview) return;

        this.dragPreview.classList.remove('visible');
        if (this.dragPreviewHideTimer) {
            clearTimeout(this.dragPreviewHideTimer);
        }
        this.dragPreviewHideTimer = setTimeout(() => {
            if (this.dragPreview && !this.dragPreview.classList.contains('visible')) {
                this.dragPreview.classList.add('hidden');
            }
            this.dragPreviewHideTimer = null;
        }, 180);
    }

    setupPreviewRenderer() {
        const canvas = this.dragPreview?.querySelector('.joint-drag-preview-canvas');
        if (!canvas) return;

        this.previewScene = new THREE.Scene();
        this.previewCamera = new THREE.PerspectiveCamera(38, 260 / 220, 0.01, 1000);

        this.previewRenderer = new THREE.WebGLRenderer({
            canvas,
            antialias: true,
            alpha: true
        });
        this.previewRenderer.setPixelRatio(1);
        this.previewRenderer.setSize(260, 220, false);

        const ambient = new THREE.AmbientLight(0xffffff, 1.4);
        const key = new THREE.DirectionalLight(0xffffff, 1.2);
        key.position.set(3, 4, 5);
        this.previewScene.add(ambient);
        this.previewScene.add(key);
    }

    ensurePreviewModel() {
        const sourceModel = this.sceneManager.currentModel;
        if (!sourceModel || !sourceModel.threeObject || !this.previewScene) return null;

        if (this.previewModel && this.previewModelSource === sourceModel) {
            return this.previewModel;
        }

        if (this.previewModel?.previewRoot) {
            this.previewScene.remove(this.previewModel.previewRoot);
        }

        this.previewModel = this.cloneJointModel(sourceModel);
        const previewRoot = new THREE.Object3D();
        if (this.sceneManager.world) {
            previewRoot.rotation.copy(this.sceneManager.world.rotation);
        }
        previewRoot.add(this.previewModel.threeObject);
        this.previewModel.previewRoot = previewRoot;
        this.previewModelSource = sourceModel;
        this.previewScene.add(previewRoot);
        this.fitPreviewCamera(this.previewModel);
        return this.previewModel;
    }

    cloneJointModel(sourceModel) {
        const objectClone = sourceModel.threeObject.clone(true);
        const cloneMap = new Map();
        const sourceObjects = [];
        const cloneObjects = [];
        sourceModel.threeObject.traverse(obj => sourceObjects.push(obj));
        objectClone.traverse(obj => cloneObjects.push(obj));
        sourceObjects.forEach((sourceObj, index) => {
            if (cloneObjects[index]) cloneMap.set(sourceObj.uuid, cloneObjects[index]);
        });

        const clonedJoints = new Map();
        sourceModel.joints?.forEach((joint, name) => {
            const clonedJoint = { ...joint };
            if (joint.threeObject) {
                clonedJoint.threeObject = cloneMap.get(joint.threeObject.uuid) || null;
            }
            clonedJoints.set(name, clonedJoint);
        });

        const clonedLinks = new Map();
        sourceModel.links?.forEach((link, name) => {
            const clonedLink = { ...link };
            if (link.threeObject) {
                clonedLink.threeObject = cloneMap.get(link.threeObject.uuid) || null;
            }
            clonedLinks.set(name, clonedLink);
        });

        return {
            ...sourceModel,
            threeObject: objectClone,
            links: clonedLinks,
            joints: clonedJoints,
            rootLink: sourceModel.rootLink,
            getLink(name) {
                return clonedLinks.get(name);
            },
            getJoint(name) {
                return clonedJoints.get(name);
            }
        };
    }

    updatePreviewModel(activeJointName, activeValue) {
        const model = this.ensurePreviewModel();
        if (!model) return;

        document.querySelectorAll('.joint-slider').forEach(slider => {
            const name = slider.getAttribute('data-joint');
            const index = Number(slider.getAttribute('data-joint-index'));
            let value = this.pendingJointValues.get(index);
            if (name === activeJointName) value = activeValue;
            if (value === undefined) value = parseFloat(slider.value);

            if (name && !Number.isNaN(value)) {
                this.applyJointToModel(model, name, value, true);
            }
        });
        // The arm's world-space bounds change substantially across poses.
        // Re-fit after every staged update so the inset never crops a link.
        this.fitPreviewCamera(model);
    }

    fitPreviewCamera(model) {
        const object3d = model?.previewRoot || model?.threeObject;
        if (!this.previewCamera || !object3d) return;

        object3d.updateMatrixWorld(true);
        const bbox = new THREE.Box3().setFromObject(object3d);
        if (bbox.isEmpty()) return;

        const sphere = bbox.getBoundingSphere(new THREE.Sphere());
        const lookAt = sphere.center;
        const verticalFov = THREE.MathUtils.degToRad(this.previewCamera.fov);
        const horizontalFov = 2 * Math.atan(
            Math.tan(verticalFov / 2) * this.previewCamera.aspect
        );
        const limitingFov = Math.min(verticalFov, horizontalFov);
        const distance = Math.max(
            0.25,
            sphere.radius / Math.max(Math.sin(limitingFov / 2), 0.1) * 1.12,
        );
        const direction = new THREE.Vector3(1.35, 1.0, 1.2).normalize();

        this.previewCamera.position.copy(lookAt).add(direction.multiplyScalar(distance));
        this.previewCamera.near = Math.max(distance / 100, 0.01);
        this.previewCamera.far = distance * 100;
        this.previewCamera.lookAt(lookAt);
        this.previewCamera.updateProjectionMatrix();
    }

    getBaseTowardLink1Focus(model, bbox, size) {
        const baseLink = this.findPreviewLink(model, ['base_link', 'base', 'Link_0', 'link0']);
        const link1 = this.findPreviewLink(model, ['link1', 'Link_1', 'link_1', 'Link1']);
        const fallback = bbox.getCenter(new THREE.Vector3());
        fallback.y = bbox.min.y + size.y * 0.12;

        if (!baseLink?.threeObject || !link1?.threeObject) {
            return fallback;
        }

        baseLink.threeObject.updateMatrixWorld(true);
        link1.threeObject.updateMatrixWorld(true);

        const basePos = baseLink.threeObject.getWorldPosition(new THREE.Vector3());
        const link1Box = new THREE.Box3().setFromObject(link1.threeObject);
        const link1Pos = link1Box.isEmpty()
            ? link1.threeObject.getWorldPosition(new THREE.Vector3())
            : link1Box.getCenter(new THREE.Vector3());

        const direction = link1Pos.clone().sub(basePos);
        if (direction.lengthSq() < 1e-8) return fallback;

        direction.normalize();
        return basePos.add(direction.multiplyScalar(size.length() * 0.15));
    }

    findPreviewLink(model, names) {
        for (const name of names) {
            if (model.links?.has(name)) return model.links.get(name);
        }

        if (!model.links) return null;

        const normalizedNames = names.map(name => name.toLowerCase().replace(/[_\-\s]/g, ''));
        for (const [name, link] of model.links.entries()) {
            const normalized = name.toLowerCase().replace(/[_\-\s]/g, '');
            if (normalizedNames.includes(normalized)) return link;
        }

        return null;
    }

    renderPreview() {
        if (!this.previewRenderer || !this.previewScene || !this.previewCamera) return;
        if (this.previewAnimationFrame) cancelAnimationFrame(this.previewAnimationFrame);
        this.previewAnimationFrame = requestAnimationFrame(() => {
            try {
                this.previewRenderer.render(this.previewScene, this.previewCamera);
            } catch (error) {
                console.warn('[JointControlsUI] Preview render failed:', error);
                this.hideDragPreview();
            }
            this.previewAnimationFrame = null;
        });
    }

    destroyDragPreview() {
        if (this.motionAnimationFrame) {
            cancelAnimationFrame(this.motionAnimationFrame);
            this.motionAnimationFrame = null;
            this.sceneManager.materialScene?.endClosing();
        }
        if (this.previewAnimationFrame) {
            cancelAnimationFrame(this.previewAnimationFrame);
            this.previewAnimationFrame = null;
        }

        if (this.previewRenderer) {
            this.previewRenderer.dispose();
            this.previewRenderer = null;
        }

        this.previewScene = null;
        this.previewCamera = null;
        this.previewModel = null;
        this.previewModelSource = null;
        this.previewCameraLocked = false;

        if (this.dragPreview) {
            this.dragPreview.remove();
            this.dragPreview = null;
        }
    }

    /** Enable target execution when staged joint edits exist. */
    updateSendButtonState() {
        if (!this.sendPositionsButton) return;
        const gripperIndex = this.jointIndexMap.get('gripper');
        const hasGripperPending = gripperIndex !== undefined && this.pendingJointValues.has(gripperIndex);
        const canApplyOffline = !this.isConnectedMode &&
            Boolean(this.sceneManager?.currentModel) &&
            this.pendingJointValues.size > 0;
        const canSendHardware = this.isConnectedMode &&
            this.robotConnection &&
            this.robotConnection.isConnected() &&
            this.robotConnection.canSendMotion() &&
            (
                (this.controlMode === 'position' && this.pendingJointValues.size > 0) ||
                (this.isGripperManualMode() && hasGripperPending)
            );
        const collision = this.hasPendingArmTargets()
            ? this.validatePendingMotion(false) : { ok: true, contacts: [] };
        this.pendingCollisionContacts = collision.contacts || [];
        const canSend = (canApplyOffline || canSendHardware) && collision.ok;

        this.sendPositionsButton.disabled = !canSend;
        this.sendPositionsButton.classList.toggle('active', canSend);
        const hasPending = this.pendingJointValues.size > 0;
        const directFeedbackMissing = this.isConnectedMode && hasPending &&
            this.robotConnection?.connectionType === 'witd' &&
            !this.robotConnection.hasValidDirectFeedback();
        const hardwareNotEnabled = this.isConnectedMode && hasPending &&
            this.robotConnection?.isConnected() && !directFeedbackMissing &&
            !this.robotConnection.canSendMotion();
        const hintKey = !collision.ok ? 'collisionCommandBlocked'
            : this.isControlLocked() ? 'positionModeOnly'
                : directFeedbackMissing ? 'sendPositionFeedbackMissing'
                    : hardwareNotEnabled ? 'sendPositionEnableRequired'
                        : 'sendPositionNoTarget';
        this.sendPositionHint.hidden = canSend;
        if (!canSend) {
            const contact = this.pendingCollisionContacts[0];
            this.sendPositionHint.textContent = `${window.i18n.t(hintKey)}${contact ? ` · ${contact}` : ''}`;
        }
    }

    hasPendingArmTargets() {
        for (const [name, index] of this.jointIndexMap) {
            if (/^joint[1-6]$/.test(name) && this.pendingJointValues.has(index)) return true;
        }
        return false;
    }

    canExecutePendingArm() {
        return Boolean(this.isConnectedMode &&
            this.robotConnection?.isConnected() && this.robotConnection.canSendMotion() &&
            this.controlMode === 'position' && this.hasPendingArmTargets());
    }

    /** Stage the current 3D arm pose without sending it to hardware. */
    stageArmTargetsFromModel(model, source = 'joint') {
        if (!this.isConnectedMode || !model) return false;
        let staged = false;
        for (const slider of document.querySelectorAll('.joint-slider[data-joint]')) {
            const name = slider.dataset.joint;
            if (!/^joint[1-6]$/.test(name)) continue;
            const index = Number(slider.dataset.jointIndex);
            const value = model.joints.get(name)?.currentValue;
            if (!Number.isFinite(index) || !Number.isFinite(value)) continue;
            this.pendingJointValues.set(index, value);
            slider.value = value;
            slider.closest('.joint-control')?._updateDisplay?.();
            staged = true;
        }
        if (staged) {
            this.pendingArmTargetSource = source;
            this.updateSendButtonState();
        }
        return staged;
    }

    getPendingTargets(model) {
        const targets = new Map();
        if (!model) return targets;
        for (const [jointIndex, value] of this.pendingJointValues.entries()) {
            const jointName = this.getJointNameByIndex(jointIndex);
            if (jointName && Number.isFinite(value)) targets.set(jointName, value);
        }
        return targets;
    }

    /**
     * Return the pose currently shown as the arm target. Pending slider/TCP
     * edits override measured feedback so teaching can record an offline or
     * not-yet-sent simulation target explicitly.
     */
    getTeachingTargetPositions(model = this.sceneManager?.currentModel) {
        let values = model
            ? Array.from({ length: 6 }, (_, index) =>
                Number(model.joints.get(`joint${index + 1}`)?.currentValue))
            : null;
        if (!values?.every(Number.isFinite)) {
            const state = this.robotConnection?.getState();
            const feedback = state?.measured_positions ?? state?.positions;
            values = Array.isArray(feedback) && feedback.length >= 6
                ? feedback.slice(0, 6) : null;
        }
        if (!values?.every(Number.isFinite)) return null;
        for (const [index, value] of this.pendingJointValues.entries()) {
            if (index >= 0 && index < 6 && Number.isFinite(value)) values[index] = value;
        }
        return values;
    }

    /** Validate the staged J1-J6 target against the same collision model used by TCP. */
    validatePendingMotion(swept = true) {
        const model = this.sceneManager?.currentModel;
        if (!model?.threeObject) return { ok: true, contacts: [] };
        const targets = this.getPendingTargets(model);
        for (const name of [...targets.keys()]) {
            if (!/^joint[1-6]$/.test(name)) targets.delete(name);
        }
        if (!targets.size) return { ok: true, contacts: [] };

        const { probe, frame, check } = this.createFrameProbe(model, true);
        this.alignFrameProbe(model, frame);
        const starts = new Map();
        let maxDelta = 0;
        for (const [name, source] of model.joints) {
            const value = Number(source.currentValue);
            if (probe.joints.has(name) && Number.isFinite(value)) {
                this.applyJointToModel(probe, name, value, true, false);
            }
        }
        const baseline = new Set(check());
        for (const [name, target] of targets) {
            const start = Number(model.joints.get(name)?.currentValue);
            if (!Number.isFinite(start) || !Number.isFinite(target)) {
                return { ok: false, contacts: ['invalid joint target'] };
            }
            starts.set(name, start);
            maxDelta = Math.max(maxDelta, Math.abs(target - start));
        }
        const count = swept ? Math.max(1, Math.ceil(maxDelta / (Math.PI / 180))) : 1;
        for (let sample = 1; sample <= count; sample++) {
            const fraction = sample / count;
            for (const [name, target] of targets) {
                const start = starts.get(name);
                this.applyJointToModel(
                    probe, name, sample === count ? target : start + (target - start) * fraction,
                    true, false,
                );
            }
            const contacts = check().filter(contact => !baseline.has(contact));
            if (contacts.length) return { ok: false, contacts, fraction };
        }
        return { ok: true, contacts: [] };
    }

    /**
     * Plan a Cartesian TCP motion from the currently latched arm command to
     * one final pose. Mouse drag history is deliberately not used: the final
     * arrow endpoint is the operator command. Starting at the existing hold
     * target avoids a target discontinuity when loaded feedback has static
     * position error.
     */
    planTcpCartesianPath(model, tcpLinkName, targetPose, startPositions, velocity = 0.3,
        intervalMs = TCP_PATH_INTERVAL_MS) {
        const targetPositionArray = targetPose?.position?.map(Number);
        const targetQuaternionArray = targetPose?.quaternion?.map(Number);
        const start = startPositions?.slice(0, 6).map(Number);
        if (!model?.threeObject || targetPositionArray?.length !== 3 ||
            targetQuaternionArray?.length !== 4 || start?.length !== 6 ||
            !targetPositionArray.every(Number.isFinite) ||
            !targetQuaternionArray.every(Number.isFinite) || !start.every(Number.isFinite)) {
            throw new Error('缺少有效的 TCP 终点或 J1～J6 实测起点');
        }

        const { probe, frame, check } = this.createFrameProbe(model, true);
        this.alignFrameProbe(model, frame);
        start.forEach((value, index) =>
            this.applyJointToModel(probe, `joint${index + 1}`, value, false, false));
        probe.threeObject.updateMatrixWorld(true);

        const base = probe.links.get(probe.rootLink)?.threeObject;
        const tcp = probe.links.get(tcpLinkName)?.threeObject || probe.links.get('tcp_link')?.threeObject;
        if (!base || !tcp) throw new Error('当前模型缺少 base_link 或 tcp_link');

        base.updateWorldMatrix(true, false);
        tcp.updateWorldMatrix(true, false);
        const startRelative = base.matrixWorld.clone().invert().multiply(tcp.matrixWorld);
        const startPosition = new THREE.Vector3();
        const startQuaternion = new THREE.Quaternion();
        startRelative.decompose(startPosition, startQuaternion, new THREE.Vector3());
        const targetPosition = new THREE.Vector3().fromArray(targetPositionArray);
        const targetQuaternion = new THREE.Quaternion().fromArray(targetQuaternionArray).normalize();

        const endpointJoints = Array.from({ length: 6 }, (_, index) =>
            Number(model.joints.get(`joint${index + 1}`)?.currentValue));
        const maxJointDelta = endpointJoints.every(Number.isFinite)
            ? Math.max(...endpointJoints.map((value, index) => Math.abs(value - start[index]))) : 0;
        const seconds = Math.max(0.02, Number(intervalMs) / 1000);
        const speed = Math.max(0.03, Number(velocity) || 0.3);
        // Minimum-jerk reaches 1.875x its average slope. The 0.42 factor plus
        // the gradually introduced path look-ahead stays below the selected
        // joint-speed ceiling. A minimum
        // of five intervals prevents short arrow moves becoming a step jump.
        // Cartesian distance is deliberately not used as a fixed 2 mm timing
        // rule: that made the motion remain slow even after raising velocity.
        const samples = Math.max(5,
            Math.ceil(maxJointDelta / (speed * seconds * 0.42)));
        if (samples + 1 > TCP_PATH_MAX_POINTS) {
            throw new Error(`TCP 轨迹需要 ${samples + 1} 个点，超出规划上限`);
        }

        const baseline = new Set(check?.() || []);
        const path = [start];
        const relativePosition = new THREE.Vector3();
        const relativeQuaternion = new THREE.Quaternion();
        const worldPosition = new THREE.Vector3();
        const baseQuaternion = base.getWorldQuaternion(new THREE.Quaternion());
        const worldQuaternion = new THREE.Quaternion();
        const maxSampleTravel = Math.max(0.004, speed * seconds * 1.05);
        for (let index = 1; index <= samples; index++) {
            const blend = minimumJerkBlend(index / samples);
            relativePosition.lerpVectors(startPosition, targetPosition, blend);
            relativeQuaternion.copy(startQuaternion).slerp(targetQuaternion, blend).normalize();
            worldPosition.copy(relativePosition).applyMatrix4(base.matrixWorld);
            worldQuaternion.copy(baseQuaternion).multiply(relativeQuaternion).normalize();
            const result = solveTcpJog(
                probe, tcp, worldPosition, worldQuaternion,
                (joint, value) => this.applyJointToModel(probe, joint.name, value, false, false),
                maxSampleTravel, true,
            );
            if (result.status !== 'ok') {
                throw new Error(`TCP 直线轨迹在 ${index}/${samples} 处无法求解（${result.status}）`);
            }
            probe.threeObject.updateMatrixWorld(true);
            const contacts = (check?.() || []).filter(contact => !baseline.has(contact));
            if (contacts.length) {
                throw new Error(`TCP 直线轨迹在 ${index}/${samples} 处碰撞：${contacts[0]}`);
            }
            const positions = Array.from({ length: 6 }, (_, jointIndex) =>
                Number(probe.joints.get(`joint${jointIndex + 1}`)?.currentValue));
            if (!positions.every(Number.isFinite)) throw new Error('TCP 轨迹产生了无效关节值');
            path.push(positions);
        }

        tcp.updateWorldMatrix(true, false);
        const finalRelative = base.matrixWorld.clone().invert().multiply(tcp.matrixWorld);
        const finalPosition = new THREE.Vector3();
        const finalQuaternion = new THREE.Quaternion();
        finalRelative.decompose(finalPosition, finalQuaternion, new THREE.Vector3());
        if (finalPosition.distanceTo(targetPosition) > 0.0005 ||
            finalQuaternion.angleTo(targetQuaternion) > Math.PI / 720) {
            throw new Error('TCP 轨迹终点校验未通过');
        }
        return { points: path, intervalMs: Math.max(20, Math.min(200, Number(intervalMs) || TCP_PATH_INTERVAL_MS)) };
    }

    clearPendingJointTargets() {
        this.pendingJointValues.clear();
        this.pendingCollisionContacts = [];
        this.pendingArmTargetSource = null;
        this.updateSendButtonState();
    }

    syncOfflineSliders(model, targets, refreshPreview = true) {
        document.querySelectorAll('.joint-slider').forEach((slider) => {
            const index = Number(slider.getAttribute('data-joint-index'));
            const name = slider.getAttribute('data-joint');
            if (!targets.has(name) || this.pendingJointValues.has(index)) return;
            const value = this.isGripperName(name)
                ? this.getModelGripperAngle(model) : model.joints.get(name)?.currentValue;
            if (!Number.isFinite(value)) return;
            slider.value = value;
            slider.closest('.joint-control')?._updateDisplay?.();
        });
        if (refreshPreview) this.refreshOfflinePreview();
    }

    queueDragSliders(model, targets) {
        if (this.dragSliders?.model !== model) this.dragSliders = { model, targets: new Map() };
        for (const [name, value] of targets) this.dragSliders.targets.set(name, value);
    }

    flushDragSliders() {
        const pending = this.dragSliders;
        this.dragSliders = null;
        if (pending && this.sceneManager.currentModel === pending.model) {
            this.syncOfflineSliders(pending.model, pending.targets, false);
        }
    }

    refreshOfflinePreview() {
        if (!this.previewScene) return;
        this.updatePreviewModel(null, null);
        this.renderPreview();
    }

    setGizmoSliderMode(enabled) {
        for (const slider of document.querySelectorAll('.joint-slider[data-joint]')) {
            const joint = slider.dataset.joint;
            if (!/^joint[1-6]$/.test(joint)) continue;
            if (enabled) {
                slider.dataset.normalStep = slider.step;
                slider.step = 'any';
            } else if (slider.dataset.normalStep !== undefined) {
                slider.step = slider.dataset.normalStep;
                delete slider.dataset.normalStep;
            }
        }
    }

    syncGizmoSliders(model, jointName = null) {
        const values = new Map();
        for (const slider of document.querySelectorAll('.joint-slider')) {
            const { joint, jointIndex } = slider.dataset;
            if (!/^joint[1-6]$/.test(joint) || !model.joints.has(joint) || (jointName && joint !== jointName)) continue;
            this.pendingJointValues.delete(Number(jointIndex));
            values.set(joint, model.joints.get(joint).currentValue);
        }
        this.syncOfflineSliders(model, values);
        this.updateSendButtonState();
    }

    createFrameProbe(model, strict = false) {
        const probe = this.cloneJointModel(model);
        const frame = new THREE.Object3D();
        frame.matrixAutoUpdate = false;
        frame.add(probe.threeObject);
        const checkEnvironment = createEnvironmentCollisionChecker(
            probe,
            () => this.sceneManager.getMotionEnvironment?.(!this.sceneManager.materialScene?.physics) || {},
            () => this.sceneManager.materialScene?.getCarriedProbeBodies(probe) || [],
            { selfCollision: strict },
        );
        return { probe, frame, check: checkEnvironment };
    }

    alignFrameProbe(model, frame) {
        const parent = model.threeObject.parent;
        if (parent) {
            parent.updateWorldMatrix(true, false);
            frame.matrix.copy(parent.matrixWorld);
        } else frame.matrix.identity();
    }

    clearOfflineFrameProbe() {
        this.offlineFrameProbe = null;
    }

    endOfflineDrag() {
        this.offlineDrag = null;
        this.flushDragSliders();
    }

    checkOfflineDrag(model, joint, target) {
        const { accepted } = this.sampleOfflineJointDrag(model, joint, target);
        return accepted === joint.currentValue ? true : accepted;
    }

    sampleOfflineJointDrag(model, joint, target, strict = false) {
        const start = joint.currentValue;
        if (!model?.threeObject || !Number.isFinite(start) || !Number.isFinite(target)) return { accepted: start };
        if (this.offlineDrag?.model !== model || this.offlineDrag.joint !== joint || this.offlineDrag.strict !== strict) {
            this.offlineDrag = { model, joint, strict, ...this.createFrameProbe(model, strict) };
        }
        const { probe, frame, check } = this.offlineDrag;
        this.alignFrameProbe(model, frame);
        for (const [name, source] of model.joints) {
            const candidate = probe.getJoint(name);
            if (candidate && Number.isFinite(source.currentValue) && candidate.currentValue !== source.currentValue) {
                this.applyJointToModel(probe, name, source.currentValue, true, false);
            }
        }
        // A model loaded from feedback can already contain a reported contact
        // (for example link2 <-> link5 in a tightly folded pose).  Do not let
        // that pre-existing contact lock every joint, including J1 which only
        // rotates the complete arm about the base.  Keep blocking contacts
        // introduced by this drag while allowing motion that preserves or
        // escapes the current contact set.
        const baseline = new Set(check?.() || []);
        const step = strict ? Math.PI / 720 : joint.type === 'prismatic' ? OFFLINE_LINEAR_STEP : OFFLINE_ANGLE_STEP;
        const count = Math.max(1, Math.ceil(Math.abs(target - start) / step));
        let accepted = start;
        for (let sample = 1; sample <= count; sample++) {
            const value = sample === count ? target : start + (target - start) * sample / count;
            this.applyJointToModel(probe, joint.name, value, true, false);
            const contacts = (check?.() || []).filter(contact => !baseline.has(contact));
            if (contacts.length) return { accepted, contacts };
            accepted = value;
        }
        return { accepted };
    }

    commitGizmoJoint(model, joint, angle) {
        this.applyJointToModel(model, joint.name, angle, true, false);
        model.threeObject.updateMatrixWorld(true);
        this.queueDragSliders(model, [[joint.name, joint.currentValue]]);
        this.sceneManager.redraw();
        this.sceneManager.onMeasurementUpdate?.();
    }

    moveOfflineFrame(model, selectedFrame, axis, distance, dragging = false, operation = 'translate', tcpJog = null,
        { servoSeconds = 0, tcpTarget = null } = {}) {
        const strict = Boolean(tcpTarget);
        if (this.offlineFrameProbe?.model !== model || this.offlineFrameProbe.selectedFrame !== selectedFrame ||
            this.offlineFrameProbe.strict !== strict) {
            this.offlineFrameProbe = { model, selectedFrame, strict, ...this.createFrameProbe(model, strict) };
        }
        const { probe, frame, check } = this.offlineFrameProbe;
        const targetFrame = probe.getLink(selectedFrame.name)?.threeObject;
        if (!targetFrame) return { status: 'unreachable' };
        this.alignFrameProbe(model, frame);
        const setProbeJoint = (name, value) => this.applyJointToModel(probe, name, value, true, false);
        for (const [name, joint] of model.joints) {
            if (joint.type === 'fixed' || joint.threeObject?.mimicJoint || !Number.isFinite(joint.currentValue)) continue;
            if (probe.getJoint(name).currentValue !== joint.currentValue) setProbeJoint(name, joint.currentValue);
        }
        if (strict) {
            for (const [name, physical] of tcpTarget.jointLimits ?? []) {
                const joint = probe.getJoint(name);
                const limits = model.joints.get(name).limits;
                const lower = Math.max(physical.lower, limits.lower);
                const upper = Math.min(physical.upper, limits.upper);
                if (joint.currentValue < lower || joint.currentValue > upper) return { status: 'limit' };
                joint.limits = { ...limits, lower, upper };
            }
        }
        // Use the current measured/staged pose as the collision baseline.  A
        // stale contact must not make the Web UI impossible to recover from;
        // only contacts newly introduced by the candidate motion are blocked.
        const baseline = new Set(check?.() || []);
        const rotating = operation === 'rotate';
        const limit = rotating ? frameRotationStep : frameTranslationStep;
        const step = Math.max(-limit, Math.min(limit, distance));
        const solve = rotating ? solveFrameRotation : solveFrameTranslation;
        const setJoint = (joint, value) => setProbeJoint(joint.name, value);
        const pose = tcpTarget || tcpJog;
        const result = pose ? solveTcpJog(probe, targetFrame, pose.target, pose.orientation, setJoint,
            pose.maxJointTravel, pose.exact)
            : solve(probe, targetFrame, axis, servoSeconds ? distance : step, setJoint, servoSeconds);
        if (result.status !== 'ok') return result;
        if (result.values.size) {
            const segments = Array.from(result.values, ([name, end]) => {
                const joint = model.joints.get(name);
                return { name, start: joint.currentValue, end,
                    step: strict ? Math.PI / 720 : joint.type === 'prismatic' ? OFFLINE_LINEAR_STEP : OFFLINE_ANGLE_STEP };
            });
            const count = Math.max(pose ? 2 : 1, ...segments.map(({ start, end, step: limit }) =>
                Math.ceil(Math.abs(end - start) / limit)));
            const sampledPosition = new THREE.Vector3();
            const sampledOrientation = new THREE.Quaternion();
            // Validate the swept motion in bounded joint increments.
            for (let sample = 1; sample <= count; sample++) {
                for (const { name, start, end } of segments) {
                    setProbeJoint(name, sample === count ? end : start + (end - start) * sample / count);
                }
                const contacts = (check?.() || []).filter(contact => !baseline.has(contact));
                if (contacts.length) return { status: 'collision', contacts };
                if (tcpJog) {
                    targetFrame.getWorldPosition(sampledPosition).sub(tcpJog.origin);
                }
                if (tcpJog && (sampledPosition.projectOnPlane(axis).length() > tcpJogPositionTolerance ||
                    targetFrame.getWorldQuaternion(sampledOrientation).angleTo(tcpJog.orientation) > tcpJogAngleTolerance)) {
                    return { status: 'unreachable' };
                }
            }
        }
        if (result.values.size) {
            for (const [name, value] of result.values) this.applyJointToModel(model, name, value, true, false);
            model.threeObject.updateMatrixWorld(true);
            this.sceneManager.redraw();
            this.sceneManager.onMeasurementUpdate?.();
            if (dragging && !this.robotConnection?.isConnected() && this.sceneManager._interactiveDrag) {
                this.queueDragSliders(model, result.values);
            } else {
                this.syncOfflineSliders(model, result.values, !dragging);
            }
        }
        return result;
    }

    animateModelToTargets(model, targets) {
        if (!model || targets.size === 0) return;
        if (this.motionAnimationFrame) cancelAnimationFrame(this.motionAnimationFrame);
        this.motionAnimationFrame = null;
        if (!model.threeObject) return;
        const materials = this.sceneManager.materialScene;
        materials?.endClosing();
        const displayTargets = targets;
        if (materials?.carried && targets.get('gripper') <= materials.carried.opening) {
            targets = new Map(targets);
            targets.delete('gripper');
        }
        const fingerTarget = targets.get('gripper');
        const currentOpening = this.getModelGripperAngle(model);
        const startFingers = Number.isFinite(fingerTarget) ? this.getFingerOpenings(model) : null;
        const fingerGoal = startFingers && this.gripperToFingerPosition(fingerTarget);
        const closing = fingerTarget < currentOpening && !materials?.carried;
        const endFingers = startFingers?.map(value => closing ? Math.min(value, fingerGoal) : Math.max(value, fingerGoal));
        let fingers = startFingers;
        const { probe, frame, check } = this.createFrameProbe(model);
        this.alignFrameProbe(model, frame);
        const starts = new Map();
        let maxDelta = 0;
        for (const [jointName, target] of targets.entries()) {
            const joint = model.joints.get(jointName);
            const start = this.isGripperName(jointName)
                ? this.getModelGripperAngle(model) : joint?.currentValue;
            if (!Number.isFinite(start) || !Number.isFinite(target)) return;
            starts.set(jointName, start);
            maxDelta = Math.max(maxDelta, Math.abs(target - start));
        }
        if (maxDelta === 0) {
            this.syncOfflineSliders(model, displayTargets);
            return;
        }

        const movesArm = [...targets.keys()].some(name => !this.isGripperName(name));
        let progress = 0;
        let lastTimestamp = null;
        let closingSettledAt = null;
        let contactTarget = null;
        if (closing) {
            materials?.beginClosing(() => this.getModelGripperAngle(model));
        }
        const applyProgress = (destination, fraction, openings) => {
            for (const [name, target] of targets) {
                if (name === 'gripper' && openings) continue;
                const start = starts.get(name);
                const value = fraction === 1 ? target : start + (target - start) * fraction;
                this.applyJointToModel(destination, name, value, true, false);
            }
            if (openings) this.setFingerOpenings(destination, openings);
        };
        const playback = timestamp => {
            this.motionAnimationFrame = null;
            if (this.sceneManager.currentModel !== model || this.isConnectedMode ||
                this.robotConnection?.isConnected()) {
                materials?.endClosing();
                return;
            }
            const elapsed = timestamp - (lastTimestamp ?? timestamp);
            lastTimestamp = timestamp;
            const slowApproach = movesArm && this.commandVelocity > WORKPIECE_APPROACH_SPEED &&
                materials?.physics?.hasNearbyFreeWorkpiece();
            const velocity = slowApproach ? WORKPIECE_APPROACH_SPEED : this.commandVelocity;
            const travelTime = slowApproach ? Math.min(elapsed, 1000 / 30) : elapsed;
            const next = Math.min(1, progress + travelTime * velocity / (1000 * maxDelta));
            let hardStop = false;
            if (next > progress || (closing && !materials?.carried)) {
                for (const [name, joint] of model.joints) {
                    const candidate = probe.getJoint(name);
                    if (candidate && Number.isFinite(joint.currentValue) && candidate.currentValue !== joint.currentValue) {
                        this.applyJointToModel(probe, name, joint.currentValue, true, false);
                    }
                }
                const sampleCount = Math.max(1, ...Array.from(targets, ([name, target]) => {
                    const joint = model.joints.get(name);
                    const step = joint?.type === 'prismatic' ? OFFLINE_LINEAR_STEP : OFFLINE_ANGLE_STEP;
                    return Math.ceil(Math.abs(target - starts.get(name)) * (next - progress) / step);
                }));
                let accepted = progress;
                for (let sample = 1; sample <= sampleCount; sample++) {
                    const sampleProgress = progress + (next - progress) * sample / sampleCount;
                    const contact = closing ? materials?.checkGripper(model, {
                        target: contactTarget, tolerance: GRIPPER_HOLD_CLEARANCE,
                    }) : null;
                    contactTarget ??= contact?.target ?? null;
                    let openings = endFingers?.map((end, i) => {
                        if (closing && (materials?.carried || contact?.fingers.has(i ? 'R_finger' : 'L_finger'))) return fingers[i];
                        const commanded = startFingers[i] + (end - startFingers[i]) * sampleProgress;
                        // Let the physics world respond before advancing either jaw again.
                        return closing ? Math.max(fingers[i] - 0.00035, Math.min(fingers[i], commanded)) : commanded;
                    });
                    applyProgress(probe, sampleProgress, openings);
                    if (closing && !materials?.carried) {
                        const predicted = materials?.checkGripper(probe, { target: contactTarget });
                        if (predicted?.blocked) {
                            openings = openings.map((opening, i) =>
                                predicted.blockedContacts.some(hit => hit.finger === (i ? 'R_finger' : 'L_finger'))
                                    ? fingers[i] : opening);
                            applyProgress(probe, sampleProgress, openings);
                        }
                    }
                    if (check().length) {
                        hardStop = true;
                        break;
                    }
                    accepted = sampleProgress;
                    fingers = openings ?? fingers;
                    if (closing) break;
                }
                if (accepted > progress || (closing && !hardStop)) {
                    progress = accepted;
                    applyProgress(model, progress, fingers);
                    model.threeObject.updateMatrixWorld(true);
                    if (fingerTarget > currentOpening && materials?.carried &&
                        this.gripperToFingerPosition(this.getModelGripperAngle(model)) >=
                        this.gripperToFingerPosition(materials.carried.opening) + 0.003) materials.release();
                    this.sceneManager.redraw();
                    this.sceneManager.onMeasurementUpdate?.();
                }
            }
            const closingFinished = closing && !materials?.carried && progress === 1;
            if (closingFinished) closingSettledAt ??= timestamp;
            if (!hardStop && (progress < 1 || (closingFinished && timestamp - closingSettledAt < 900 &&
                (timestamp - closingSettledAt < 100 || fingers.some((value, i) => value > endFingers[i] + 1e-6))))) {
                this.motionAnimationFrame = requestAnimationFrame(playback);
            } else {
                materials?.endClosing();
                if (progress === 1 && fingerTarget > currentOpening && materials?.release()) this.sceneManager.redraw();
                this.syncOfflineSliders(model, displayTargets);
            }
        };
        this.motionAnimationFrame = requestAnimationFrame(playback);
    }

    /**
     * Send staged edits only; untouched joints keep their backend targets.
     */
    sendPendingJointPositions({ skipTcpPath = false } = {}) {
        if (!this.isConnectedMode || !this.robotConnection?.isConnected()) {
            const model = this.sceneManager?.currentModel;
            if (!model) return;
            const targets = this.getPendingTargets(model);
            if (targets.size === 0) return;
            this.animateModelToTargets(model, targets);
            this.pendingJointValues.clear();
            this.pendingArmTargetSource = null;
            this.updateSendButtonState();
            return;
        }
        const canSendArm = this.controlMode === 'position';
        const canSendGripper = canSendArm || this.isGripperManualMode();
        if (!canSendArm && !canSendGripper) return;
        // Both the left "Send Position" button and the TCP panel's "Execute"
        // button must preserve the Cartesian meaning of a TCP drag. A manual
        // joint-slider edit intentionally keeps the traditional joint-space
        // endpoint command.
        if (!skipTcpPath && this.pendingArmTargetSource === 'tcp-axis' &&
            this.hasPendingArmTargets() && typeof this.onExecuteTcpTarget === 'function') {
            return this.onExecuteTcpTarget();
        }
        const collision = this.validatePendingMotion(true);
        if (!collision.ok) {
            this.pendingCollisionContacts = collision.contacts || [];
            this.updateSendButtonState();
            this.robotConnection.reportError(new Error(
                `${window.i18n.t('collisionCommandBlocked')}${collision.contacts?.[0] ? ` · ${collision.contacts[0]}` : ''}`));
            return;
        }

        const sliders = Array.from(document.querySelectorAll('.joint-slider'))
            .sort((a, b) => {
                const ai = Number(a.getAttribute('data-joint-index'));
                const bi = Number(b.getAttribute('data-joint-index'));
                return ai - bi;
            });

        const jointPositions = {};
        let gripperPosition = null;
        for (const slider of sliders) {
            const jointIndex = Number(slider.getAttribute('data-joint-index'));
            if (!this.pendingJointValues.has(jointIndex)) continue;

            const jointName = slider.getAttribute('data-joint');
            const value = this.pendingJointValues.get(jointIndex);
            if (!Number.isFinite(value)) return;

            if (this.isGripperName(jointName)) {
                gripperPosition = value;
            } else if (canSendArm) {
                jointPositions[jointIndex] = value;
            }
        }

        if (Object.keys(jointPositions).length === 0 && gripperPosition === null) return;

        const velocity = Number.isFinite(this.commandVelocity) ? this.commandVelocity : 0.3;
        const sent = this.robotConnection.moveJoints(jointPositions, velocity, gripperPosition);
        const accepted = () => {
            this.pendingJointValues.clear();
            this.pendingArmTargetSource = null;
            this.updateSendButtonState();
        };
        const rejected = (error) => {
            // Keep staged targets so a rejected/failed request can be retried.
            this.robotConnection.reportError(error);
            this.updateSendButtonState();
        };
        if (sent && typeof sent.then === 'function') {
            sent.then(accepted).catch(rejected);
        } else {
            accepted();
        }
    }

    /** Stage a target for the small preview; the main model moves only on Send. */
    handleJointChange(jointName, value, jointIndex, model, options = {}) {
        if (!this.canEditJointInCurrentMode(jointName)) return;

        const shouldMarkPending = options.markPending === true;

        if (shouldMarkPending) {
            this.pendingJointValues.set(jointIndex, value);
            if (/^joint[1-6]$/.test(jointName)) this.pendingArmTargetSource = 'joint';
            this.updateSendButtonState();
            this.updatePreviewModel(jointName, value);
            this.renderPreview();
            return;
        }

        // Offline mode: update visualization directly.
        this.applyJointToModel(model, jointName, value);

        const joint = model.joints.get(jointName);
        if (joint) joint.currentValue = value;

        // Apply constraints
        if (!this.isGripperName(jointName) && this.sceneManager.constraintManager) {
            this.sceneManager.constraintManager.applyConstraints(model, joint);
        }

        // Render
        requestAnimationFrame(() => {
            this.sceneManager.redraw();
            this.sceneManager.render();

            if (this.sceneManager.onMeasurementUpdate) {
                this.sceneManager.onMeasurementUpdate();
            }
        });
    }

    /**
     * Set angle unit
     */
    setAngleUnit(unit) {
        this.feedbackDisplayValues.clear();
        this.jointSpeedDisplay = null;
        this.angleUnit = unit;
        this.updateMotionSpeedDisplay();
        this.showJointSpeed(this.jointSpeed);
        if (typeof document === 'undefined') return;
        const controls = document.querySelectorAll('.joint-control');
        controls.forEach(control => {
            if (control._updateDisplay) control._updateDisplay();
        });
    }

    /** Stage initial positions; execution still requires Send Position. */
    resetAllJoints(model) {
        if (!model || !model.joints) return;
        if (this.isControlLocked()) return;

        // Reset changes the target preview only. Send Position performs motion.
        document.querySelectorAll('.joint-slider').forEach(slider => {
            const name = slider.getAttribute('data-joint');
            const jointIndex = Number(slider.getAttribute('data-joint-index'));
            let initialValue = this.initialJointValues.get(name);
            if (initialValue === undefined) {
                initialValue = parseFloat(slider.min) || 0;
            }

            slider.value = initialValue;
            this.pendingJointValues.set(jointIndex, initialValue);

            const control = slider.closest('.joint-control');
            if (control && control._updateDisplay) control._updateDisplay();
        });

        this.updatePreviewModel(null, null);
        this.renderPreview();
        this.updateSendButtonState();
    }

    /**
     * Update limits for all sliders
     */
    updateAllSliderLimits(model, ignoreLimits) {
        if (!model) return;

        document.querySelectorAll('.joint-slider').forEach(slider => {
            const jointName = slider.getAttribute('data-joint');
            if (this.isGripperName(jointName)) {
                const min = this.gripperUiLimits.min;
                const max = this.gripperUiLimits.max;
                slider.min = min;
                slider.max = max;
                slider.step = (max - min) / 1000;
                const control = slider.closest('.joint-control');
                if (control && control._updateDisplay) control._updateDisplay();
                return;
            }

            const joint = model.joints.get(jointName);

            if (joint && joint.type !== 'fixed') {
                if (ignoreLimits) {
                    slider.min = -Math.PI * 2;
                    slider.max = Math.PI * 2;
                    slider.step = 0.01;
                } else {
                    const limits = joint.limits || {};
                    const lower = limits.lower !== undefined ? limits.lower : -Math.PI;
                    const upper = limits.upper !== undefined ? limits.upper : Math.PI;

                    if (joint.type === 'continuous') {
                        slider.min = -Math.PI;
                        slider.max = Math.PI;
                    } else {
                        slider.min = lower;
                        slider.max = upper;
                    }
                    slider.step = (slider.max - slider.min) / 1000;
                }

                const control = slider.closest('.joint-control');
                if (control && control._updateDisplay) control._updateDisplay();
            }
        });
    }
}
