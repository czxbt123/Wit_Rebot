import test from 'node:test';
import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';
import * as THREE from 'three';

// Load command logic without initializing a renderer or a network connection.
async function loadClass(path) {
    const source = await readFile(new URL(path, import.meta.url), 'utf8');
    return import(`data:text/javascript;base64,${Buffer.from(source.replace(/^import .*;?\r?\n/gm, '')).toString('base64')}`);
}

const { JointControlsUI, minimumJerkBlend } = await loadClass('../src/ui/JointControlsUI.js');
const { RobotConnection } = await loadClass('../src/robot/RobotConnection.js');

function readyDirectConnection({ enabled = true } = {}) {
    const connection = new RobotConnection();
    connection.connected = true;
    connection.connectionType = 'witd';
    connection.robotConfig = { features: ['arm_path', 'hardware_info', 'zero_all'] };
    for (let id = 1; id <= 7; id++) {
        connection.motors.set(id, {
            motor_id: id,
            online: true,
            position: id / 100,
            feedback_age_ms: 10,
            enabled_hint: enabled,
            control_mode: 'pos_vel',
        });
    }
    return connection;
}

test('ordinary WITD control requires live feedback and enable-hold before motion', () => {
    const connection = readyDirectConnection({ enabled: false });
    assert.equal(connection.hasValidDirectFeedback(), true);
    assert.equal(connection.hasValidFeedback(), true);
    assert.equal(connection.canSendMotion(), false);

    for (const motor of connection.motors.values()) motor.enabled_hint = true;
    assert.equal(connection.canSendMotion(), true);

    connection.motors.get(3).feedback_age_ms = 1500;
    assert.equal(connection.hasValidDirectFeedback(), false);
    assert.equal(connection.canSendMotion(), false);
});

test('direct arm motion requires J1-J6 but does not depend on the J7 gripper state', () => {
    const connection = readyDirectConnection();
    connection.motors.get(7).enabled_hint = false;
    assert.equal(connection.canSendMotion(), true);
    connection.motors.get(4).enabled_hint = false;
    assert.equal(connection.canSendMotion(), false);
});

test('WebSocket telemetry publishes one complete state per message', () => {
    const connection = new RobotConnection();
    const states = [];
    connection.onStateUpdate = state => states.push(state.positions);
    connection.handleRuntimeMessage(JSON.stringify({ motor: { motor_id: 1, position: 0.25 } }));
    connection.handleRuntimeMessage(JSON.stringify({ motors: [
        { motor_id: 1, position: 0.5 }, { motor_id: 2, position: 0.75 },
    ] }));
    assert.deepEqual(states, [[0.25, 0, 0, 0, 0, 0], [0.5, 0.75, 0, 0, 0, 0]]);
});

test('the animation loop applies only the latest telemetry and discards it on disconnect', async () => {
    const source = await readFile(new URL('../src/main.js', import.meta.url), 'utf8');
    const appClass = source.slice(source.indexOf('class DigitalTwinApp'), source.indexOf('// Create and start application'));
    const { DigitalTwinApp } = await import(`data:text/javascript;base64,${Buffer.from(
        `const TEACHING_JOINTS = ${JSON.stringify(Array.from({ length: 6 }, (_, index) => `joint${index + 1}`))};\n` +
        appClass + '\nexport { DigitalTwinApp };'
    ).toString('base64')}`);
    const connection = new RobotConnection();
    connection.connected = true;
    const applied = [];
    const app = Object.assign(Object.create(DigitalTwinApp.prototype), {
        isConnectedMode: true,
        currentModel: {},
        robotConnection: connection,
        connectionUI: {},
        robotStatusLog: { sampleHardware() {}, connectionChanged() {} },
        jointControlsUI: {
            updateFromRobotState: state => applied.push(state.positions[0]),
            setConnectedMode() {},
            setControlMode() {},
        },
        clearExternalWrench() {},
    });
    app.setupRobotConnectionCallbacks();
    const send = position => connection.handleRuntimeMessage(JSON.stringify({ motor: { motor_id: 1, position } }));
    send(0.25);
    send(0.5);
    assert.deepEqual(applied, []);
    app.flushRobotState();
    app.flushRobotState();
    assert.deepEqual(applied, [0.5]);

    send(0.75);
    connection.connected = false;
    app.connectionUI.onDisconnect();
    connection.connected = true;
    app.isConnectedMode = true;
    app.flushRobotState();
    assert.deepEqual(applied, [0.5]);
    send(1);
    app.flushRobotState();
    assert.deepEqual(applied, [0.5, 1]);
});

test('Send Position sends edits only despite feedback drift, including repeated sends', () => {
    const sent = [];
    const connection = new RobotConnection();
    connection.connected = true;
    connection.socket = { emit: (event, data) => sent.push({ event, data }) };
    const ui = new JointControlsUI({ currentModel: {}, redraw() {}, render() {} });
    ui.robotConnection = connection;
    ui.isConnectedMode = true;
    ui.applyJointToModel = () => {};
    const names = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6', 'gripper'];
    const sliders = names.map((name, index) => ({
        value: '0',
        getAttribute: key => key === 'data-joint-index' ? String(index) : name,
        closest: () => null,
    }));
    const originalDocument = globalThis.document;
    globalThis.document = { querySelectorAll: () => sliders };
    try {
        ui.pendingJointValues.set(0, 0.4);
        ui.updateFromRobotState({ positions: [0, 0.7, 1.23, 0, 0, 0], gripper_position: 0.2 });
        assert.equal(sliders[2].value, 1.23);
        ui.sendPendingJointPositions();
        assert.deepEqual(sent.at(-1), {
            event: 'move_all', data: { joint_positions: { 0: 0.4 }, velocity: 0.3 },
        });
        assert.equal(ui.pendingJointValues.size, 0);

        ui.pendingJointValues.set(1, 0.8);
        ui.updateFromRobotState({ positions: [0.4, 0.7, 1.27, 0, 0, 0], gripper_position: 0.3 });
        ui.sendPendingJointPositions();
        assert.deepEqual(sent.at(-1).data.joint_positions, { 1: 0.8 });

        ui.pendingJointValues.set(2, 1.1);
        ui.pendingJointValues.set(4, -0.2);
        ui.pendingJointValues.set(6, 0.9);
        ui.sendPendingJointPositions();
        assert.deepEqual(sent.at(-1).data, {
            joint_positions: { 2: 1.1, 4: -0.2 }, velocity: 0.3, gripper: 0.9,
        });

        ui.pendingJointValues.set(6, 0.5);
        ui.sendPendingJointPositions();
        assert.deepEqual(sent.at(-1).data, { joint_positions: {}, velocity: 0.3, gripper: 0.5 });
        ui.sendPendingJointPositions();
        assert.equal(sent.length, 4);
    } finally {
        globalThis.document = originalDocument;
    }
});

test('arm targets are merged with measured feedback and sent as one WITD arm command', async () => {
    const connection = readyDirectConnection();
    const requests = [];
    connection.request = async (path, options) => {
        requests.push({ path, payload: JSON.parse(options.body) });
        return { ok: true };
    };

    await connection.moveSelected({ joint_positions: { 1: 0.5 }, velocity: 0.3 });

    assert.deepEqual(requests, [{
        path: '/api/arm/move',
        payload: {
            mode: 'pos_vel', positions: [0.01, 0.5, 0.03, 0.04, 0.05, 0.06],
            velocity_limit: 0.3, safety_confirmed: true,
        },
    }]);
});

test('direct TCP execution sends one endpoint-derived Cartesian joint path request', async () => {
    const connection = readyDirectConnection();
    const requests = [];
    connection.request = async (path, options) => {
        requests.push({ path, payload: JSON.parse(options.body) });
        return { ok: true };
    };
    const points = [
        [0.01, 0.02, 0.03, 0.04, 0.05, 0.06],
        [0.02, 0.03, 0.04, 0.05, 0.06, 0.07],
    ];

    await connection.moveCartesianJointPath(points, 0.3, 50);

    assert.deepEqual(requests, [{
        path: '/api/arm/path',
        payload: {
            mode: 'pos_vel', points, velocity_limit: 0.3,
            interval_s: 0.05, safety_confirmed: true,
        },
    }]);
    assert.equal(minimumJerkBlend(0), 0);
    assert.equal(minimumJerkBlend(1), 1);
    assert.ok(Math.abs(minimumJerkBlend(0.5) - 0.5) < 1e-12);
});

test('the left Send Position button preserves an axis-arrow TCP target as Cartesian motion', async () => {
    const ui = new JointControlsUI({ currentModel: {} });
    ui.robotConnection = readyDirectConnection();
    ui.isConnectedMode = true;
    ui.jointIndexMap.set('joint1', 0);
    ui.pendingJointValues.set(0, 0.2);
    ui.pendingArmTargetSource = 'tcp-axis';
    let executions = 0;
    ui.onExecuteTcpTarget = async () => { executions += 1; return true; };

    const result = await ui.sendPendingJointPositions();

    assert.equal(result, true);
    assert.equal(executions, 1);
    assert.equal(ui.pendingJointValues.size, 1);
});

test('Web direct control rejects MIT and remains on POS_VEL', () => {
    const connection = readyDirectConnection();
    assert.throws(() => connection.setDirectMotorMode('mit'), /仅支持 POS_VEL/);
    assert.equal(connection.directMotorMode, 'pos_vel');
});

test('rad/deg conversion also applies to the gripper motor value', () => {
    const ui = new JointControlsUI({});
    ui.setAngleUnit('deg');
    assert.ok(Math.abs(ui.toDisplayAngle(Math.PI / 2) - 90) < 1e-9);
    assert.ok(Math.abs(ui.fromDisplayAngle(90) - Math.PI / 2) < 1e-9);
    assert.equal(ui.isFingerJointName('L_finger_joint'), true);
    assert.equal(ui.isFingerJointName('R_finger_joint'), true);
    assert.equal(ui.isFingerJointName('finger_left'), true);
    assert.equal(ui.isFingerJointName('finger_right'), true);
    assert.equal(ui.isGripperControlName('L_finger_joint'), true);
});

test('telemetry readouts use hysteresis so encoder noise cannot flash the last digit', () => {
    const ui = new JointControlsUI({});
    assert.equal(ui.stableFeedbackDisplay('joint:joint1:rad', 0.004, 0.01), 0);
    assert.equal(ui.stableFeedbackDisplay('joint:joint1:rad', 0.006, 0.01), 0);
    assert.equal(ui.stableFeedbackDisplay('joint:joint1:rad', 0.009, 0.01), 0.01);
    assert.equal(ui.stableFeedbackDisplay('joint:joint1:rad', 0.004, 0.01), 0.01);
    assert.equal(ui.stableFeedbackDisplay('joint:joint1:rad', 0.001, 0.01), 0);

    ui.jointSpeedOutput = { textContent: '' };
    ui.showJointSpeed(0.018);
    assert.equal(ui.jointSpeedOutput.textContent, '0.00 rad/s');
    ui.showJointSpeed(0.025);
    assert.equal(ui.jointSpeedOutput.textContent, '0.00 rad/s');
    ui.showJointSpeed(0.031);
    assert.equal(ui.jointSpeedOutput.textContent, '0.03 rad/s');
});

test('the canonical HT model exposes the virtual J7 gripper control while disconnected', () => {
    const ui = new JointControlsUI({});
    const htModel = { joints: new Map([
        ['joint1', {}],
        ['finger_left', { type: 'fixed' }],
        ['finger_right', { type: 'fixed' }],
        ['gripper_center_joint', { type: 'fixed' }],
    ]) };
    assert.equal(ui.hasGripperModel(htModel), true);
    assert.deepEqual(ui.createGripperJoint({ min: 0, max: 2, currentValue: 0.75 }), {
        name: 'gripper', type: 'prismatic', limits: { lower: 0, upper: 2 },
        currentValue: 0.75, isVirtualGripper: true,
    });
});

test('virtual J7 animates the canonical fixed HT fingers without accumulating offsets', () => {
    const position = () => ({
        x: 0.165, y: 0, z: 0,
        set(x, y, z) { this.x = x; this.y = y; this.z = z; },
    });
    const left = { type: 'fixed', currentValue: 0, threeObject: { position: position(), userData: {} } };
    const right = { type: 'fixed', currentValue: 0, threeObject: { position: position(), userData: {} } };
    const model = {
        joints: new Map([['finger_left', left], ['finger_right', right]]),
        getJoint(name) { return this.joints.get(name); },
        threeObject: { updateMatrixWorld() {} },
    };
    const ui = new JointControlsUI({});

    ui.applyJointToModel(model, 'gripper', 2.0);
    assert.equal(left.threeObject.position.y, 0.04);
    assert.equal(right.threeObject.position.y, -0.04);
    assert.equal(ui.getModelGripperAngle(model), 2.0);

    ui.applyJointToModel(model, 'gripper', 1.0);
    assert.ok(Math.abs(left.threeObject.position.y - 0.04 / 2.0) < 1e-12);
    assert.ok(Math.abs(right.threeObject.position.y + 0.04 / 2.0) < 1e-12);
    assert.equal(ui.getModelGripperAngle(model), 1.0);
});

test('offline joint editing stages the preview until Send Position', () => {
    const model = { joints: new Map([['joint2', { currentValue: 0 }]]) };
    const sceneManager = { currentModel: model, redraw() {}, render() {} };
    const ui = new JointControlsUI(sceneManager);
    ui.jointIndexMap.set('joint2', 1);
    let applied = false;
    ui.applyJointToModel = () => { applied = true; };
    let executed = null;
    ui.animateModelToTargets = (_model, targets) => {
        executed = targets;
    };

    assert.equal(ui.canEditJointInCurrentMode('joint2'), true);
    ui.handleJointChange('joint2', 1.2, 1, model, { markPending: true });
    assert.equal(applied, false);
    assert.equal(ui.pendingJointValues.get(1), 1.2);

    ui.sendPendingJointPositions();
    assert.equal(executed.get('joint2'), 1.2);
    assert.equal(ui.pendingJointValues.size, 0);

    ui.isConnectedMode = true;
    ui.controlMode = 'position';
    assert.equal(ui.canEditJointInCurrentMode('joint2'), true);

    ui.controlMode = 'impedance';
    assert.equal(ui.canEditJointInCurrentMode('joint2'), false);
});

test('TCP preview stages all six arm joints and execution keeps the existing ROS safety gate', () => {
    const joints = new Map(Array.from({ length: 6 }, (_, index) => [
        `joint${index + 1}`, { currentValue: (index + 1) / 10 },
    ]));
    const ui = new JointControlsUI({ currentModel: { joints } });
    ui.isConnectedMode = true;
    ui.controlMode = 'position';
    ui.robotConnection = { isConnected: () => true, canSendMotion: () => false };
    const sliders = Array.from({ length: 6 }, (_, index) => ({
        dataset: { joint: `joint${index + 1}`, jointIndex: String(index) },
        value: '0',
        closest: () => null,
    }));
    const originalDocument = globalThis.document;
    globalThis.document = { querySelectorAll: () => sliders };
    try {
        for (let index = 0; index < 6; index++) ui.jointIndexMap.set(`joint${index + 1}`, index);
        assert.equal(ui.stageArmTargetsFromModel({ joints }), true);
        assert.equal(ui.pendingJointValues.size, 6);
        assert.equal(ui.pendingJointValues.get(2), 0.3);
        assert.equal(ui.canExecutePendingArm(), false, 'authorization gate must still reject execution');
        ui.robotConnection.canSendMotion = () => true;
        assert.equal(ui.canExecutePendingArm(), true);
    } finally {
        globalThis.document = originalDocument;
    }
});

test('language defaults to English and can switch to Chinese', async () => {
    const storage = new Map([['language', 'zh-CN']]);
    const translated = {
        tagName: 'SPAN',
        textContent: '',
        getAttribute: () => 'robotConnection',
    };
    const originalStorage = globalThis.localStorage;
    const originalDocument = globalThis.document;
    globalThis.localStorage = {
        getItem: key => storage.get(key) ?? null,
        setItem: (key, value) => storage.set(key, value),
    };
    globalThis.document = {
        querySelectorAll: () => [translated],
        documentElement: { lang: '' },
    };
    try {
        const source = await readFile(new URL('../src/utils/i18n.js', import.meta.url), 'utf8');
        const module = await import(`data:text/javascript;base64,${Buffer.from(source).toString('base64')}#language-test`);
        assert.equal(module.i18n.getCurrentLanguage(), 'en-US');
        assert.equal(storage.get('language'), 'en-US');
        module.i18n.setLanguage('zh-CN');
        assert.equal(translated.textContent, '机械臂连接');
        assert.equal(module.i18n.t('roll'), '横滚');
        assert.equal(module.i18n.t('links'), '连杆');
        assert.equal(module.i18n.t('radian'), '弧度');
        assert.equal(module.i18n.t('degree'), '角度');
        assert.equal(module.i18n.format('connectedMode', { mode: '实时' }), '已连接（实时）');
        assert.equal(storage.get('language'), 'zh-CN');
    } finally {
        globalThis.localStorage = originalStorage;
        globalThis.document = originalDocument;
    }
});

test('a runtime without optional features receives no native path or zero command', async () => {
    const connection = readyDirectConnection();
    connection.robotConfig = { features: [] };
    connection.request = async () => assert.fail('unsupported command');
    await assert.rejects(connection.moveCartesianJointPath([]), /ARM_PATH/);
    for (const motor of connection.motors.values()) motor.enabled_hint = false;
    await assert.rejects(connection.setAllMotorZeros(), /ZERO_ALL/);
});
