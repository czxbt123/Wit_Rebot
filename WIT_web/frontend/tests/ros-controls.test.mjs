import test from 'node:test';
import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';

const robotSource = await readFile(new URL('../src/robot/RobotConnection.js', import.meta.url), 'utf8');
const { RobotConnection } = await import(`data:text/javascript;base64,${Buffer.from(robotSource).toString('base64')}`);
const uiSource = await readFile(new URL('../src/ui/ConnectionUI.js', import.meta.url), 'utf8');
const jointUiSource = await readFile(new URL('../src/ui/JointControlsUI.js', import.meta.url), 'utf8');
const mainSource = await readFile(new URL('../src/main.js', import.meta.url), 'utf8');
const indexSource = await readFile(new URL('../index.html', import.meta.url), 'utf8');
const visionSource = await readFile(new URL('../src/ui/VisionUI.js', import.meta.url), 'utf8');
const sdkSource = await readFile(new URL('../src/ui/SdkUI.js', import.meta.url), 'utf8');
const teachingSource = await readFile(new URL('../src/ui/TeachingUI.js', import.meta.url), 'utf8');
const sceneSource = await readFile(new URL('../src/renderer/SceneManager.js', import.meta.url), 'utf8');

function readyConnection() {
    const connection = new RobotConnection();
    connection.connected = true;
    connection.connectionType = 'ros';
    connection.rosSessionId = 'a'.repeat(32);
    connection.rosStatus = {
        ros_session: true, feedback_valid: true, hardware_ready: true,
        hardware_recoverable: true,
        motors_enabled: true, control_ready: true, control_lease_valid: true,
        control_allowed: true, web_control_authorized: true,
        motion_blocked: false, executing: false,
        measured_positions: [0, 0, 0, 0, 0, 0],
    };
    return connection;
}

test('panel exposes ordinary WITD and optional ROS lifecycle controls', () => {
    for (const id of ['witd-connect-btn','witd-disconnect-btn','witd-enable-btn','witd-disable-btn']) {
        assert.match(uiSource, new RegExp(`id="${id}"`));
    }
    for (const id of ['ros-connect-btn','ros-disconnect-btn','ros-enable-btn','ros-disable-btn',
        'ros-mirror-feedback','ros-allow-control','ros-auto-home']) {
        assert.match(uiSource, new RegExp(`id="${id}"`));
    }
    for (const state of ['session','hardware','enabled','authorization']) {
        assert.match(uiSource, new RegExp(`data-ros-state="${state}"`));
    }
    assert.match(uiSource, /id="witd-address"/);
    assert.doesNotMatch(uiSource, /id="witd-address"[^>]+readonly/);
    assert.match(uiSource, /id="witd-control-mode"[^>]+class="notranslate"[^>]+translate="no"/);
    assert.match(uiSource, /value="mit"[^>]+translate="no">MIT<\/option>/);
});

test('the app owns translation and direct WITD TCP uses ordinary feedback and staged execution', () => {
    assert.match(indexSource, /<html[^>]+class="notranslate"[^>]+translate="no"/);
    assert.match(indexSource, /<meta name="google" content="notranslate">/);
    assert.match(mainSource, /connected && this\.robotConnection\.hasValidFeedback\(\)/);
    assert.match(mainSource, /connectionType === 'witd'[\s\S]*?'tcpDirectExecuteReady'/);
    assert.match(mainSource, /const checked = available && preferred/);
});

test('connection panel supports floating resize and left/right docking', () => {
    assert.match(
        uiSource,
        /registerPanel\('floating-connection-panel', undefined, true\)/,
    );
});

test('managed SDK panel uses the active robot connection without a shell', () => {
    assert.match(indexSource, /id="toggle-sdk"/);
    assert.match(indexSource, /id="floating-sdk-panel"/);
    assert.match(sdkSource, /\/api\/sdk\/gravity\/start/);
    assert.match(sdkSource, /\/api\/sdk\/gravity\/stop/);
    assert.match(indexSource, /id="sdk-script-list"/);
    assert.match(indexSource, /id="sdk-output"/);
    assert.doesNotMatch(indexSource, /floating-terminal|terminal-container/);
    assert.doesNotMatch(mainSource, /TerminalUI/);
});

test('teaching automatically records simulation targets or measured feedback', () => {
    assert.doesNotMatch(indexSource, /id="teaching-record-source"/);
    assert.match(indexSource, /id="teaching-gravity-toggle"/);
    assert.match(teachingSource, /this\.sdkUI\?\.active \? 'measured' : 'target'/);
    assert.match(teachingSource, /this\.targetProvider\?\.\(\)/);
    assert.match(teachingSource, /this\.connection\.rosStatus\?\.measured_positions/);
    assert.match(jointUiSource, /getTeachingTargetPositions/);
});

test('former Structure entry is an X-ray toggle and joint inset refits every pose', () => {
    assert.match(indexSource, /id="toggle-xray-mode"/);
    assert.match(indexSource, /data-i18n="xrayMode"/);
    assert.match(mainSource, /sceneManager\.xrayEnabled/);
    assert.match(sceneSource, /showCOM \|\| this\.xrayEnabled/);
    assert.match(jointUiSource, /this\.fitPreviewCamera\(model\);/);
});

test('TCP Data and Axes are merged into one TCP Control entry with actual and target poses', () => {
    assert.equal((indexSource.match(/id="toggle-tcp-control"/g) || []).length, 1);
    assert.doesNotMatch(indexSource, /id="toggle-axes-btn"/);
    for (const id of ['tcp-actual-pose', 'tcp-target-pose', 'tcp-drag-reference', 'tcp-execute-target']) {
        assert.match(indexSource, new RegExp(`id="${id}"`));
    }
    assert.match(mainSource, /this\.setSceneControlMode\('gizmo'\)/);
});

test('Vision panel uses the configured URDF camera and keeps preview independent from robot control', () => {
    for (const id of ['toggle-vision', 'floating-vision-panel', 'vision-model-toggle',
        'vision-rescan', 'vision-disconnect', 'vision-device-select', 'vision-camera-image']) {
        assert.match(indexSource, new RegExp(`id="${id}"`));
    }
    assert.doesNotMatch(indexSource, /id="vision-camera-image"[^>]+src=/);
    assert.match(indexSource, /id="vision-model-toggle"[^>]*checked/);
    assert.doesNotMatch(visionSource, /fetch\('\/api\/vision\/model\/camera\.stl'/);
    assert.match(visionSource, /camera_link/);
    assert.match(visionSource, /frame\.visible = visible/);
    assert.match(visionSource, /\/api\/vision\/camera\/devices/);
    assert.match(visionSource, /scanAndConnect\(\)/);
    assert.match(visionSource, /\/api\/vision\/camera\/connect/);
    assert.match(visionSource, /window\.setInterval\(\(\) => this\.refreshStatus\(\), 1000\)/);
    assert.doesNotMatch(visionSource, /enableRos|moveRos|sendPosition|\/api\/ros\/move/);
    assert.match(indexSource, /id="toggle-vision"[\s\S]*?data-i18n="visual"/);
});

test('Vision panel omits unmanaged algorithm launch controls and keeps SDK Apps separate', () => {
    for (const id of ['vision-algorithm-mode', 'vision-target-class', 'vision-extra-classes',
        'vision-algorithm-start', 'vision-algorithm-stop', 'vision-algorithm-status']) {
        assert.doesNotMatch(indexSource, new RegExp(`id="${id}"`));
    }
    assert.doesNotMatch(indexSource, /visionAlgorithmControl|Algorithm control|算法控制/);
    assert.doesNotMatch(visionSource, /\/api\/vision\/algorithm\//);
    assert.match(indexSource, /id="toggle-sdk"/);
    assert.match(indexSource, /id="vision-camera-image"/);
});

test('TCP free drag, axis translation, tool rotation and joint-ring rotation share one staged target path', () => {
    assert.match(mainSource, /drag\.operation === 'rotate'/);
    assert.match(mainSource, /drag\.operation === 'free'/);
    assert.match(mainSource, /tryTcpPreview\([\s\S]*?stageTcpTargetPreview\(\)/);
    assert.match(mainSource, /commitGizmoJoint\([\s\S]*?stageTcpTargetPreview\(\)/);
    assert.match(mainSource, /getTcpPoseForJointPositions\(targetPositions, 'target'\)/);
});

test('TCP preview coalesces pointer samples and flushes the final pose on release', () => {
    assert.match(mainSource, /const TCP_PREVIEW_INTERVAL_MS = 1000 \/ 100/);
    assert.match(mainSource, /now < \(drag\.nextPreviewAt \?\? 0\)/);
    assert.match(mainSource, /drag\.nextPreviewAt = now \+ TCP_PREVIEW_INTERVAL_MS/);
    assert.match(mainSource, /trackTcpGizmo\(drag, this\.sceneTcp\.frame, \{ force: true \}\)/);
});

test('enable submits directly without opening the safety confirmation dialog', () => {
    const enableHandler = uiSource.split('async handleEnableRos()', 2)[1]
        .split('async handleDisableRos()', 1)[0];
    assert.doesNotMatch(enableHandler, /confirmRosAction|rosEnableConfirm/);
    assert.match(enableHandler, /enableRos\(\)/);
});

test('Web control authorization toggles directly without a confirmation dialog', () => {
    const controlHandler = uiSource.split('async handleRosControlToggle()', 2)[1]
        .split('updateRosStatus(status)', 1)[0];
    assert.doesNotMatch(controlHandler, /confirmRosAction|rosControlSafetyConfirm/);
    assert.match(controlHandler, /setRosControlAllowed\(allowed\)/);
});

test('active disconnect submits safe-home intent without a confirmation dialog', () => {
    const disconnectHandler = uiSource.split('async handleDisconnectRos()', 2)[1]
        .split('async handleEnableRos()', 1)[0];
    assert.doesNotMatch(disconnectHandler, /confirmRosAction|rosDisconnectHomeConfirm/);
    assert.match(disconnectHandler, /disconnectRos\(true, returnHome, returnHome\)/);
});

test('new ROS session resets mirror and never sends motion during connect', async () => {
    const connection = new RobotConnection();
    connection.mirrorRosFeedback = true;
    connection.rosFollowEnabled = true;
    const calls = [];
    connection.request = async (path) => {
        calls.push(path);
        if (path === '/api/ros/connect') return {
            session_id: 'a'.repeat(32), connected: true, ros_session: true,
            feedback_valid: true, measured_positions: [0,0,0,0,0,0],
        };
        if (path === '/api/config') return { control_mode: 'position' };
        return {};
    };
    connection.startRosPolling = () => {};
    await connection.connectRos();
    assert.equal(connection.mirrorRosFeedback, false);
    assert.equal(connection.rosFollowEnabled, false);
    assert.deepEqual(calls, ['/api/ros/connect', '/api/config']);
});

test('ROS heartbeat tolerates transient failures before disconnecting', () => {
    assert.match(robotSource, /MAX_ROS_HEARTBEAT_FAILURES = 3/);
    assert.match(robotSource, /rosHeartbeatFailures >= MAX_ROS_HEARTBEAT_FAILURES/);
    assert.match(robotSource, /rosHeartbeatFailures = 0/);
});

test('mirroring publishes measured feedback, never controller targets', () => {
    const connection = readyConnection();
    const frames = [];
    connection.onStateUpdate = state => frames.push([...state.positions]);
    connection.handleRosStatus({
        measured_positions: [1,2,3,4,5,6], target_positions: [6,5,4,3,2,1],
        feedback_valid: true,
    });
    assert.equal(frames.length, 0);
    connection.setRosMirror(true);
    assert.deepEqual(frames.at(-1), [1,2,3,4,5,6]);
    assert.deepEqual(connection.getState().target_positions, [6,5,4,3,2,1]);
});

test('all backend-equivalent gates are required before Send Position', () => {
    const connection = readyConnection();
    assert.equal(connection.canSendMotion(), true);
    for (const field of ['feedback_valid','hardware_ready','motors_enabled','control_ready',
        'control_lease_valid','control_allowed','web_control_authorized']) {
        connection.rosStatus[field] = false;
        assert.equal(connection.canSendMotion(), false, field);
        connection.rosStatus[field] = true;
    }
    connection.rosStatus.motion_blocked = true;
    assert.equal(connection.canSendMotion(), false);
});

test('authorized target sends exactly one request only when explicitly invoked', async () => {
    const connection = readyConnection();
    const requests = [];
    connection.request = async (path, options) => {
        requests.push({ path, body: JSON.parse(options.body) });
        return { ...connection.rosStatus, executing: true };
    };
    assert.equal(requests.length, 0);
    await connection.moveRosJoints({ 2: .5 }, .4, .9);
    assert.equal(requests.length, 1);
    assert.equal(requests[0].path, '/api/ros/move');
    assert.deepEqual(requests[0].body.positions, [0,0,.5,0,0,0]);
    assert.equal(requests[0].body.velocity_scaling, .4 / 3.0);
});

test('a J7-only edit sends no J1-J6 trajectory', async () => {
    const connection = readyConnection();
    const requests = [];
    connection.request = async (path, options) => {
        requests.push({ path, body: JSON.parse(options.body) });
        return { ...connection.rosStatus, executing: true };
    };
    await connection.moveRosJoints({}, .2, 1.0);
    assert.equal(requests.length, 1);
    assert.equal(requests[0].path, '/api/ros/move');
    assert.equal(requests[0].body.positions, null);
    assert.ok(Math.abs(requests[0].body.gripper_position - .04 / 1.78) < 1e-12);
});

test('live drag follow rate limits requests, keeps only the latest target, and stops explicitly', async () => {
    const connection = readyConnection();
    const requests = [];
    connection.request = async (path, options) => {
        requests.push({ path, body: JSON.parse(options.body) });
        return { ...connection.rosStatus, follow_active: path === '/api/ros/follow' };
    };
    await connection.setRosFollowEnabled(true);
    connection.rosFollowLastSend = Date.now();
    const joints = value => [value, 0, 0, 0, 0, 0];
    assert.equal(connection.queueRosFollow(joints(0.1), 0.3), true);
    assert.equal(connection.queueRosFollow(joints(0.2), 0.3), true);
    assert.equal(connection.queueRosFollow(joints(-0.1), 0.3), true);
    await new Promise(resolve => setTimeout(resolve, 130));
    const targets = requests.filter(item => item.path === '/api/ros/follow');
    assert.equal(targets.length, 1);
    assert.equal(targets[0].body.positions[0], -0.1);
    assert.ok(Math.abs(targets[0].body.velocity_scaling - 0.1) < 1e-12);
    await connection.stopRosFollow(false);
    assert.equal(requests.at(-1).path, '/api/ros/follow/stop');
    assert.equal(connection.rosFollowLatest, null);
});

test('TCP live follow defaults on and drag release, blur, and stale feedback stop it', () => {
    assert.match(indexSource, /id="tcp-live-follow" checked/);
    assert.match(mainSource, /const finish = \(\) => \{[\s\S]*?stopTcpLiveFollow\(false\)/);
    assert.match(mainSource, /window\.addEventListener\('blur',[\s\S]*?stopTcpLiveFollow\(false\)/);
    assert.match(robotSource, /rosFollowEnabled && !this\.canFollowMotion\(\)/);
    assert.match(robotSource, /ROS_FOLLOW_INTERVAL_MS = 50/);
    assert.match(mainSource, /this\.jointGizmo\?\.drag \|\| this\.tcpGizmo\?\.drag/);
    const connection = readyConnection();
    connection.rosFollowEnabled = true;
    connection.rosFollowLatest = { positions: [1,1,1,1,1,1], velocity_scaling: 0.2 };
    connection.markDisconnected();
    assert.equal(connection.rosFollowEnabled, false);
    assert.equal(connection.rosFollowLatest, null);
});

test('real-robot desired speed uses the product limit while ROS keeps normalized scaling', () => {
    assert.match(jointUiSource, /this\.commandVelocity = 1\.0/);
    assert.match(jointUiSource, /this\.commandVelocityMaximum = 3\.0/);
    assert.match(jointUiSource, /velocitySlider\.max = this\.commandVelocityMaximum\.toString\(\)/);
    assert.match(jointUiSource, /Math\.min\(\.\.\.configuredVelocityLimits\)/);
    assert.match(robotSource, /queueRosFollow\(positions, velocity = 1\.0\)/);
    assert.match(robotSource, /Math\.min\(1, maxVelocity \/ 3\.0\)/);
    assert.match(robotSource, /Math\.min\(productVelocityMaximum, velocity\)/);
});

test('active disconnect passes safe-home intent only after confirmation flag', async () => {
    const connection = readyConnection();
    let body, pollingStops = 0;
    connection.stopRosPolling = () => { pollingStops += 1; };
    connection.request = async (_path, options) => {
        assert.equal(pollingStops, 0, 'heartbeat must remain active during safe-home');
        body = JSON.parse(options.body);
        return {};
    };
    await connection.disconnectRos(true, true, true);
    assert.equal(body.return_home, true);
    assert.equal(body.confirmed, true);
    assert.equal(body.user_initiated, true);
    assert.equal(pollingStops, 1, 'polling stops only after disconnect succeeds');
});

test('failed safe-home keeps ROS polling and session available', async () => {
    const connection = readyConnection();
    let pollingStops = 0;
    connection.stopRosPolling = () => { pollingStops += 1; };
    connection.request = async () => { throw new Error('实测关节未到位'); };
    await assert.rejects(connection.disconnectRos(true, true, true), /未到位/);
    assert.equal(pollingStops, 0);
    assert.ok(connection.rosSessionId);
});
