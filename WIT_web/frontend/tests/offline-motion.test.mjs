import test from 'node:test';
import assert from 'node:assert/strict';
import { BoxGeometry, Group, Mesh, Quaternion, Vector3 } from 'three';
import { JointControlsUI } from '../src/ui/JointControlsUI.js';
import { solveTcpJog } from '../src/robot/CartesianFrameMotion.js';

class Collider extends Group {
    constructor() {
        super();
        this.isURDFCollider = true;
    }
}

test('TCP drag advances the pose at its configured servo step', () => {
    const makeModel = () => {
        const root = new Group();
        const jointNode = new Group();
        jointNode.name = 'joint1';
        jointNode.axis = new Vector3(1, 0, 0);
        const link = new Group();
        link.name = 'tcp_link';
        root.add(jointNode);
        jointNode.add(link);
        const joint = { name: jointNode.name, currentValue: 0, type: 'prismatic', threeObject: jointNode };
        return {
            threeObject: root,
            joints: new Map([[joint.name, joint]]),
            getJoint: () => joint,
            getLink: () => ({ threeObject: link }),
        };
    };
    const model = makeModel();
    const probe = makeModel();
    const parent = new Group();
    const probeParent = new Group();
    parent.add(model.threeObject);
    probeParent.matrixAutoUpdate = false;
    probeParent.add(probe.threeObject);
    const ui = new JointControlsUI({ redraw() {} });
    ui.createFrameProbe = () => ({ probe, frame: probeParent });
    ui.applyJointToModel = (target, _name, value) => {
        target.getJoint().currentValue = value;
        target.getJoint().threeObject.position.x = value;
    };
    ui.syncOfflineSliders = () => {};
    const move = (distance) => ui.moveOfflineFrame(
        model, model.getLink().threeObject, new Vector3(1, 0, 0), distance, true, 'free',
    );

    assert.equal(move(0.0009).status, 'ok');
    parent.position.y = 0.01;
    assert.equal(move(0.0009).status, 'ok');

    const servo = () => ui.moveOfflineFrame(
        model, model.getLink().threeObject, new Vector3(1, 0, 0), 0.02, true, 'free', null, { servoSeconds: 0.016 },
    );
    ui.applyJointToModel(model, 'joint1', 0);
    assert.equal(servo().status, 'ok');
    assert.ok(Math.abs(model.getJoint().currentValue - 0.0008) < 1e-9);

    // The live preview can request position only, and still checks the swept pose.
    ui.applyJointToModel(model, 'joint1', 0);
    let blockMidpoint = true;
    ui.createFrameProbe = () => ({
        probe, frame: probeParent,
        check: () => blockMidpoint && probe.getJoint().currentValue > 0 &&
            probe.getJoint().currentValue < 0.0006 ? ['Workpiece'] : [],
    });
    const preview = () => ui.moveOfflineFrame(model, model.getLink().threeObject, null, 0, true, 'translate', null,
        { tcpTarget: { target: new Vector3(0.0008, 0.01, 0) } });
    assert.deepEqual(preview(), { status: 'collision', contacts: ['Workpiece'] });
    assert.equal(model.getJoint().currentValue, 0);
    blockMidpoint = false;
    assert.equal(preview().status, 'ok');
    assert.ok(Math.abs(model.getJoint().currentValue - 0.0008) < 0.00005);
});

test('an existing self contact does not lock recovery motion, but a new contact is blocked', () => {
    const makeModel = () => {
        const root = new Group();
        const jointNode = new Group();
        jointNode.name = 'joint1';
        jointNode.axis = new Vector3(1, 0, 0);
        const link = new Group();
        root.add(jointNode);
        jointNode.add(link);
        const joint = { name: 'joint1', currentValue: 0, type: 'prismatic', threeObject: jointNode };
        return {
            threeObject: root,
            joints: new Map([[joint.name, joint]]),
            getJoint: () => joint,
            getLink: () => ({ threeObject: link }),
        };
    };
    const model = makeModel();
    const probe = makeModel();
    const frame = new Group();
    frame.matrixAutoUpdate = false;
    frame.add(probe.threeObject);
    const ui = new JointControlsUI({ redraw() {} });
    let addNewContact = false;
    ui.createFrameProbe = () => ({
        probe,
        frame,
        check: () => ['link2 <-> link5', ...(addNewContact && probe.getJoint().currentValue > 0
            ? ['link3 <-> link6'] : [])],
    });
    ui.applyJointToModel = (target, _name, value) => {
        target.getJoint().currentValue = value;
        target.getJoint().threeObject.position.x = value;
    };
    ui.syncOfflineSliders = () => {};

    const preview = () => ui.moveOfflineFrame(model, model.getLink().threeObject, null, 0, true, 'translate', null,
        { tcpTarget: { target: new Vector3(0.001, 0, 0) } });
    assert.equal(preview().status, 'ok');
    assert.ok(model.getJoint().currentValue > 0);

    ui.applyJointToModel(model, 'joint1', 0);
    addNewContact = true;
    assert.deepEqual(preview(), { status: 'collision', contacts: ['link3 <-> link6'] });
    assert.equal(model.getJoint().currentValue, 0);
});

test('TCP joint travel can increase for faster drag while still respecting angle limits', () => {
    const pivot = new Group();
    pivot.name = 'joint1';
    pivot.axis = new Vector3(0, 0, 1);
    const tcp = new Group();
    pivot.add(tcp);
    const joint = { name: pivot.name, currentValue: 0, type: 'revolute', threeObject: pivot,
        limits: { lower: -0.05, upper: 0.05 } };
    const model = { joints: new Map([[joint.name, joint]]) };
    const setJoint = (_, value) => {
        joint.currentValue = value;
        pivot.rotation.z = value;
    };
    const solve = (angle, travel) => solveTcpJog(model, tcp, new Vector3(),
        new Quaternion().setFromAxisAngle(pivot.axis, angle), setJoint, travel);

    assert.equal(solve(0.04).status, 'unreachable');
    assert.ok(joint.currentValue <= Math.PI / 180);

    setJoint(joint, 0);
    assert.equal(solve(0.04, 0.045).status, 'ok');
    assert.ok(Math.abs(joint.currentValue - 0.04) < 0.0005);

    setJoint(joint, 0);
    assert.equal(solve(0.06, 0.08).status, 'limit');
    assert.equal(joint.currentValue, joint.limits.upper);

    setJoint(joint, 0);
    const target = new Quaternion().setFromAxisAngle(pivot.axis, 0.04);
    assert.equal(solveTcpJog(model, tcp, new Vector3(), target, setJoint, 0.02, true).status, 'notConverged');
    assert.equal(solveTcpJog(model, tcp, new Vector3(0.1, 0, 0), target, setJoint, 0.08, true).status, 'unreachable');
});

test('single joint sampling stops before a workpiece crossed between clear endpoints', () => {
    const root = new Group();
    const pivot = new Group();
    const link = new Group();
    link.name = 'link1';
    const collider = new Collider();
    const mesh = new Mesh(new BoxGeometry(0.01, 0.01, 0.01));
    mesh.position.x = 0.15;
    root.add(pivot);
    pivot.add(link);
    link.add(collider);
    collider.add(mesh);
    const joint = { name: 'joint1', parent: 'base_link', child: 'link1',
        currentValue: 0, type: 'revolute', threeObject: pivot };
    const model = { threeObject: root, rootLink: 'base_link', joints: new Map([[joint.name, joint]]) };

    const obstacle = new Mesh(new BoxGeometry(0.01, 0.01, 0.01));
    obstacle.name = 'Workpiece';
    obstacle.position.set(0.15 * Math.cos(0.4), 0, -0.15 * Math.sin(0.4));
    const ui = new JointControlsUI({
        getMotionEnvironment: strict => ({ obstacles: strict ? [obstacle] : [] }),
    });
    ui.applyJointToModel = (body, name, angle) => {
        const candidate = body.joints.get(name);
        candidate.currentValue = angle;
        candidate.threeObject.rotation.y = angle;
    };

    assert.ok(ui.checkOfflineDrag(model, joint, 0.8) < 0.4);
    const result = ui.sampleOfflineJointDrag(model, joint, 0.8, true);
    assert.deepEqual(result.contacts, ['link1 ↔ Workpiece']);
    assert.ok(result.accepted > 0.2 && result.accepted < 0.4);
    assert.equal(joint.currentValue, 0);

    ui.applyJointToModel(model, joint.name, result.accepted);
    assert.deepEqual(ui.sampleOfflineJointDrag(model, joint, 0, true), { accepted: 0 });
});

test('offline Send Position animates through overlap at the selected speed', (context) => {
    const root = new Group();
    function addLink(name, x, y) {
        const body = new Group();
        body.name = name;
        body.position.set(x, y, 0);
        root.add(body);
        const collider = new Collider();
        body.add(collider);
        collider.add(new Mesh(new BoxGeometry(1, 1, 1)));
        return body;
    }
    addLink('base_link', 0, 0.5);
    addLink('link2', 4, 1);
    const moving = addLink('link5', 2, 1);
    const joint = { name: 'joint5', currentValue: 0, type: 'revolute', threeObject: moving };
    const model = { threeObject: root, rootLink: 'base_link', joints: new Map([['joint5', joint]]) };

    const frames = new Map();
    let id = 0;
    const globals = {
        requestAnimationFrame: (fn) => { frames.set(++id, fn); return id; },
        cancelAnimationFrame: (key) => frames.delete(key),
        window: {},
    };
    for (const [key, value] of Object.entries(globals)) {
        const original = Object.getOwnPropertyDescriptor(globalThis, key);
        Object.defineProperty(globalThis, key, { value, configurable: true });
        context.after(() => {
            if (original) Object.defineProperty(globalThis, key, original);
            else delete globalThis[key];
        });
    }

    const ui = new JointControlsUI({ currentModel: model, redraw() {}, render() {} });
    const applied = [];
    ui.applyJointToModel = (body, name, angle) => {
        const candidate = body.joints.get(name);
        candidate.currentValue = angle;
        candidate.threeObject.position.x = 2 + angle / (Math.PI / 6);
        if (body === model) applied.push(angle);
    };
    ui.syncOfflineSliders = () => {};
    const target = 50 * Math.PI / 180;
    ui.commandVelocity = 1;
    ui.animateModelToTargets(model, new Map([['joint5', target]]));
    const runFrame = time => {
        const scheduled = [...frames.values()];
        frames.clear();
        for (const callback of scheduled) callback(time);
    };
    runFrame(0);
    assert.equal(joint.currentValue, 0);
    runFrame(32);
    assert.ok(Math.abs(joint.currentValue - 0.032) < 1e-9);
    ui.commandVelocity = 2;
    runFrame(64);
    assert.ok(Math.abs(joint.currentValue - 0.096) < 1e-9);
    for (let time = 96; frames.size && time <= 1024; time += 32) runFrame(time);
    assert.equal(joint.currentValue, target);
    assert.ok(applied.some(angle => angle > Math.PI / 6));
    assert.equal(frames.size, 0);
});
