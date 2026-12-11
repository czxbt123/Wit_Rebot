import test from 'node:test';
import assert from 'node:assert/strict';
import { Box3, BoxGeometry, Group, Mesh, Vector3 } from 'three';
import { MaterialScene } from '../src/renderer/MaterialScene.js';
import { SceneManager } from '../src/renderer/SceneManager.js';
import { createEnvironmentCollisionChecker } from '../src/robot/ModelGround.js';

function addCollisionBody(parent, name, size) {
    const link = new Group();
    link.name = name;
    const collider = new Group();
    collider.isURDFCollider = true;
    collider.add(new Mesh(new BoxGeometry(size, size, size)));
    link.add(collider);
    parent.add(link);
    return link;
}

test('robot links cannot pass below the ground plane', () => {
    const root = new Group();
    addCollisionBody(root, 'base_link', 0.1);
    const arm = addCollisionBody(root, 'link1', 0.1);
    arm.position.y = 0.1;
    const model = { threeObject: root, rootLink: 'base_link' };
    const check = createEnvironmentCollisionChecker(model, () => ({ groundY: 0 }));

    assert.deepEqual(check(), []);
    arm.position.y = 0;
    assert.deepEqual(check(), ['link1 ↔ {ground}']);
});

test('the platform blocks motion and the displayed workpieces do not', () => {
    const root = new Group();
    const arm = addCollisionBody(root, 'link1', 0.02);
    const materialScene = new MaterialScene();
    materialScene.root.visible = true;
    const scene = { materialScene, groundPlane: { position: { y: 0 } } };
    const getEnvironment = () => SceneManager.prototype.getMotionEnvironment.call(scene);
    const check = createEnvironmentCollisionChecker({ threeObject: root }, getEnvironment);
    const cube = materialScene.pieces.get('red').mesh;

    assert.deepEqual(getEnvironment().obstacles.map(object => object.name), ['Platform']);
    assert.equal(cube.visible, true);
    arm.position.copy(cube.position);
    assert.deepEqual(check(), []);
    arm.position.y = 0.014;
    assert.deepEqual(check(), ['link1 ↔ Platform']);
});

test('TCP gizmo checks workpieces and non-adjacent links while allowing assembled neighbors', () => {
    const root = new Group();
    const base = addCollisionBody(root, 'base_link', 0.1);
    const link1 = addCollisionBody(root, 'link1', 0.1);
    const link2 = addCollisionBody(root, 'link2', 0.025);
    const materialScene = new MaterialScene();
    const red = materialScene.pieces.get('red').mesh;
    materialScene.root.visible = true;
    materialScene.deck.position.x = 2;
    materialScene.pieces.get('yellow').mesh.position.x = 2;
    materialScene.pieces.get('blue').mesh.position.x = 2;
    red.visible = false;
    red.position.set(0.25, 0.2, 0);
    link1.position.x = 0.04;
    link2.position.copy(red.position);
    const scene = { materialScene, groundPlane: { position: { y: -1 } } };
    const model = { threeObject: root, rootLink: base.name, joints: new Map([
        ['joint1', { parent: base.name, child: link1.name }],
        ['joint2', { parent: link1.name, child: link2.name }],
    ]) };
    const check = createEnvironmentCollisionChecker(model,
        () => SceneManager.prototype.getMotionEnvironment.call(scene, true), null, { selfCollision: true });

    assert.deepEqual(check(), [`link2 ↔ ${red.name}`]);
    link2.position.set(0.01, 0.01, 0);
    assert.deepEqual(check(), ['base_link ↔ link2']);
    link2.position.set(0.057, 0.01, 0);
    assert.deepEqual(check(), ['base_link ↔ link2']);
    link2.position.set(0.16, 0.02, 0);
    assert.deepEqual(check(), []);
});

test('fixed wrist attachments may overlap each other and still collide with upstream links', () => {
    const root = new Group();
    const camera = addCollisionBody(root, 'camera_link', 0.1);
    const housing = addCollisionBody(root, 'gripper_center', 0.1);
    const forearm = addCollisionBody(root, 'link5', 0.1);
    camera.position.x = 0.04;
    housing.position.x = 0.07;
    forearm.position.x = 0.2;
    const model = { threeObject: root, joints: new Map([
        ['camera_joint', { type: 'fixed', parent: 'link6', child: camera.name }],
        ['gripper_center_joint', { type: 'fixed', parent: 'link6', child: housing.name }],
    ]) };
    const check = createEnvironmentCollisionChecker(model, () => ({}), null, { selfCollision: true });

    assert.deepEqual(check(), []);
    forearm.position.x = -0.04;
    assert.deepEqual(check(), ['camera_link ↔ link5']);
});

test('HT gripper housing and fingers are an intentional adjacent contact pair', () => {
    const root = new Group();
    addCollisionBody(root, 'gripper_center', 0.1);
    addCollisionBody(root, 'L_finger', 0.04);
    const model = { threeObject: root, joints: new Map() };
    const check = createEnvironmentCollisionChecker(model, () => ({}), null, { selfCollision: true });

    assert.deepEqual(check(), []);
});

test('a workpiece rigidly carried by the probe cannot enter the platform', () => {
    const root = new Group();
    const arm = addCollisionBody(root, 'link1', 0.02);
    arm.position.y = 0.2;
    const carriedGeometry = new BoxGeometry(0.05, 0.05, 0.05);
    const carriedMatrix = new Group().matrix;
    carriedMatrix.setPosition(0, 0.02, 0);
    const platform = new Mesh(new BoxGeometry(0.46, 0.018, 0.36));
    platform.name = 'Platform';
    platform.position.y = 0.009;
    const check = createEnvironmentCollisionChecker(
        { threeObject: root },
        () => ({ groundY: null, obstacles: [platform] }),
        () => [{ name: 'Held workpiece', geometry: carriedGeometry, matrix: carriedMatrix }],
    );

    assert.deepEqual(check(), ['Held workpiece ↔ Platform']);
    carriedMatrix.setPosition(0, 0.06, 0);
    assert.deepEqual(check(), []);
});

test('the held workpiece may touch a finger surface but cannot enter it', () => {
    const root = new Group();
    const finger = addCollisionBody(root, 'L_finger', 0.02);
    const carried = { name: 'Held workpiece', geometry: new BoxGeometry(0.05, 0.05, 0.05),
        matrix: new Group().matrix };
    const check = createEnvironmentCollisionChecker({ threeObject: root }, () => ({}), () => [carried]);
    finger.position.x = 0.035;
    assert.deepEqual(check(), []);
    finger.position.x = 0.033;
    assert.deepEqual(check(), ['L_finger ↔ Held workpiece']);
});

test('gripper motion queries report the selected workpiece without creating a grasp', async () => {
    const robot = new Group();
    const left = addCollisionBody(robot, 'L_finger', 0.01);
    const right = addCollisionBody(robot, 'R_finger', 0.01);
    const links = new Map([
        ['L_finger', { threeObject: left }],
        ['R_finger', { threeObject: right }],
    ]);
    const { scene, model, tcp } = await materialFixture(links, robot);
    const center = scene.pieces.get('red').body.translation();
    tcp.position.copy(center);
    left.position.copy(center).add(new Vector3(0, 0.0302, 0));
    right.position.copy(center).add(new Vector3(0, -0.040, 0));
    const single = scene.checkGripper(model);
    assert.deepEqual([...single.fingers], ['L_finger']);
    assert.equal(single.target, 'red');
    assert.equal(single.blocked, false);

    right.position.y = center.y - 0.0302;
    assert.deepEqual([...scene.checkGripper(model).fingers], ['L_finger', 'R_finger']);
    assert.equal(scene.checkGripper(model, { target: 'yellow' }).fingers.size, 0);
    assert.equal(scene.carried, null);

    left.position.y -= 0.002;
    const overlap = scene.checkGripper(model);
    assert.deepEqual(overlap.blockedContacts, [{ finger: 'L_finger', color: 'red' }]);
});

test('consecutive Rapier contacts on both jaws create the fixed grasp', async () => {
    const robot = new Group();
    const left = addCollisionBody(robot, 'L_finger', 0.01);
    const right = addCollisionBody(robot, 'R_finger', 0.01);
    const links = new Map([['L_finger', { threeObject: left }], ['R_finger', { threeObject: right }]]);
    const { scene, model, tcp, advance } = await materialFixture(links, robot);
    const center = scene.pieces.get('red').body.translation();
    left.position.copy(center).add(new Vector3(0, 0, 0.03004));
    right.position.copy(center).add(new Vector3(0, 0, -0.040));
    tcp.position.copy(center);
    tcp.rotation.x = Math.PI / 2;
    scene.physics.bindModel(model, tcp);
    scene.beginClosing(() => 1);
    advance(8);
    assert.equal(scene.carried, null);
    right.position.z = center.z - 0.03004;
    advance(12);
    assert.equal(scene.carried?.mesh.name, 'Red cube');
    assert.ok(scene.physics.grasp?.isValid());
});

async function materialFixture(links = new Map(), root = new Group()) {
    const scene = new MaterialScene();
    scene.root.visible = true;
    const tcp = new Group();
    root.add(tcp);
    links.set('tcp_link', { threeObject: tcp });
    const model = { threeObject: root, links, getLink: name => links.get(name) };
    let time = 0;
    const advance = (steps) => {
        for (let index = 0; index < steps; index++) {
            time += 1000 / 120;
            scene.update(time, model, tcp);
        }
    };
    scene.update(time, model, tcp);
    await scene.loading;
    advance(2);
    return { scene, model, tcp, advance };
}

test('material redraw ignores small drift but displays accumulated movement and rotation', async () => {
    const { scene } = await materialFixture();
    const { body, mesh } = scene.pieces.get('red');
    const shown = mesh.position.clone();
    body.setTranslation({ x: shown.x + 0.00002, y: shown.y, z: shown.z }, true);
    const rotation = mesh.quaternion;
    body.setRotation({ x: -rotation.x, y: -rotation.y, z: -rotation.z, w: -rotation.w }, true);
    assert.equal(scene.physics.syncMeshes(), false);
    assert.equal(mesh.position.x, shown.x);
    body.setTranslation({ x: shown.x + 0.0002, y: shown.y, z: shown.z }, true);
    assert.equal(scene.physics.syncMeshes(), true);
    assert.ok(mesh.position.x > shown.x + 0.0001);
    body.setRotation({ x: 0, y: Math.sin(0.01), z: 0, w: Math.cos(0.01) }, true);
    assert.equal(scene.physics.syncMeshes(), true);
});

test('the Web grasp follows the TCP, then falls under gravity after release', async () => {
    const { scene, tcp, advance } = await materialFixture();
    const { mesh, half } = scene.pieces.get('red');
    tcp.position.copy(mesh.position);
    tcp.position.x += 0.06;
    advance(1);
    assert.equal(scene.attach('red', 1.2), true);
    const before = mesh.position.y;
    for (let index = 0; index < 30; index++) {
        tcp.position.y += 0.004;
        advance(1);
    }
    advance(6);
    const lifted = mesh.position.y;
    assert.ok(Math.abs(lifted - before - 0.12) < 0.003);
    assert.equal(scene.release(), true);
    assert.equal(mesh.position.y, lifted);
    advance(9);
    assert.ok(mesh.position.y < lifted - 0.01 && mesh.position.y > before + 0.04);
    advance(90);
    assert.ok(Math.abs(mesh.position.y - 0.018 - half.y) < 0.003);
});

test('robot collider tips the cylinder and it keeps sliding after contact', async () => {
    const robot = new Group();
    const pusher = addCollisionBody(robot, 'finger', 0.022);
    pusher.position.set(-0.105, 0.078, 0);
    const { scene, advance } = await materialFixture(new Map([['finger', { threeObject: pusher }]]), robot);
    const { body, mesh, home } = scene.pieces.get('yellow');
    advance(160);
    assert.equal(body.isSleeping(), true);
    assert.equal(scene.physics.hasNearbyFreeWorkpiece(), false);
    assert.equal(scene.physics.hasNearbyFreeWorkpiece(0.10), true);
    for (let index = 0; index < 32; index++) {
        pusher.position.x += 0.003;
        advance(1);
    }
    const pushedX = mesh.position.x;
    pusher.position.y += 0.2;
    advance(12);
    assert.ok(mesh.position.x > pushedX + 0.008);
    advance(140);
    assert.ok(Math.abs(new Vector3(0, 1, 0).applyQuaternion(mesh.quaternion).y) < 0.2);
    assert.ok(mesh.position.x > home.x + 0.05);
    scene.reset();
    assert.ok(mesh.position.distanceTo(home) < 1e-6);
    assert.equal(mesh.quaternion.w, 1);
});

test('fast-moving material stays inside each side of the workspace', async () => {
    const { scene, advance } = await materialFixture();
    const { body, mesh } = scene.pieces.get('blue');
    const centerX = -0.195;
    const limit = { x: 1.1, z: 0.9, y: 3 };
    const margin = { x: centerX, y: 0, z: 0 };
    const bounds = new Box3();
    for (const axis of ['x', 'z', 'y']) {
        const directions = axis === 'y' ? [1] : [-1, 1];
        for (const direction of directions) {
            scene.reset();
            body.setTranslation({ x: centerX, y: 0.35, z: 0 }, true);
            body.setLinvel({ x: 0, y: 0, z: 0, [axis]: direction * 16 }, true);
            let reachedBoundary = false;
            for (let step = 0; step < 120; step++) {
                advance(1);
                bounds.setFromObject(mesh);
                const extreme = direction > 0 ? bounds.max[axis] : bounds.min[axis];
                const distance = direction * (extreme - margin[axis]);
                assert.ok(distance <= limit[axis] + 0.004, `${axis} escaped beyond ${distance} m`);
                reachedBoundary ||= distance >= limit[axis] - 0.055;
            }
            assert.ok(reachedBoundary, `material must reach the ${axis} boundary`);
        }
    }
});
