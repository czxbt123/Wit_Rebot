import { Matrix4, Quaternion, Vector3 } from 'three';
import { getCollisionHull } from './CollisionHulls.js';

const stepSize = 1 / 120;
const maxSteps = 6;
const zero = { x: 0, y: 0, z: 0 };
const identity = { ...zero, w: 1 };
const surface = 1;
const material = 2;
const robot = 4;
const jaw = 8;
const groups = (membership, filter) => (membership << 16) | filter;
const freeMaterial = groups(material, surface | material | robot | jaw);
const heldMaterial = groups(material, surface | material | robot);
const workspace = { centerX: -0.195, halfX: 1.1, halfZ: 0.9, height: 3 };
const displayPositionToleranceSq = 0.0001 ** 2;
const displayRotationToleranceSq = (0.0005 / 2) ** 2;
const fingerContactDistance = 0.0006;
const graspContactTolerance = 0.00025;
const manifoldContactTolerance = 0.00055;
const maxFingerPenetration = 0.0005;
const graspCenterTolerance = 0.002;
const maxGraspRelativeSpeed = 0.12;
const graspContactSteps = 2;
const approachClearance = 0.012;
const fingerLinks = ['L_finger', 'R_finger'];

export class MaterialPhysics {
    constructor(rapier, root, deckSize, pieces) {
        this.rapier = rapier;
        this.root = root;
        this.pieces = pieces;
        this.world = new rapier.World({ x: 0, y: -9.81, z: 0 });
        this.world.timestep = stepSize;
        this.world.maxCcdSubsteps = 3;
        this.world.numSolverIterations = 8;
        this.world.integrationParameters.normalizedAllowedLinearError = 0.0001;
        this.world.integrationParameters.normalizedPredictionDistance = maxFingerPenetration;
        this.fingerQueries = new Map();
        this.kinematics = [];
        this.robotColliders = new Map();
        this.model = null;
        this.elapsed = 0;
        this.inverseRoot = new Matrix4();
        this.transform = new Matrix4();
        this.scale = new Vector3();
        this.modelColliders = new WeakMap();

        const addSurface = (halfX, halfY, halfZ, x, y, z) => {
            this.world.createCollider(rapier.ColliderDesc.cuboid(halfX, halfY, halfZ)
                .setTranslation(x, y, z)
                .setFriction(0.48)
                .setCollisionGroups(groups(surface, material)));
        };
        const { centerX, halfX, halfZ, height } = workspace;
        const wallHalfThickness = 0.05;
        const outerHalfX = halfX + 2 * wallHalfThickness;
        const outerHalfZ = halfZ + 2 * wallHalfThickness;
        addSurface(outerHalfX, wallHalfThickness, outerHalfZ, centerX, -wallHalfThickness, 0);
        addSurface(outerHalfX, wallHalfThickness, outerHalfZ, centerX, height + wallHalfThickness, 0);
        for (const side of [-1, 1]) {
            addSurface(wallHalfThickness, height / 2, outerHalfZ,
                centerX + side * (halfX + wallHalfThickness), height / 2, 0);
            addSurface(halfX, height / 2, wallHalfThickness,
                centerX, height / 2, side * (halfZ + wallHalfThickness));
        }
        addSurface(deckSize.x / 2, deckSize.y / 2, deckSize.z / 2, 0, deckSize.y / 2, 0);

        for (const piece of pieces.values()) {
            const { half, home, mesh } = piece;
            const shape = mesh.geometry.type === 'CylinderGeometry'
                ? rapier.ColliderDesc.cylinder(half.y, half.x)
                : rapier.ColliderDesc.cuboid(half.x, half.y, half.z);
            piece.body = this.world.createRigidBody(rapier.RigidBodyDesc.dynamic()
                .setTranslation(home.x, home.y, home.z)
                .setLinearDamping(0.12)
                .setAngularDamping(0.5)
                .setCcdEnabled(true));
            piece.radius = half.length();
            piece.collider = this.world.createCollider(shape.setDensity(550)
                .setFriction(0.45).setRestitution(0.13).setCollisionGroups(freeMaterial), piece.body);
        }
    }

    bindModel(model, tcp) {
        this.release();
        for (const { body } of this.kinematics) this.world.removeRigidBody(body);
        this.kinematics.length = 0;
        this.robotColliders.clear();
        this.armGrasp(false);
        this.fingerQueries.clear();
        this.fingerQueryWorld?.free();
        this.fingerQueryWorld = null;
        this.anchor = null;
        this.elapsed = 0;
        this.lastTimestamp = null;
        this.model = model;
        if (!model) return;

        model.threeObject.updateWorldMatrix(true, true);
        let collidersByLink = this.modelColliders.get(model);
        if (!collidersByLink) {
            collidersByLink = this.prepareModelColliders(model);
            this.modelColliders.set(model, collidersByLink);
        }
        this.fingerQueryWorld = new this.rapier.World(zero);
        for (const [node, shapes] of collidersByLink) {
            if (fingerLinks.includes(node.name)) {
                this.fingerQueries.set(node.name, shapes.map(({ precise }) => this.fingerQueryWorld.createCollider(precise)));
            }
            const entry = this.addKinematic(node);
            for (const { shape } of shapes) {
                const collider = this.world.createCollider(shape, entry.body);
                this.robotColliders.set(collider.handle, entry);
                const { vertices } = collider.shape;
                for (let i = 0; i < vertices.length; i += 3) {
                    entry.radius = Math.max(entry.radius, Math.hypot(vertices[i], vertices[i + 1], vertices[i + 2]));
                }
            }
        }
        if (tcp) this.anchor = this.addKinematic(tcp).body;
    }

    prepareModelColliders(model) {
        const collidersByLink = new Map();
        const point = new Vector3();
        const linkFromMesh = new Matrix4();
        for (const link of model.links.values()) {
            const node = link.threeObject;
            const colliders = node?.children.filter(child => child.isURDFCollider);
            if (!colliders?.length) continue;
            const inverseLink = node.matrixWorld.clone().invert();
            const shapes = [];
            for (const collider of colliders) {
                collider.traverse(mesh => {
                    const position = mesh.geometry?.getAttribute('position');
                    if (!mesh.isMesh || !position?.count) return;
                    linkFromMesh.multiplyMatrices(inverseLink, mesh.matrixWorld);
                    const finger = fingerLinks.includes(node.name);
                    const baked = getCollisionHull(mesh.geometry);
                    let shape;
                    if (baked && linkFromMesh.determinant() > 0) {
                        const vertices = new Float32Array(baked.vertices.length);
                        for (let index = 0; index < vertices.length; index += 3) {
                            point.fromArray(baked.vertices, index).applyMatrix4(linkFromMesh).toArray(vertices, index);
                        }
                        shape = this.rapier.ColliderDesc.convexMesh(vertices, Uint32Array.from(baked.indices));
                    }
                    let precise;
                    if (finger || !shape) {
                        const points = new Float32Array(position.count * 3);
                        for (let index = 0; index < position.count; index++) {
                            point.fromBufferAttribute(position, index).applyMatrix4(linkFromMesh).toArray(points, index * 3);
                        }
                        shape ??= this.rapier.ColliderDesc.convexHull(points);
                        if (finger) {
                            const faces = mesh.geometry.index ? Uint32Array.from(mesh.geometry.index.array)
                                : Uint32Array.from({ length: position.count }, (_, index) => index);
                            precise = this.rapier.ColliderDesc.trimesh(points, faces,
                                this.rapier.TriMeshFlags.FIX_INTERNAL_EDGES_TWO_SIDED);
                        }
                    }
                    if (shape) shapes.push({ shape: shape.setFriction(0.32).setCollisionGroups(groups(finger ? jaw : robot, material)),
                        precise });
                });
            }
            collidersByLink.set(node, shapes);
        }
        return collidersByLink;
    }

    addKinematic(node) {
        const entry = { node, radius: 0, position: new Vector3(), rotation: new Quaternion(),
            start: new Vector3(), startRotation: new Quaternion(),
            interpolated: new Vector3(), interpolatedRotation: new Quaternion() };
        this.readPose(entry);
        const finger = fingerLinks.includes(node.name);
        entry.body = this.world.createRigidBody(this.rapier.RigidBodyDesc.kinematicPositionBased()
            .setTranslation(entry.position.x, entry.position.y, entry.position.z)
            .setRotation(entry.rotation)
            .setCcdEnabled(finger));
        this.kinematics.push(entry);
        return entry;
    }

    readPose(entry) {
        this.transform.multiplyMatrices(this.inverseRoot, entry.node.matrixWorld)
            .decompose(entry.position, entry.rotation, this.scale);
    }

    checkGripper(probe, { target = null, tolerance = graspContactTolerance } = {}) {
        const tcp = probe.getLink?.('tcp_link')?.threeObject;
        if (!this.fingerQueries.size || !tcp || !this.anchor) return null;
        this.root.updateWorldMatrix(true, false);
        this.inverseRoot.copy(this.root.matrixWorld).invert();
        probe.threeObject.updateWorldMatrix(true, true);
        const position = new Vector3();
        const rotation = new Quaternion();
        const scale = new Vector3();
        const transform = new Matrix4();
        transform.multiplyMatrices(this.inverseRoot, tcp.matrixWorld).decompose(position, rotation, scale);
        const axis = new Vector3(0, 1, 0).applyQuaternion(rotation);
        const normals = new Vector3();
        const contacts = new Map();
        const blockedContacts = [];
        for (const [index, name] of fingerLinks.entries()) {
            const finger = probe.getLink(name)?.threeObject;
            if (!finger) continue;
            transform.multiplyMatrices(this.inverseRoot, finger.matrixWorld).decompose(position, rotation, scale);
            for (const collider of this.fingerQueries.get(name) || []) {
                collider.setTranslation(position);
                collider.setRotation(rotation);
                for (const [color, piece] of this.pieces) {
                    const shape = piece.collider.shape;
                    const center = piece.body.translation();
                    const orientation = piece.body.rotation();
                    const sample = collider.contactShape(shape, center, orientation, fingerContactDistance);
                    if (!sample) continue;
                    const alignment = normals.copy(sample.normal2).dot(axis) * (index === 0 ? 1 : -1);
                    const penetrating = sample.distance < -maxFingerPenetration;
                    const gripping = !penetrating && alignment >= 0.5 && sample.distance <= tolerance;
                    if (penetrating) blockedContacts.push({ finger: name, color });
                    if (gripping) {
                        let sides = contacts.get(color);
                        if (!sides) contacts.set(color, sides = new Set());
                        sides.add(name);
                    }
                }
            }
        }
        const activeTarget = target ?? contacts.keys().next().value ?? null;
        const fingers = contacts.get(activeTarget) ?? new Set();
        return { blocked: blockedContacts.length > 0, blockedContacts, target: activeTarget, fingers };
    }

    armGrasp(enabled) {
        this.graspArmed = enabled;
        if (!enabled) {
            this.pinch = null;
            this.readyGrasp = null;
            this.graspSteps = 0;
        }
    }

    hasNearbyFreeWorkpiece(clearance = approachClearance) {
        const halfExtents = { x: 0, y: 0, z: 0 };
        for (const piece of this.pieces.values()) {
            if (piece === this.held) continue;
            const center = piece.body.translation();
            const rotation = piece.body.rotation();
            halfExtents.x = halfExtents.y = halfExtents.z = piece.radius + clearance;
            let nearby = false;
            this.world.collidersWithAabbIntersectingAabb(center, halfExtents, collider => {
                if (!this.robotColliders.has(collider.handle)) return true;
                nearby = Boolean(collider.contactShape(piece.collider.shape, center, rotation, clearance));
                return !nearby;
            });
            if (nearby) return true;
        }
        return false;
    }

    wakeWorkpieces() {
        for (const { body, radius } of this.pieces.values()) {
            if (body === this.held?.body) continue;
            const center = body.translation();
            const nearMovingLink = this.kinematics.some(entry => {
                if (!entry.radius || !entry.moving) return false;
                const { x, y, z } = entry.interpolated;
                const reach = entry.radius + radius + 0.006;
                return (x - center.x) ** 2 + (y - center.y) ** 2 + (z - center.z) ** 2 <= reach ** 2;
            });
            // Rapier needs active material bodies to refresh a contact with a moving kinematic collider.
            if (nearMovingLink) body.wakeUp();
        }
    }

    sampleSolverContacts() {
        const axis = this.graspArmed && this.anchor && new Vector3(0, 1, 0).applyQuaternion(this.anchor.rotation());
        const alignedAxis = axis && axis.clone().transformDirection(this.root.matrixWorld);
        let pinch = null;
        if (axis && !this.held) for (const [color, piece] of this.pieces) {
            const fingers = new Map();
            this.world.contactPairsWith(piece.collider, other => {
                const entry = this.robotColliders.get(other.handle);
                const name = entry?.node.name;
                const finger = fingerLinks.indexOf(name);
                if (finger < 0) return;
                this.world.contactPair(other, piece.collider, (manifold, flipped) => {
                    const normal = new Vector3().copy(manifold.normal()).multiplyScalar(flipped ? -1 : 1);
                    if (normal.dot(axis) * (finger === 0 ? -1 : 1) < 0.5) return;
                    const solverCount = manifold.numSolverContacts();
                    const count = solverCount || manifold.numContacts();
                    for (let i = 0; i < count; i++) {
                        const distance = solverCount ? manifold.solverContactDist(i) : manifold.contactDist(i);
                        if (distance > manifoldContactTolerance || distance < -maxFingerPenetration ||
                            distance >= (fingers.get(name)?.distance ?? Infinity)) continue;
                        const local = solverCount ? null : flipped ? manifold.localContactPoint2(i) : manifold.localContactPoint1(i);
                        const point = solverCount ? manifold.solverContactPoint(i)
                            : local && new Vector3().copy(local).applyQuaternion(other.rotation()).add(other.translation());
                        if (!point) continue;
                        const speed = new Vector3().copy(entry.body.velocityAtPoint(point))
                            .sub(piece.body.velocityAtPoint(point)).length();
                        if (speed <= maxGraspRelativeSpeed) {
                            fingers.set(name, { distance, point: new Vector3().copy(point).applyMatrix4(this.root.matrixWorld) });
                        }
                    }
                });
            });
            if (fingers.size !== 2) continue;
            const [left, right] = fingerLinks.map(name => fingers.get(name).point);
            const width = Math.abs(left.clone().sub(right).dot(alignedAxis));
            const center = left.clone().lerp(right, 0.5);
            const offset = new Vector3().copy(piece.body.translation()).applyMatrix4(this.root.matrixWorld).sub(center);
            if (width > 0.005 && width < 0.085 && Math.abs(offset.dot(alignedAxis)) <= graspCenterTolerance) pinch ??= color;
        }
        this.graspSteps = pinch ? (pinch === this.pinch ? this.graspSteps + 1 : 1) : 0;
        this.pinch = pinch;
        if (this.graspSteps >= graspContactSteps) this.readyGrasp = pinch;
    }

    attach(piece) {
        if (!this.anchor) return false;
        const inverse = new Quaternion().copy(this.anchor.rotation()).invert();
        const offset = new Vector3().copy(piece.body.translation()).sub(this.anchor.translation())
            .applyQuaternion(inverse);
        const rotation = inverse.multiply(new Quaternion().copy(piece.body.rotation()));
        this.graspOffset = new Matrix4().compose(offset, rotation, new Vector3(1, 1, 1));
        this.held = piece;
        piece.collider.setCollisionGroups(heldMaterial);
        this.grasp = this.world.createImpulseJoint(
            this.rapier.JointData.fixed(offset, rotation, zero, identity), this.anchor, piece.body, true);
        this.armGrasp(false);
        return true;
    }

    release() {
        if (!this.grasp) return;
        this.world.removeImpulseJoint(this.grasp, true);
        this.held.collider.setCollisionGroups(freeMaterial);
        this.held.body.wakeUp();
        this.grasp = null;
        this.held = null;
        this.graspOffset = null;
    }

    reset() {
        this.release();
        for (const piece of this.pieces.values()) {
            piece.body.setTranslation(piece.home, true);
            piece.body.setRotation(identity, true);
            piece.body.setLinvel(zero, true);
            piece.body.setAngvel(zero, true);
            piece.body.resetForces(true);
            piece.body.resetTorques(true);
        }
        this.syncMeshes(true);
    }

    update(timestamp, model, tcp) {
        this.root.updateWorldMatrix(true, false);
        this.inverseRoot.copy(this.root.matrixWorld).invert();
        if (this.model !== model) this.bindModel(model, tcp);
        this.elapsed = Math.min(maxSteps * stepSize,
            this.elapsed + Math.max(0, timestamp - (this.lastTimestamp ?? timestamp)) / 1000);
        this.lastTimestamp = timestamp;
        const steps = Math.floor((this.elapsed + 1e-8) / stepSize);
        if (!steps) return false;
        this.elapsed = Math.max(0, this.elapsed - steps * stepSize);
        model?.threeObject.updateWorldMatrix(true, true);
        for (const entry of this.kinematics) {
            this.readPose(entry);
            entry.start.copy(entry.body.translation());
            entry.startRotation.copy(entry.body.rotation()).normalize();
            entry.moving = entry.position.distanceToSquared(entry.start) > 1e-12 ||
                1 - Math.abs(entry.rotation.dot(entry.startRotation)) > 1e-9;
        }
        for (let step = 1; step <= steps; step++) {
            const fraction = step / steps;
            for (const entry of this.kinematics) {
                entry.body.setNextKinematicTranslation(entry.interpolated.lerpVectors(entry.start, entry.position, fraction));
                entry.body.setNextKinematicRotation(entry.interpolatedRotation.slerpQuaternions(
                    entry.startRotation, entry.rotation, fraction));
            }
            this.wakeWorkpieces();
            this.world.step();
            if (this.graspArmed && !this.held) {
                this.sampleSolverContacts();
                if (this.readyGrasp && this.onGrasp) this.onGrasp(this.readyGrasp);
            }
        }
        return this.syncMeshes();
    }

    syncMeshes(force = false) {
        let changed = false;
        for (const { body, mesh } of this.pieces.values()) {
            const position = body.translation();
            const rotation = body.rotation();
            // Compare against the last displayed pose so slow movement can accumulate.
            const displayed = mesh.quaternion;
            const dot = displayed.x * rotation.x + displayed.y * rotation.y +
                displayed.z * rotation.z + displayed.w * rotation.w;
            const sign = dot < 0 ? -1 : 1;
            const rotationDeltaSq = (displayed.x - sign * rotation.x) ** 2 +
                (displayed.y - sign * rotation.y) ** 2 + (displayed.z - sign * rotation.z) ** 2 +
                (displayed.w - sign * rotation.w) ** 2;
            if (!force && mesh.position.distanceToSquared(position) <= displayPositionToleranceSq &&
                rotationDeltaSq <= displayRotationToleranceSq) continue;
            mesh.position.copy(position);
            mesh.quaternion.copy(rotation);
            changed = true;
        }
        return changed;
    }
}
