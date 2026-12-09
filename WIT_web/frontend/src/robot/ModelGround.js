import { Box3 } from 'three';
import { meshPenetratesObstacle, meshesIntersect, prepareMeshTrees } from './MeshContact.js';

const baseHeights = new WeakMap();
const groundTolerance = 0.0005;
const grippingLinks = new Set(['link6', 'gripper_center', 'L_finger', 'R_finger']);

function lowestY(mesh) {
    const position = mesh.geometry.getAttribute('position');
    const m = mesh.matrixWorld.elements;
    let minimum = Infinity;
    for (let index = 0; index < position.count; index++) {
        const y = m[1] * position.getX(index) + m[5] * position.getY(index)
            + m[9] * position.getZ(index) + m[13];
        minimum = Math.min(minimum, y);
    }
    return minimum;
}

function baseLowestY(mesh) {
    const m = mesh.matrixWorld.elements;
    const yTransform = [m[1], m[5], m[9], m[13]];
    const cached = baseHeights.get(mesh.geometry);
    if (cached && yTransform.every((value, index) => value === cached.yTransform[index])) {
        return cached.height;
    }
    const height = lowestY(mesh);
    baseHeights.set(mesh.geometry, { height, yTransform });
    return height;
}

export function getModelGroundY(model) {
    const base = model.links?.get(model.rootLink)?.threeObject;
    if (!base) return null;

    base.updateWorldMatrix(true, true);
    let height = Infinity;
    for (const collider of base.children) {
        if (!collider.isURDFCollider) continue;
        collider.traverse((mesh) => {
            if (mesh.isMesh && mesh.geometry?.getAttribute('position')?.count) {
                height = Math.min(height, baseLowestY(mesh));
            }
        });
    }
    return Number.isFinite(height) ? height : base.matrixWorld.elements[13];
}

function penetrates(first, second) {
    return first.min.x < second.max.x - groundTolerance && first.max.x > second.min.x + groundTolerance &&
        first.min.y < second.max.y - groundTolerance && first.max.y > second.min.y + groundTolerance &&
        first.min.z < second.max.z - groundTolerance && first.max.z > second.min.z + groundTolerance;
}

export function collectCollisionBodies(model) {
    const bodies = [];
    model?.threeObject?.traverse((collider) => {
        if (!collider.isURDFCollider || !collider.parent?.name) return;
        collider.traverse((mesh) => {
            if (!mesh.isMesh || !mesh.geometry?.getAttribute('position')?.count) return;
            if (!mesh.geometry.boundingBox) mesh.geometry.computeBoundingBox();
            bodies.push({ link: collider.parent.name, mesh, bounds: new Box3() });
        });
    });
    return bodies;
}

export function prepareRobotCollisionMeshes(model) {
    const geometries = new Set(collectCollisionBodies(model).map(body => body.mesh.geometry));
    return prepareMeshTrees(geometries);
}

function geometryLowestY(geometry, matrix) {
    const position = geometry.getAttribute('position');
    const m = matrix.elements;
    let minimum = Infinity;
    for (let index = 0; index < position.count; index++) {
        const y = m[1] * position.getX(index) + m[5] * position.getY(index)
            + m[9] * position.getZ(index) + m[13];
        minimum = Math.min(minimum, y);
    }
    return minimum;
}

function bodyContacts(body, groundY, obstacleBounds) {
    const contacts = [];
    if (!body.geometry.boundingBox) body.geometry.computeBoundingBox();
    const bounds = new Box3().copy(body.geometry.boundingBox).applyMatrix4(body.matrix);
    if (Number.isFinite(groundY) && bounds.min.y < groundY - groundTolerance &&
        geometryLowestY(body.geometry, body.matrix) < groundY - groundTolerance) {
        contacts.push(`${body.name} ↔ {ground}`);
    }
    for (const obstacle of obstacleBounds) {
        if (!penetrates(bounds, obstacle.bounds)) continue;
        if (meshPenetratesObstacle(
            body.geometry, body.matrix, obstacle.object.geometry, obstacle.matrix, groundTolerance,
        )) contacts.push(`${body.name} ↔ ${obstacle.name}`);
    }
    return contacts;
}

/** Check a detached robot probe against the floor and scene obstacles. */
export function createEnvironmentCollisionChecker(model, getEnvironment, getAttachedBodies = null, { selfCollision = false } = {}) {
    if (!model?.threeObject) return () => [];
    const bodies = collectCollisionBodies(model);
    const pairs = [];
    if (selfCollision) {
        // The finger slides and their mounting parts contact by design.
        const panthera = model.threeObject.robotName === 'panthera_ht_ros_description';
        const joints = [...(model.joints?.values() || [])];
        const adjacent = new Set(joints.map(joint => [joint.parent, joint.child].sort().join('/')));
        const fixedParents = new Map(joints.filter(joint => joint.type === 'fixed')
            .map(joint => [joint.child, joint.parent]));
        const rigidRoot = link => {
            while (fixedParents.has(link)) link = fixedParents.get(link);
            return link;
        };
        const rigidRoots = new Map(bodies.map(body => [body.link, rigidRoot(body.link)]));
        for (const [index, first] of bodies.entries()) {
            for (const second of bodies.slice(index + 1)) {
                if (rigidRoots.get(first.link) === rigidRoots.get(second.link) || adjacent.has([first.link, second.link].sort().join('/')) ||
                    (panthera && grippingLinks.has(first.link) && grippingLinks.has(second.link))) continue;
                pairs.push([first, second]);
            }
        }
    }

    return () => {
        model.threeObject.updateWorldMatrix(true, true);
        const { groundY, obstacles = [] } = getEnvironment?.() || {};
        const obstacleBounds = obstacles.filter(object => object.geometry && object.visible !== false).map(object => {
            object.updateWorldMatrix?.(true, false);
            if (!object.geometry.boundingBox) object.geometry.computeBoundingBox();
            const bounds = new Box3().copy(object.geometry.boundingBox).applyMatrix4(object.matrixWorld);
            return {
                object,
                name: object.userData?.motionObstacleName || object.name || 'Obstacle',
                bounds,
                matrix: object.matrixWorld,
            };
        });
        const contacts = new Set();
        for (const body of bodies) {
            body.bounds.copy(body.mesh.geometry.boundingBox).applyMatrix4(body.mesh.matrixWorld);
            if (body.link !== model.rootLink && Number.isFinite(groundY) &&
                body.bounds.min.y < groundY - groundTolerance && lowestY(body.mesh) < groundY - groundTolerance) {
                contacts.add(`${body.link} ↔ {ground}`);
            }
            for (const obstacle of obstacleBounds) {
                if (!penetrates(body.bounds, obstacle.bounds)) continue;
                if (meshPenetratesObstacle(
                    body.mesh.geometry, body.mesh.matrixWorld, obstacle.object.geometry, obstacle.matrix, groundTolerance,
                )) {
                    contacts.add(`${body.link} ↔ ${obstacle.name}`);
                }
            }
        }
        for (const [first, second] of pairs) {
            if (penetrates(first.bounds, second.bounds) && meshesIntersect(first.mesh, second.mesh)) {
                contacts.add(`${first.link} ↔ ${second.link}`);
            }
        }
        for (const body of getAttachedBodies?.() || []) {
            for (const contact of bodyContacts(body, groundY, obstacleBounds)) contacts.add(contact);
            const bounds = new Box3().copy(body.geometry.boundingBox).applyMatrix4(body.matrix);
            for (const robotBody of bodies) {
                if (!penetrates(robotBody.bounds, bounds)) continue;
                if (meshPenetratesObstacle(robotBody.mesh.geometry, robotBody.mesh.matrixWorld,
                    body.geometry, body.matrix, groundTolerance)) {
                    contacts.add(`${robotBody.link} ↔ ${body.name}`);
                }
            }
        }
        return [...contacts];
    };
}
