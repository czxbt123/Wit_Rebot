import { Box3, BufferGeometry, DoubleSide, Matrix4, Plane, Ray, Triangle, Vector3 } from 'three';
import { MeshBVH } from 'three-mesh-bvh';

const trees = new WeakMap();
const convexPlanes = new WeakMap();
const boundsEpsilon = 1e-9;
const rayDirection = new Vector3(1, 0.37, 0.19).normalize();

// The scene obstacles are convex boxes and cylinders. Extract their actual
// faces once, including the sides of the cylinder rather than its box corners.
function getConvexPlanes(geometry) {
    if (convexPlanes.has(geometry)) return convexPlanes.get(geometry);
    if (!geometry.boundingBox) geometry.computeBoundingBox();
    const center = geometry.boundingBox.getCenter(new Vector3());
    const position = geometry.getAttribute('position');
    const index = geometry.index;
    const count = index?.count ?? position.count;
    const triangle = new Triangle();
    const planes = [];
    for (let i = 0; i < count; i += 3) {
        triangle.a.fromBufferAttribute(position, index ? index.getX(i) : i);
        triangle.b.fromBufferAttribute(position, index ? index.getX(i + 1) : i + 1);
        triangle.c.fromBufferAttribute(position, index ? index.getX(i + 2) : i + 2);
        const plane = new Plane().setFromCoplanarPoints(triangle.a, triangle.b, triangle.c);
        if (!plane.normal.lengthSq()) continue;
        if (plane.distanceToPoint(center) > 0) plane.negate();
        if (!planes.some(other => other.normal.dot(plane.normal) > 1 - 1e-8 &&
            Math.abs(other.constant - plane.constant) < 1e-7)) planes.push(plane);
    }
    convexPlanes.set(geometry, planes);
    return planes;
}

function triangleEntersSolid(triangle, transform, planes, clearance) {
    let polygon = [triangle.a.clone(), triangle.b.clone(), triangle.c.clone()];
    for (const point of polygon) point.applyMatrix4(transform);
    for (const plane of planes) {
        const distances = polygon.map(point => plane.distanceToPoint(point) + clearance);
        if (distances.every(distance => distance >= 0)) return false;
        if (distances.every(distance => distance < 0)) continue;
        const clipped = [];
        for (let i = 0, previous = polygon.length - 1; i < polygon.length; previous = i++) {
            const a = distances[previous], b = distances[i];
            if ((a < 0) !== (b < 0)) {
                clipped.push(polygon[previous].clone().lerp(polygon[i], a / (a - b)));
            }
            if (b < 0) clipped.push(polygon[i]);
        }
        polygon = clipped;
    }
    return true;
}

function getTree(geometry) {
    if (!trees.has(geometry)) trees.set(geometry, new MeshBVH(geometry, { indirect: true }));
    return trees.get(geometry);
}

export async function prepareMeshTrees(geometries) {
    const { GenerateMeshBVHWorker } = await import('three-mesh-bvh/src/workers/GenerateMeshBVHWorker.js');
    const worker = new GenerateMeshBVHWorker();
    try {
        for (const geometry of geometries) {
            if (trees.has(geometry)) continue;
            const copy = new BufferGeometry();
            copy.setAttribute('position', geometry.attributes.position.clone());
            if (geometry.index) copy.setIndex(geometry.index.clone());
            for (const group of geometry.groups) copy.addGroup(group.start, group.count, group.materialIndex);
            const tree = await worker.generate(copy, { indirect: true });
            const data = MeshBVH.serialize(tree, { cloneBuffers: false });
            trees.set(geometry, MeshBVH.deserialize(data, geometry, { setIndex: false }));
            if (!geometry.boundingBox) geometry.boundingBox = tree.getBoundingBox(new Box3());
        }
    } finally {
        worker.dispose();
    }
}

function containsPoint(tree, point) {
    if (!tree.geometry.boundingBox.containsPoint(point)) return false;
    const hits = tree.raycast(new Ray(point, rayDirection), DoubleSide)
        .map(hit => hit.distance).sort((a, b) => a - b);
    return hits.filter((distance, i) => i === 0 || distance - hits[i - 1] > 1e-7).length % 2 === 1;
}

export function meshesIntersect(first, second) {
    const firstTree = getTree(first.geometry);
    const secondTree = getTree(second.geometry);
    const transform = new Matrix4().copy(first.matrixWorld).invert().multiply(second.matrixWorld);
    if (firstTree.bvhcast(secondTree, transform, {
        intersectsTriangles: (a, b) => a.intersectsTriangle(b, null, true),
    })) return true;
    const point = new Vector3().fromBufferAttribute(second.geometry.attributes.position, 0);
    if (containsPoint(firstTree, point.applyMatrix4(transform))) return true;
    point.fromBufferAttribute(first.geometry.attributes.position, 0).applyMatrix4(transform.invert());
    return containsPoint(secondTree, point);
}

export function meshPenetratesObstacle(geometry, matrix, obstacleGeometry, obstacleMatrix, clearance) {
    const planes = getConvexPlanes(obstacleGeometry);
    if (!planes.length) return false;
    const tree = getTree(geometry);
    const toObstacle = new Matrix4().copy(obstacleMatrix).invert().multiply(matrix);
    const toMesh = toObstacle.clone().invert();
    const localBounds = new Box3().copy(obstacleGeometry.boundingBox)
        .expandByScalar(Math.max(0, -clearance)).applyMatrix4(toMesh);
    // Evaluate each obstacle plane directly in the mesh's local coordinates.
    // Reject a BVH node only when its entire AABB lies outside a plane.
    const m = toObstacle.elements;
    const localPlanes = planes.map(({ normal: { x, y, z }, constant }) => ({
        x: x * m[0] + y * m[1] + z * m[2],
        y: x * m[4] + y * m[5] + z * m[6],
        z: x * m[8] + y * m[9] + z * m[10],
        constant: x * m[12] + y * m[13] + z * m[14] + constant + clearance,
    }));
    if (tree.shapecast({
        intersectsBounds: bounds => bounds.intersectsBox(localBounds) &&
            localPlanes.every(({ x, y, z, constant }) =>
                x * (x < 0 ? bounds.max.x : bounds.min.x) +
                y * (y < 0 ? bounds.max.y : bounds.min.y) +
                z * (z < 0 ? bounds.max.z : bounds.min.z) + constant <= boundsEpsilon),
        intersectsTriangle: triangle => triangleEntersSolid(triangle, toObstacle, planes, clearance),
    })) return true;

    // A closed collider can contain the whole obstacle without crossing its surface.
    const center = obstacleGeometry.boundingBox.getCenter(new Vector3()).applyMatrix4(toMesh);
    return containsPoint(tree, center);
}
