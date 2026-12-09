import { Matrix3, Quaternion, Vector3 } from 'three';

const rotaryStep = Math.PI / 180;
const linearStep = 0.001;
const positionTolerance = 0.00025;
export const frameTranslationStep = 0.004;
export const frameRotationStep = Math.PI / 90;

function getFrameJoints(model, frame) {
    const joints = [];
    for (let node = frame.parent; node; node = node.parent) {
        const joint = model.joints.get(node.name);
        if (joint?.threeObject === node && !node.mimicJoint &&
            ['revolute', 'continuous', 'prismatic'].includes(joint.type)) joints.push(joint);
    }
    return joints;
}

export function solveFrameTranslation(model, frame, axis, distance, setJoint, servoSeconds = 0) {
    const joints = getFrameJoints(model, frame);
    if (!joints.length) return { status: 'unreachable' };

    const position = frame.getWorldPosition(new Vector3());
    const origin = position.clone();
    const target = position.clone().addScaledVector(axis, distance);
    const error = new Vector3();
    const solution = new Vector3();
    const normal = new Matrix3();
    const columns = joints.map(() => new Vector3());
    const pivot = new Vector3();
    const offset = new Vector3();
    const displacement = new Vector3();
    const values = new Map();
    let bestStep = positionTolerance;
    let partialValues;
    for (let iteration = 0; iteration < 8; iteration++) {
        frame.getWorldPosition(position);
        error.subVectors(target, position);
        if (error.length() <= positionTolerance) return { status: 'ok', values };

        const damping = servoSeconds ? 0.035 ** 2 : 0.000025;
        let xx = damping, yy = xx, zz = xx, xy = 0, xz = 0, yz = 0;
        for (let index = 0; index < joints.length; index++) {
            const joint = joints[index];
            const node = joint.threeObject;
            const column = columns[index];
            if (node.axis) column.copy(node.axis);
            else column.fromArray(joint.axis.xyz);
            column.transformDirection(node.matrixWorld);
            if (joint.type !== 'prismatic') {
                node.getWorldPosition(pivot);
                column.cross(offset.subVectors(position, pivot));
            }
            const { x, y, z } = column;
            xx += x * x; yy += y * y; zz += z * z;
            xy += x * y; xz += x * z; yz += y * z;
        }
        solution.copy(error).applyMatrix3(normal.set(xx, xy, xz, xy, yy, yz, xz, yz, zz).invert());
        if (servoSeconds) solution.multiplyScalar(Math.min(0.65, 12 * servoSeconds));

        let changed = false;
        for (let index = 0; index < joints.length; index++) {
            const joint = joints[index];
            const prismatic = joint.type === 'prismatic';
            let maxStep = prismatic ? linearStep : rotaryStep;
            if (servoSeconds) {
                const speed = prismatic ? 0.05 : 2.8;
                const limit = joint.limits?.velocity;
                maxStep = servoSeconds * (limit > 0 ? Math.min(speed, limit) : speed);
            }
            const delta = Math.max(-maxStep, Math.min(maxStep, columns[index].dot(solution)));
            const min = joint.type === 'continuous' ? -Infinity : joint.limits?.lower ?? -Infinity;
            const max = joint.type === 'continuous' ? Infinity : joint.limits?.upper ?? Infinity;
            const next = Math.max(min, Math.min(max, joint.currentValue + delta));
            if (Math.abs(next - joint.currentValue) < 1e-7) continue;
            setJoint(joint, next);
            values.set(joint.name, next);
            changed = true;
        }
        if (!changed) break;
        if (servoSeconds) {
            const improved = frame.getWorldPosition(position).distanceTo(target) < Math.abs(distance) - 1e-7;
            return improved ? { status: 'ok', values } : { status: 'unreachable' };
        }
        if (frame.getWorldPosition(position).distanceTo(target) <= positionTolerance) {
            return { status: 'ok', values };
        }
        displacement.subVectors(position, origin);
        const along = displacement.dot(axis);
        const progress = along * Math.sign(distance);
        const sideways = displacement.addScaledVector(axis, -along).length();
        // At a limit or singular pose, retain a shorter candidate along the axis.
        if (progress > bestStep && progress <= Math.abs(distance) && sideways <= positionTolerance) {
            bestStep = progress;
            partialValues = new Map(values);
        }
    }
    return partialValues ? { status: 'ok', values: partialValues } : { status: 'unreachable' };
}

// Damping makes the normal matrix positive definite even near singular poses.
function solveDampedSystem(columns, error, damping) {
    const dot = (a, b) => a.reduce((sum, value, index) => sum + value * b[index], 0);
    const rows = columns.map((a, i) => [
        ...columns.map((b, j) => dot(a, b) + (i === j ? damping : 0)),
        dot(a, error),
    ]);
    const size = rows.length;
    for (let i = 0; i < size; i++) {
        const diagonal = rows[i][i];
        for (let column = i; column <= size; column++) rows[i][column] /= diagonal;
        for (let row = 0; row < size; row++) {
            if (row === i) continue;
            const factor = rows[row][i];
            for (let column = i; column <= size; column++) rows[row][column] -= factor * rows[i][column];
        }
    }
    return rows.map(row => row[size]);
}

export function solveFrameRotation(model, frame, axis, angle, setJoint) {
    const targetPosition = frame.getWorldPosition(new Vector3());
    const targetOrientation = new Quaternion().setFromAxisAngle(axis, angle)
        .multiply(frame.getWorldQuaternion(new Quaternion()));
    return solveFramePose(model, frame, targetPosition, targetOrientation, setJoint);
}

export const tcpJogPositionTolerance = 0.00005;
export const tcpJogAngleTolerance = 0.0005;

export function solveTcpJog(model, tcp, position, orientation, setJoint, maxJointTravel, exact = false) {
    return solveFramePose(model, tcp, position, orientation, setJoint, {
        linearTolerance: tcpJogPositionTolerance, angleTolerance: tcpJogAngleTolerance,
        maxIterations: exact ? 32 : 16, damping: 0.000004, limitJointTravel: true, maxJointTravel, exact,
    });
}

function solveFramePose(model, frame, targetPosition, targetOrientation, setJoint, {
    linearTolerance = positionTolerance, angleTolerance = 0.0015, maxIterations = 8,
    damping = 0.000025, limitJointTravel = false, maxJointTravel = rotaryStep, exact = false,
} = {}) {
    const joints = getFrameJoints(model, frame);
    if (!joints.length) return { status: 'unreachable' };
    if (exact && joints.every(joint => joint.type !== 'prismatic')) {
        let previous = frame.getWorldPosition(new Vector3());
        let reach = 0;
        for (const joint of joints) {
            const pivot = joint.threeObject.getWorldPosition(new Vector3());
            reach += previous.distanceTo(pivot);
            previous = pivot;
        }
        if (previous.distanceTo(targetPosition) > reach + linearTolerance) return { status: 'unreachable' };
    }
    let hitLimit = false;
    let hitTravel = false;
    const starts = limitJointTravel ? joints.map(joint => joint.currentValue) : null;

    const position = new Vector3();
    const orientation = new Quaternion();
    const orientationError = new Quaternion();
    const linear = new Vector3();
    const angular = new Vector3();
    const jointAxis = new Vector3();
    const pivot = new Vector3();
    const values = new Map();
    const angularWeight = 0.17;
    let exhausted = false;
    for (let iteration = 0; iteration <= maxIterations; iteration++) {
        frame.getWorldPosition(position);
        linear.subVectors(targetPosition, position);
        if (targetOrientation) {
            frame.getWorldQuaternion(orientation);
            orientationError.copy(targetOrientation).multiply(orientation.invert()).normalize();
            angular.set(orientationError.x, orientationError.y, orientationError.z);
            const sine = angular.length();
            if (sine > 1e-8) {
                const sign = orientationError.w < 0 ? -1 : 1;
                angular.multiplyScalar(sign * 2 * Math.atan2(sine, Math.abs(orientationError.w)) / sine);
            } else angular.set(0, 0, 0);
        }
        if (linear.length() <= linearTolerance && angular.length() <= angleTolerance) {
            return { status: 'ok', values };
        }
        if (iteration === maxIterations) {
            exhausted = true;
            break;
        }

        const error = [...linear.toArray(), ...angular.multiplyScalar(angularWeight).toArray()];
        const columns = joints.map((joint) => {
            const node = joint.threeObject;
            if (node.axis) jointAxis.copy(node.axis);
            else jointAxis.fromArray(joint.axis.xyz);
            jointAxis.transformDirection(node.matrixWorld);
            if (joint.type === 'prismatic') return [...jointAxis.toArray(), 0, 0, 0];
            node.getWorldPosition(pivot);
            linear.subVectors(position, pivot).crossVectors(jointAxis, linear);
            const rotation = targetOrientation ? jointAxis.multiplyScalar(angularWeight).toArray() : [0, 0, 0];
            return [...linear.toArray(), ...rotation];
        });
        const deltas = solveDampedSystem(columns, error, damping);
        let changed = false;
        joints.forEach((joint, index) => {
            const step = joint.type === 'prismatic' ? linearStep : rotaryStep;
            let min = joint.type === 'continuous' ? -Infinity : joint.limits?.lower ?? -Infinity;
            let max = joint.type === 'continuous' ? Infinity : joint.limits?.upper ?? Infinity;
            const desired = joint.currentValue + Math.max(-step, Math.min(step, deltas[index]));
            hitLimit ||= desired < min - 1e-7 || desired > max + 1e-7;
            if (starts) {
                const travel = joint.type === 'prismatic' ? step : maxJointTravel;
                min = Math.max(min, starts[index] - travel);
                max = Math.min(max, starts[index] + travel);
                hitTravel ||= desired < min - 1e-7 || desired > max + 1e-7;
            }
            const next = Math.max(min, Math.min(max, desired));
            if (!Number.isFinite(next) || Math.abs(next - joint.currentValue) < 1e-7) return;
            setJoint(joint, next);
            values.set(joint.name, next);
            changed = true;
        });
        if (!changed) break;
    }
    if (limitJointTravel && hitLimit) return { status: 'limit' };
    return { status: exact && (exhausted || hitTravel) ? 'notConverged' : 'unreachable' };
}
