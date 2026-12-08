import {
    Color, ConeGeometry, CylinderGeometry, Group, Mesh, MeshBasicMaterial, Plane,
    Raycaster, SphereGeometry, TorusGeometry, Vector2, Vector3,
} from 'three';

const axes = [
    [new Vector3(1, 0, 0), 0xff414a],
    [new Vector3(0, 1, 0), 0x46de65],
    [new Vector3(0, 0, 1), 0x4285ff],
];
const up = new Vector3(0, 1, 0);
const front = new Vector3(0, 0, 1);
const clickSlop = 4;

function orientJointRing(ring, axis) {
    const match = axes.reduce((closest, candidate) =>
        Math.abs(candidate[0].dot(axis)) > Math.abs(closest[0].dot(axis)) ? candidate : closest);
    const [, color] = match;
    ring.userData.axis.copy(axis);
    ring.userData.color = color;
    ring.userData.frameAxis = 'XYZ'[axes.indexOf(match)];
    ring.material.color.setHex(color);
    ring.quaternion.setFromUnitVectors(front, axis);
}

export function createJointRotationRing(radius, axis) {
    const ring = new Mesh(new TorusGeometry(radius, radius * (0.032 / 0.70), 10, 64, Math.PI * 1.85),
        new MeshBasicMaterial({ depthTest: false, depthWrite: false, transparent: true }));
    ring.userData = { axis: new Vector3(), operation: 'rotate', coordinateHandle: true };
    ring.renderOrder = 12;
    orientJointRing(ring, axis);
    return ring;
}

export class TcpGizmo {
    constructor(scene, camera, controls, canvas, onTarget, onFinish, redraw) {
        Object.assign(this, { camera, controls, canvas, onTarget, onFinish, redraw });
        this.root = new Group();
        this.root.name = 'TCP Transform Gizmo';
        this.root.visible = false;
        scene.add(this.root);
        this.handles = [];
        for (const [axis, color] of axes) {
            const shaft = this.addHandle(new CylinderGeometry(0.028, 0.028, 0.62, 12), axis, color, 'translate');
            shaft.quaternion.setFromUnitVectors(up, axis);
            shaft.position.copy(axis).multiplyScalar(0.60);
            const tip = this.addHandle(new ConeGeometry(0.084, 0.24, 16), axis, color, 'translate');
            tip.quaternion.copy(shaft.quaternion);
            tip.position.copy(axis).multiplyScalar(1.02);
            const ring = this.addHandle(new TorusGeometry(0.70, 0.025, 10, 64), axis, color, 'rotate');
            ring.quaternion.setFromUnitVectors(front, axis);
        }
        this.center = this.addHandle(new SphereGeometry(0.105, 16, 12), null, 0x65f3ff, 'free');
        this.center.renderOrder = 14;
        this.jointRing = createJointRotationRing(0.70, front);
        this.root.add(this.jointRing);
        this.handles.push(this.jointRing);
        this.jointRing.visible = false;
        this.raycaster = new Raycaster();
        this.pointer = new Vector2();
        canvas.addEventListener('pointerdown', this.begin, true);
        canvas.addEventListener('pointermove', this.move, true);
        canvas.addEventListener('pointerup', this.end, true);
        canvas.addEventListener('pointercancel', this.end, true);
        canvas.addEventListener('lostpointercapture', this.end, true);
        window.addEventListener('blur', () => this.finish());
    }

    addHandle(geometry, axis, color, operation) {
        const mesh = new Mesh(geometry, new MeshBasicMaterial({ color, depthTest: false, depthWrite: false }));
        mesh.renderOrder = operation === 'rotate' ? 12 : 13;
        mesh.userData = { axis, color, operation };
        this.root.add(mesh);
        this.handles.push(mesh);
        return mesh;
    }

    update(tcp, reference, enabled, jointAxis = null, targetPose = null) {
        const singleJoint = Boolean(jointAxis);
        if (tcp && (singleJoint !== this.singleJoint ||
            (jointAxis && !this.jointRing.userData.axis.equals(jointAxis)))) {
            this.singleJoint = singleJoint;
            for (const handle of this.handles) handle.visible = singleJoint === (handle === this.jointRing);
            if (jointAxis) {
                orientJointRing(this.jointRing, jointAxis);
                this.jointRing.updateMatrixWorld(true);
            }
            this.redraw();
        }
        if (!enabled) this.finish();
        if (this.root.visible !== Boolean(tcp)) {
            this.root.visible = Boolean(tcp);
            this.redraw();
        }
        this.enabled = enabled;
        if (!tcp) return;
        const position = targetPose?.target ?? tcp.getWorldPosition(new Vector3());
        const orientation = (reference === tcp && targetPose?.orientation) ||
            reference.getWorldQuaternion(this.root.quaternion.clone());
        const depth = -position.clone().applyMatrix4(this.camera.matrixWorldInverse).z;
        const span = 2 * Math.max(depth, this.camera.near) * Math.tan(this.camera.getEffectiveFOV() * Math.PI / 360);
        const scale = span * 76 / Math.max(1, this.canvas.clientHeight);
        if (position.distanceToSquared(this.root.position) < 1e-16 &&
            Math.abs(orientation.dot(this.root.quaternion)) > 1 - 1e-12 &&
            Math.abs(scale - this.root.scale.x) < 1e-8) return;
        this.root.position.copy(position);
        this.root.quaternion.copy(orientation);
        this.root.scale.setScalar(scale);
        this.root.updateMatrixWorld(true);
        this.redraw();
    }

    ray(event, camera = this.camera, rect = this.canvas.getBoundingClientRect()) {
        this.pointer.set(2 * (event.clientX - rect.left) / rect.width - 1,
            1 - 2 * (event.clientY - rect.top) / rect.height);
        this.raycaster.setFromCamera(this.pointer, camera);
        return this.raycaster.ray;
    }

    begin = (event) => {
        if (!this.enabled || !this.root.visible || this.drag || event.button !== 0 || this.canBegin?.() === false) return;
        const ray = this.ray(event);
        const hits = this.raycaster.intersectObjects(this.handles.filter(handle => handle.visible), false);
        const hit = hits.find(entry => entry.object === this.center) ?? hits[0];
        if (!hit) return;
        const { axis: localAxis, operation } = hit.object.userData;
        const origin = this.root.position.clone();
        const rect = this.canvas.getBoundingClientRect();
        const grab = operation === 'free' ? this.grabCenter(ray, origin) : this.grabAxis(ray, hit, origin, rect);
        if (!grab) return;
        this.drag = {
            ...grab, id: event.pointerId, operation, origin, rect,
            x: event.clientX, y: event.clientY, amount: 0, scale: this.root.scale.x,
            controlsEnabled: this.controls.enabled,
            camera: this.camera.clone(),
        };
        this.controls.enabled = false;
        this.canvas.setPointerCapture(event.pointerId);
        for (const handle of this.handles) {
            if (handle.userData.axis === localAxis && handle.userData.operation === operation) {
                handle.material.color.lerp(new Color(0xffffff), 0.48);
            }
        }
        this.onTarget(this.drag);
        this.redraw();
        event.stopImmediatePropagation();
        event.preventDefault();
    };

    grabCenter(ray, origin) {
        const plane = new Plane().setFromNormalAndCoplanarPoint(this.camera.getWorldDirection(new Vector3()), origin);
        const centerGrab = ray.intersectPlane(plane, new Vector3());
        if (centerGrab) return { plane, centerGrab, displacement: new Vector3(), canMove: true };
    }

    grabAxis(ray, hit, origin, rect) {
        const { axis: localAxis, operation } = hit.object.userData;
        const axis = localAxis.clone().applyQuaternion(this.root.quaternion);
        const rotating = operation === 'rotate';
        const plane = new Plane().setFromNormalAndCoplanarPoint(axis, origin);
        const axisPlane = !rotating && new Plane().setFromNormalAndCoplanarPoint(
            this.camera.getWorldDirection(new Vector3()).projectOnPlane(axis).normalize(), origin);
        const axisGrab = axisPlane && Math.abs(ray.direction.dot(axisPlane.normal)) >= 0.18
            ? ray.intersectPlane(axisPlane, new Vector3()) : null;
        const useScreen = rotating && Math.abs(ray.direction.dot(axis)) < 0.18;
        let radial = hit.point.clone().sub(origin).projectOnPlane(axis).normalize();
        if (rotating && !useScreen) {
            const point = ray.intersectPlane(plane, new Vector3());
            if (!point || point.distanceToSquared(origin) < 1e-10) return;
            radial = point.sub(origin).normalize();
        }

        const radius = this.root.scale.x * 0.70;
        const tangent = new Vector3().crossVectors(axis, radial);
        const ringPoint = origin.clone().addScaledVector(radial, radius);
        const start = (rotating ? ringPoint : origin).clone().project(this.camera);
        const end = (rotating ? ringPoint.addScaledVector(tangent, radius)
            : origin.clone().addScaledVector(axis, this.root.scale.x)).project(this.camera);
        const screenTangent = new Vector2((end.x - start.x) * rect.width / 2, (start.y - end.y) * rect.height / 2);
        const canMove = !useScreen || !rotating || screenTangent.lengthSq() >= 4;
        if (!canMove && !this.onClick) return;
        if (!rotating && !axisGrab) {
            if (screenTangent.lengthSq() < 1) screenTangent.set(0, -1);
            screenTangent.setLength(Math.max(24, screenTangent.length()));
        }
        return { axis, plane, radial, useScreen, screenTangent, canMove, axisPlane, axisGrab };
    }

    move = (event) => {
        const drag = this.drag;
        if (!drag || drag.id !== event.pointerId) return;
        event.stopImmediatePropagation();
        if (this.onClick && !drag.moved) {
            if (Math.hypot(event.clientX - drag.x, event.clientY - drag.y) <= clickSlop) return;
            drag.moved = true;
        }
        if (!drag.canMove) return;
        if (drag.centerGrab) {
            const point = this.ray(event, drag.camera, drag.rect).intersectPlane(drag.plane, new Vector3());
            if (point) drag.displacement.copy(point).sub(drag.centerGrab);
        } else if (drag.axisGrab) {
            const point = this.ray(event, drag.camera, drag.rect).intersectPlane(drag.axisPlane, new Vector3());
            if (point) drag.amount = point.sub(drag.axisGrab).dot(drag.axis);
        } else if (drag.useScreen || drag.operation === 'translate') {
            const delta = new Vector2(event.clientX - drag.x, event.clientY - drag.y);
            drag.amount = delta.dot(drag.screenTangent) / drag.screenTangent.lengthSq();
            if (drag.operation === 'translate') drag.amount *= drag.scale;
        } else {
            const point = this.ray(event, drag.camera, drag.rect).intersectPlane(drag.plane, new Vector3());
            if (!point) return;
            const radial = point.sub(drag.origin);
            if (radial.lengthSq() < 1e-10) return;
            radial.normalize();
            drag.amount += Math.atan2(drag.axis.dot(new Vector3().crossVectors(drag.radial, radial)),
                drag.radial.dot(radial));
            drag.radial.copy(radial);
        }
    };

    end = (event) => {
        const drag = this.drag;
        if (drag?.id !== event.pointerId) return;
        event.stopImmediatePropagation();
        try {
            if (event.type === 'pointerup' && this.onClick) {
                if (!drag.moved && Math.hypot(event.clientX - drag.x, event.clientY - drag.y) <= clickSlop) {
                    if (drag.operation !== 'free') this.onClick(drag, event.shiftKey ? -1 : 1);
                } else {
                    this.move(event);
                    this.onRelease?.(drag);
                }
            }
        } finally {
            this.finish();
        }
    };

    finish() {
        const drag = this.drag;
        if (!drag) return;
        this.drag = null;
        this.controls.enabled = drag.controlsEnabled;
        if (this.canvas.hasPointerCapture(drag.id)) this.canvas.releasePointerCapture(drag.id);
        for (const handle of this.handles) handle.material.color.setHex(handle.userData.color);
        this.onFinish();
        this.redraw();
    }
}
