import { BoxGeometry, CylinderGeometry, Group, Matrix4, Mesh, MeshBasicMaterial,
    MeshStandardMaterial, Path, Quaternion, Shape, ShapeGeometry, Vector3 } from 'three';
import { MaterialPhysics } from './MaterialPhysics.js';

const deckSize = new Vector3(0.46, 0.018, 0.36);
export class MaterialScene {
    constructor(onReady) {
        this.onReady = onReady;
        this.root = new Group();
        this.root.name = 'Pick and place platform';
        this.root.visible = false;
        this.deck = new Mesh(new BoxGeometry(...deckSize), new MeshStandardMaterial({ color: 0x667485, roughness: 0.88, metalness: 0, envMapIntensity: 0.35 }));
        this.deck.name = 'Platform';
        this.deck.position.y = deckSize.y / 2;
        this.deck.castShadow = this.deck.receiveShadow = true;
        this.deck.raycast = () => {};
        this.root.add(this.deck);
        this.pieces = new Map();
        this.carried = null;

        const slot = new Shape();
        slot.moveTo(-0.052, -0.039);
        slot.lineTo(0.052, -0.039);
        slot.lineTo(0.052, 0.039);
        slot.lineTo(-0.052, 0.039);
        slot.closePath();
        const cutout = new Path();
        cutout.moveTo(-0.05, -0.037);
        cutout.lineTo(-0.05, 0.037);
        cutout.lineTo(0.05, 0.037);
        cutout.lineTo(0.05, -0.037);
        cutout.closePath();
        slot.holes.push(cutout);
        const outline = new ShapeGeometry(slot).rotateX(-Math.PI / 2);

        this.addPiece('red', 'Red cube', new BoxGeometry(0.05, 0.05, 0.05), 0xd82b2b, -0.11, 0.082, 0.095, outline);
        this.addPiece('yellow', 'Yellow cylinder', new CylinderGeometry(0.022, 0.022, 0.07, 32),
            0xedb614, -0.025, 0, 0, outline);
        this.addPiece('blue', 'Blue block', new BoxGeometry(0.09, 0.036, 0.044),
            0x147dc8, 0.040, -0.085, -0.095, outline);
    }

    addPiece(key, name, geometry, color, x, z, slotZ, outline) {
        geometry.computeBoundingBox();
        const half = geometry.boundingBox.getSize(new Vector3()).multiplyScalar(0.5);
        const mesh = new Mesh(geometry, new MeshStandardMaterial({ color, roughness: 0.58, metalness: 0, envMapIntensity: 0.45 }));
        mesh.name = name;
        mesh.position.set(x, deckSize.y + half.y, z);
        mesh.castShadow = mesh.receiveShadow = true;
        mesh.raycast = () => {};
        this.pieces.set(key, { mesh, half, home: mesh.position.clone(), obstacle: {
            geometry, name, pieceKey: key, matrixWorld: new Matrix4(),
        } });
        const frame = new Mesh(outline, new MeshBasicMaterial({ color, toneMapped: false }));
        frame.name = `${name} placement outline`;
        frame.position.set(0.152, deckSize.y + 0.0005, slotZ);
        frame.raycast = () => {};
        this.root.add(mesh, frame);
    }

    getWorkpieceObstacles(includeCarried = false) {
        this.root.updateWorldMatrix(true, false);
        const position = new Vector3();
        const rotation = new Quaternion();
        const size = new Vector3(1, 1, 1);
        const obstacles = [];
        for (const { mesh, body, obstacle } of this.pieces.values()) {
            if (!includeCarried && mesh === this.carried?.mesh) continue;
            if (body) {
                obstacle.matrixWorld.compose(position.copy(body.translation()), rotation.copy(body.rotation()), size)
                    .premultiply(this.root.matrixWorld);
            } else {
                mesh.updateWorldMatrix(true, false);
                obstacle.matrixWorld.copy(mesh.matrixWorld);
            }
            obstacles.push(obstacle);
        }
        return obstacles;
    }

    checkGripper(probe, options) {
        if (!probe || !this.root.visible || this.carried) return null;
        return this.physics?.checkGripper(probe, options);
    }

    /** Represent the held workpiece at the pose of a detached robot probe. */
    getCarriedProbeBodies(model) {
        const offset = this.physics?.graspOffset;
        const tcp = model?.getLink?.('tcp_link')?.threeObject;
        if (!this.carried || !offset || !tcp) return [];
        tcp.updateWorldMatrix(true, false);
        return [{
            name: this.carried.mesh.name || 'Held workpiece',
            geometry: this.carried.mesh.geometry,
            matrix: tcp.matrixWorld.clone().multiply(offset),
        }];
    }

    attach(color, opening) {
        const piece = this.pieces.get(color);
        if (!this.root.visible || this.carried || !piece || !this.physics?.attach(piece)) {
            return false;
        }
        this.carried = { ...piece, opening };
        return true;
    }

    beginClosing(getOpening) {
        this.getClosingOpening = getOpening;
        this.physics?.armGrasp(true);
    }

    endClosing() {
        this.getClosingOpening = null;
        this.physics?.armGrasp(false);
    }

    needsAnimationFrame() {
        if (!this.root.visible || !this.physics) return false;
        return this.physics.graspArmed || [...this.pieces.values()].some(({ body }) => !body.isSleeping());
    }

    update(timestamp, model, tcp) {
        if (!this.root.visible) return false;
        if (!this.loading) {
            this.loading = import('@dimforge/rapier3d-compat').then(async ({ default: rapier }) => {
                await rapier.init();
                this.physics = new MaterialPhysics(rapier, this.root, deckSize, this.pieces);
                this.physics.onGrasp = color => {
                    if (this.getClosingOpening && this.attach(color, this.getClosingOpening())) {
                        this.endClosing();
                    }
                };
                this.onReady?.();
            }).catch(error => console.error('Could not initialize material physics', error));
        }
        if (this.physics) {
            if (this.physics.model !== model) {
                this.release();
                this.endClosing();
            }
        }
        return this.physics?.update(timestamp, model, tcp) ?? false;
    }

    release() {
        if (!this.carried) return false;
        this.physics.release();
        this.carried = null;
        return true;
    }

    reset() {
        this.endClosing();
        this.release();
        this.physics?.reset();
    }
}
