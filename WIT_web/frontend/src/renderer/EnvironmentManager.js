/**
 * Environment Manager - Handles scene environment related functionality
 * Includes lighting, ground plane, coordinate system, etc.
 */
import * as THREE from 'three';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';

export class EnvironmentManager {
    constructor(scene) {
        this.scene = scene;
        this.lights = {};
        this.groundPlane = null;
        this.globalAxes = null;
        this.referenceGrid = null;
        this.envMap = null;
    }

    /**
     * Setup lighting system
     */
    setupLights() {
        const ambient = new THREE.AmbientLight(0xffffff, 0.08);
        this.lights.ambient = new THREE.HemisphereLight(0xe6efff, 0x68717c, 0.95);
        this.lights.directional = new THREE.DirectionalLight(0xfff1df, 2.25);
        this.lights.directional.position.set(1.45, 2.7, 1.2);
        this.lights.directional.castShadow = true;
        const shadow = this.lights.directional.shadow;
        shadow.camera.near = 0.3;
        shadow.camera.far = 7;
        shadow.normalBias = 0.00055;
        shadow.bias = -0.000045;
        shadow.autoUpdate = false;
        shadow.needsUpdate = true;
        this.scene.add(ambient, this.lights.ambient, this.lights.directional, this.lights.directional.target);
    }

    initializeEnvironmentMap(renderer) {
        if (this.envMap) return;
        const room = new RoomEnvironment();
        const generator = new THREE.PMREMGenerator(renderer);
        this.envTarget = generator.fromScene(room, 0.05);
        this.envMap = this.envTarget.texture;
        this.scene.environment = this.envMap;
        this.scene.environmentIntensity = 0.48;
        generator.dispose();
        room.dispose();
    }

    /**
     * Get environment map
     */
    getEnvironmentMap() {
        return this.envMap;
    }

    /**
     * Setup ground plane
     */
    setupGroundPlane() {
        const planeGeometry = new THREE.PlaneGeometry(40, 40);
        const planeMaterial = new THREE.MeshStandardMaterial({
            color: 0x182632, roughness: 0.95, metalness: 0, envMapIntensity: 0.24,
            side: THREE.FrontSide, polygonOffset: true, polygonOffsetFactor: 1, polygonOffsetUnits: 1,
        });
        this.groundPlane = new THREE.Mesh(planeGeometry, planeMaterial);
        this.groundPlane.rotation.x = -Math.PI / 2;
        this.groundPlane.position.y = 0;  // Fixed at Y = 0
        this.groundPlane.receiveShadow = true;
        this.groundPlane.castShadow = false;
        this.groundPlane.visible = true;
        this.groundPlane.scale.set(10, 10, 10);
        this.groundPlane.name = 'groundPlane';

        this.scene.add(this.groundPlane);

        // Create reference grid
        this.createReferenceGrid();
    }

    /**
     * Create reference grid
     */
    createReferenceGrid() {
        // Keep the workspace grid close to the useful operating envelope of the arm.
        // A very large grid makes the robot and pick platform disappear into a tiny dot
        // when the camera is zoomed out.
        const gridSize = 3.2;  // 3.2m x 3.2m
        const divisions = 20; // 20 divisions (0.16m per cell)

        this.referenceGrid = new THREE.GridHelper(gridSize, divisions, 0xa8b6c4, 0x8798aa);
        this.referenceGrid.name = 'referenceGrid';
        this.referenceGrid.position.y = 0; // Fixed at Y = 0, aligned with ground

        this.referenceGrid.material.opacity = 0.46;
        this.referenceGrid.material.transparent = true;

        // Disable depth write to avoid interference with ground
        this.referenceGrid.material.depthWrite = false;

        // Set higher render order to ensure grid lines display above ground
        this.referenceGrid.renderOrder = 1;

        this.scene.add(this.referenceGrid);
    }

    /**
     * Update grid color based on theme
     * @param {string} theme - 'light' or 'dark'
     */
    updateGridColorForTheme(theme) {
        if (!this.referenceGrid) return;
        const light = theme === 'light';
        const colors = this.referenceGrid.geometry.attributes.color;
        const center = new THREE.Color(light ? 0x6b8198 : 0xa8b6c4);
        const lines = new THREE.Color(light ? 0x91a4b7 : 0x8798aa);
        // GridHelper has four center-line vertices at the middle of the buffer.
        const centerStart = colors.count / 2 - 2;
        for (let i = 0; i < colors.count; i++) {
            const color = i >= centerStart && i < centerStart + 4 ? center : lines;
            colors.setXYZ(i, color.r, color.g, color.b);
        }
        colors.needsUpdate = true;
        this.referenceGrid.material.opacity = light ? 0.52 : 0.46;
    }

    /**
     * Update directional light shadow camera range
     */
    updateShadowCamera(bbox, workspaceOrigin = null) {
        const dirLight = this.lights.directional;
        if (!dirLight) return;

        const minmax = workspaceOrigin ? 1.12 : Math.max(0.35, bbox.getBoundingSphere(new THREE.Sphere()).radius * 1.25);

        const cam = dirLight.shadow.camera;
        cam.left = cam.bottom = -minmax;
        cam.right = cam.top = minmax;

        // Make directional light follow model center
        const center = workspaceOrigin
            ? new THREE.Vector3(workspaceOrigin.x - 0.18, workspaceOrigin.y + 0.18, workspaceOrigin.z)
            : bbox.getCenter(new THREE.Vector3());
        const offset = dirLight.position.clone().sub(dirLight.target.position);
        dirLight.target.position.copy(center);
        dirLight.position.copy(center).add(offset);

        cam.updateProjectionMatrix();
        dirLight.shadow.needsUpdate = true;
    }

    /**
     * Update ground position (move to model lowest point)
     */
    updateGroundPosition(minY) {
        if (this.groundPlane) {
            this.groundPlane.position.y = minY;
        }
        // Grid should also follow ground movement
        if (this.referenceGrid) {
            this.referenceGrid.position.y = minY;
        }
    }

    /**
     * Set ground visibility
     */
    setGroundVisible(visible) {
        if (this.groundPlane) {
            this.groundPlane.visible = visible;
        }
    }

    /**
     * Enable/disable shadows
     */
    setShadowEnabled(enabled, renderer) {
        renderer.shadowMap.enabled = enabled;
        if (enabled) renderer.shadowMap.needsUpdate = true;

        if (this.lights.directional) {
            this.lights.directional.castShadow = enabled;

            if (!enabled && this.lights.directional.shadow) {
                this.lights.directional.shadow.map?.dispose();
                this.lights.directional.shadow.map = null;
            }
        }
    }

    /**
     * Get directional light
     */
    getDirectionalLight() {
        return this.lights.directional;
    }
}
