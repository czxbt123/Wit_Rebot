import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { PointerJointDragControls } from '../utils/JointDragControls.js';
import { ModelLoaderFactory } from '../loaders/ModelLoaderFactory.js';
import { getModelGroundY } from '../robot/ModelGround.js';
import { EnvironmentManager } from './EnvironmentManager.js';
import { applyFixedRenderConfig, fixedRenderConfig } from './RenderQuality.js';
import { MaterialScene } from './MaterialScene.js';
import { VisualizationManager } from './VisualizationManager.js';
import { InertialVisualization } from './InertialVisualization.js';
import { ConstraintManager } from './ConstraintManager.js';
import { CoordinateAxesManager } from './CoordinateAxesManager.js';
import { HighlightManager } from './HighlightManager.js';
import { MeasurementManager } from './MeasurementManager.js';

/**
 * SceneManager - Core scene management and coordination
 * Delegates specialized tasks to dedicated managers
 */
export class SceneManager {
    constructor(canvas) {
        this.canvas = canvas;
        this.scene = new THREE.Scene();

        // On-demand rendering flags
        this._dirty = false;
        this._renderingPaused = false;

        // Event system
        this._eventListeners = {};

        // Camera
        const width = canvas.clientWidth;
        const height = canvas.clientHeight;
        this.camera = new THREE.PerspectiveCamera(75, width / height, 0.1, 1000);
        this.camera.position.set(2, 2, 2);
        this.camera.lookAt(0, 0, 0);

        // Renderer
        this.renderer = new THREE.WebGLRenderer({
            canvas: canvas,
            antialias: true,
        });
        this.renderer.setSize(width, height);
        this.setupWebGLContextHandlers();

        // Enable shadows
        this.renderer.shadowMap.enabled = true;

        // Controls
        this.controls = new OrbitControls(this.camera, canvas);
        this.controls.enableDamping = false;
        this.controls.enablePan = true;
        this.controls.panSpeed = 1.0;
        this.controls.enableZoom = true;
        this.controls.enableRotate = true;
        this.controls.screenSpacePanning = true;
        this.controls.target.set(0, 0, 0);

        // Mark as needing render on controls change
        this.controls.addEventListener('change', () => {
            this.camera.updateMatrixWorld();
            this.redraw();
        });

        // Set mouse buttons
        if (this.controls.mouseButtons) {
            this.controls.mouseButtons.LEFT = THREE.MOUSE.ROTATE;
            this.controls.mouseButtons.MIDDLE = THREE.MOUSE.DOLLY;
            this.controls.mouseButtons.RIGHT = THREE.MOUSE.PAN;
        }

        // Set default background color
        this.updateBackgroundColor();

        // Listen for theme changes
        this.setupThemeListener();

        // Environment manager
        this.environmentManager = new EnvironmentManager(this.scene);
        this.environmentManager.setupLights();
        this.environmentManager.setupGroundPlane();
        this.materialScene = new MaterialScene(() => this.redraw());
        this.scene.add(this.materialScene.root);

        // Initialize environment map with renderer for reflections
        this.environmentManager.initializeEnvironmentMap(this.renderer);

        // Keep references to ground and lights (compatibility)
        this.groundPlane = this.environmentManager.groundPlane;
        this.referenceGrid = this.environmentManager.referenceGrid;
        this.directionalLight = this.environmentManager.getDirectionalLight();
        this.ambientLight = this.environmentManager.lights.ambient;
        this.shadowPose = new Map();
        this._interactiveDrag = false;
        this._shadowDirty = true;
        this._lastDragShadowUpdate = -Infinity;
        applyFixedRenderConfig(this.renderer, this.directionalLight);

        // Initialize specialized managers
        this.visualizationManager = new VisualizationManager(this);
        this.inertialVisualization = new InertialVisualization(this);
        this.constraintManager = new ConstraintManager(this);
        this.axesManager = new CoordinateAxesManager(this);
        this.highlightManager = new HighlightManager(this);
        this.measurementManager = new MeasurementManager(this);

        // Current model
        this.currentModel = null;
        this.partPreview = null;
        this.fileSelectedLink = null;
        this.ignoreLimits = false;

        // Drag controls
        this.dragControls = null;

        // Window resize - use ResizeObserver to listen for canvas container size changes
        this.setupResizeObserver();

        // The application renders after applying motion in its animation frame.
        this.redraw();
    }

    setupWebGLContextHandlers() {
        const canvas = this.renderer.domElement;
        canvas.addEventListener('webglcontextlost', (event) => {
            event.preventDefault();
            console.warn('[SceneManager] WebGL context lost');
            this._dirty = false;
        });

        canvas.addEventListener('webglcontextrestored', () => {
            console.warn('[SceneManager] WebGL context restored');
            this._shadowDirty = true;
            this.redraw();
            this.render();
        });
    }

    /**
     * Mark scene as needing re-render (on-demand rendering)
     */
    redraw() {
        this._dirty = true;
        this.onRedraw?.();
    }

    pauseRendering() {
        this._renderingPaused = true;
    }

    resumeRendering() {
        this._renderingPaused = false;
        this.redraw();
    }

    needsAnimationFrame() {
        return !this._renderingPaused && (this._dirty ||
            (this.renderer.shadowMap.enabled && this._shadowDirty) ||
            this.controls.autoRotate || this.controls.enableDamping ||
            this.materialScene.needsAnimationFrame());
    }

    render(onlyIfDirty = false) {
        // If rendering is paused, don't render
        const shadows = this.renderer.shadowMap;
        const now = performance.now();
        const canRefreshShadow = !this._interactiveDrag ||
            now - this._lastDragShadowUpdate >= fixedRenderConfig.shadowDragIntervalMs;
        const pendingShadow = shadows.enabled && this._shadowDirty && canRefreshShadow;
        if (this._renderingPaused || (onlyIfDirty && !this._dirty && !pendingShadow)) {
            return;
        }
        // Render immediately (for scenes requiring immediate update)
        try {
            this.updateShadowPose();
            if (shadows.enabled && (this.directionalLight.shadow.needsUpdate ||
                (this._shadowDirty && canRefreshShadow))) {
                this.directionalLight.shadow.needsUpdate = true;
                shadows.needsUpdate = true;
            }
            const shadowWillUpdate = shadows.enabled && shadows.needsUpdate;
            this.renderer.render(this.scene, this.camera);
            if (shadowWillUpdate) {
                this._shadowDirty = false;
                this._lastDragShadowUpdate = now;
            }
            this._dirty = false;
            return true;
        } catch (error) {
            console.error('[SceneManager] Render failed:', error);
            this._dirty = false;
            this._shadowDirty = false;
            return false;
        }
    }

    beginInteractiveDrag() {
        this._interactiveDrag = true;
        this._lastDragShadowUpdate = performance.now();
    }

    endInteractiveDrag() {
        this._interactiveDrag = false;
        this.redraw();
    }

    updateShadowPose() {
        if (!this.renderer.shadowMap.enabled) return;
        const model = this.currentModel;
        if (model !== this.shadowModel) {
            this.shadowPose.clear();
            this.shadowModel = model;
            this._shadowDirty = true;
        }
        const previewing = Boolean(this.partPreview);
        if (previewing !== this.shadowPreviewing) {
            this.shadowPreviewing = previewing;
            this._shadowDirty = true;
        }
        for (const joint of model?.joints?.values() || []) {
            if (!Number.isFinite(joint.currentValue) || this.shadowPose.get(joint) === joint.currentValue) continue;
            this.shadowPose.set(joint, joint.currentValue);
            this._shadowDirty = true;
        }
        for (const mesh of this.visualizationManager.visualMeshes) {
            if (this.shadowPose.get(mesh) === mesh.visible) continue;
            this.shadowPose.set(mesh, mesh.visible);
            this._shadowDirty = true;
        }
    }

    // ==================== Model Management ====================

    addModel(model) {
        // Clear previous model
        if (this.currentModel && this.currentModel.threeObject) {
            this.removeModel(this.currentModel);
        }

        this.currentModel = model;

        if (!model.threeObject) {
            return;
        }

        // Check if single mesh model (no joints)
        const isSingleMesh = !model.joints || model.joints.size === 0;

        if (isSingleMesh) {
            // Single mesh file: add directly to scene, no world rotation
            // DAE file's ColladaLoader already handles Z-up to Y-up conversion
            this.scene.add(model.threeObject);
        } else {
            // Complete robot model (URDF/MJCF/USD): use world object for coordinate system conversion
            // Ensure world object exists (default +Z coordinate system)
            if (!this.world) {
                this.world = new THREE.Object3D();
                this.scene.add(this.world);
                // Default set to +Z coordinate system
                this.world.rotation.set(-Math.PI / 2, 0, 0);
            }

            // Add model to world
            this.world.add(model.threeObject);

            // Read and apply current coordinate system setting
            const upSelect = document.getElementById('up-select');
            if (upSelect) {
                this.setUp(upSelect.value || '+Z');
            }
        }

        // Extract visual and collision bodies
        this.visualizationManager.extractVisualAndCollision(model);

        // Calculate model size for dynamic axis adjustment
        let modelSize = 1.0; // Default value
        try {
            if (model.threeObject) {
                model.threeObject.updateMatrixWorld(true);
                const bbox = new THREE.Box3().setFromObject(model.threeObject);
                if (!bbox.isEmpty()) {
                    const size = bbox.getSize(new THREE.Vector3());
                    modelSize = Math.max(size.x, size.y, size.z);
                }
            }
        } catch (error) {
            // Failed to calculate model size, using default
        }

        // Create local coordinate system for each link (pass model size)
        this.axesManager.clearAllLinkAxes();
        if (model.links) {
            model.links.forEach((link, linkName) => {
                this.axesManager.createLinkAxes(link, linkName, modelSize);
            });
        }

        // Create rotation axes for each revolute joint
        this.axesManager.clearAllJointAxes();
        if (model.joints) {
            let rotaryJointCount = 0;
            model.joints.forEach((joint, jointName) => {
                if (this.axesManager.createJointAxis(joint, jointName)) {
                    rotaryJointCount++;
                }
            });
        }

        // Extract COM and inertia information
        this.inertialVisualization.extractInertialProperties(model);

        // Visualize parallel mechanism constraints
        this.constraintManager.visualizeConstraints(model, this.world);

        // Apply constraints on initialization to ensure initial state satisfies constraints
        if (model.constraints && model.constraints.size > 0) {
            this.constraintManager.applyConstraints(model, null);
        }

        // Initialize drag controls
        this.initDragControls(model);

        // Update environment (adjust ground position and shadows, but not camera)
        // Don't adjust camera on first time, wait for mesh to load completely
        this.updateEnvironment(false);

        if (isSingleMesh) {
            // Single mesh: synchronous loading, delay camera adjustment to keep snapshot occlusion
            // Use requestAnimationFrame to ensure rendering completes
            requestAnimationFrame(() => {
                requestAnimationFrame(() => {
                    this.updateEnvironment(true);

                    // Trigger model ready event
                    this.emit('modelReady', model);
                });
            });
        } else {
            // URDF/MJCF model: mesh files are loaded asynchronously, need to delay
            // Multiple extractions to catch meshes loaded at different times
            setTimeout(() => {
                this.visualizationManager.extractVisualAndCollision(model);
            }, 100);

            setTimeout(() => {
                this.visualizationManager.extractVisualAndCollision(model);
                // A pointer gesture uses the camera projection from its starting view.
                this.updateEnvironment(this.controls.enabled);
                this.emit('modelReady', model);
            }, 1000);

            setTimeout(() => {
                this.visualizationManager.extractVisualAndCollision(model);
            }, 2500);
        }
    }

    removeModel(model) {
        this.hidePartPreview();
        this.fileSelectedLink = null;
        if (model && model.threeObject && model.threeObject.parent) {
            model.threeObject.parent.remove(model.threeObject);
        }

        // Clear all managers
        this.axesManager.clear();
        this.visualizationManager.clear();
        this.inertialVisualization.clear();
        this.constraintManager.clear();
        this.measurementManager.clear();
        this.highlightManager.clearHighlight();

        // Clear drag controls
        if (this.dragControls) {
            this.dragControls.dispose();
            this.dragControls = null;
        }

        this.materialScene.reset();
        this.materialScene.root.visible = false;
        this.controls.maxDistance = Infinity;
        this.currentModel = null;
    }

    selectFileLink(link) {
        this.fileSelectedLink = link;
        this.highlightManager.clearHighlight();
        if (link) {
            this.highlightManager.highlightLink(link, this.currentModel, this.highlightManager.fileSelectionMaterial);
        }
    }

    showPartPreview(mesh) {
        if (this.partPreview) {
            this.disposePartMesh(this.partPreview.mesh);
            this.partPreview.mesh = mesh;
        } else {
            const hiddenObjects = [this.currentModel?.threeObject, this.materialScene.root, this.groundPlane].filter(Boolean);
            this.partPreview = {
                mesh,
                cameraPosition: this.camera.position.clone(),
                cameraTarget: this.controls.target.clone(),
                visibility: hiddenObjects.map(object => [object, object.visible]),
                dragEnabled: this.dragControls?.enabled,
                maxDistance: this.controls.maxDistance,
            };
            this.selectFileLink(null);
            hiddenObjects.forEach(object => { object.visible = false; });
            if (this.dragControls) this.dragControls.enabled = false;
            this.controls.maxDistance = Infinity;
        }

        this.scene.add(mesh);
        this.fitCameraToModel(new THREE.Box3().setFromObject(mesh));
    }

    hidePartPreview() {
        if (!this.partPreview) return;
        const { mesh, cameraPosition, cameraTarget, visibility, dragEnabled, maxDistance } = this.partPreview;
        this.partPreview = null;
        this.disposePartMesh(mesh);
        visibility.forEach(([object, visible]) => { object.visible = visible; });
        if (this.dragControls) this.dragControls.enabled = dragEnabled;
        this.controls.maxDistance = maxDistance;
        this.camera.position.copy(cameraPosition);
        this.controls.target.copy(cameraTarget);
        this.controls.update();
        this.redraw();
    }

    disposePartMesh(mesh) {
        mesh.removeFromParent();
        mesh.traverse((object) => {
            if (!object.isMesh) return;
            object.geometry?.dispose();
            for (const material of [object.material].flat()) material?.dispose();
        });
    }

    // ==================== Environment & Camera ====================

    /**
     * Update environment (reference urdf-loaders' _updateEnvironment)
     * Anchor the ground to the robot base and update camera focus
     * @param {boolean} fitCamera - Whether to auto-adjust camera view (default false)
     */
    updateEnvironment(fitCamera = false) {
        if (this.partPreview) return;
        const model = this.currentModel;
        if (!model || !model.threeObject) {
            return;
        }

        // Force update world matrix (including all children)
        // For single mesh, might not have world object
        if (this.world) {
            this.world.updateMatrixWorld(true);
        }
        model.threeObject.updateMatrixWorld(true);

        // Directly calculate entire model's bounding box in scene global coordinate system
        const bboxGlobal = new THREE.Box3();
        bboxGlobal.setFromObject(model.threeObject, true);

        if (bboxGlobal.isEmpty()) {
            return;
        }

        let groundChanged = false;
        if (this.groundPlane) {
            const newGroundY = model.joints?.size
                ? getModelGroundY(model) ?? this.groundPlane.position.y
                : bboxGlobal.min.y;
            const oldGroundY = this.groundPlane.position.y;
            this.groundPlane.position.y = newGroundY;

            // Also update grid position, keep aligned with ground
            if (this.referenceGrid) {
                this.referenceGrid.position.y = newGroundY;
                this.referenceGrid.updateMatrixWorld(true);
            }

            // Detailed debug info
            // If ground position changed, mark for measurement update
            if (Math.abs(oldGroundY - newGroundY) > 1e-6) {
                groundChanged = true;
            }
        }

        const base = model.threeObject.robotName === 'panthera_ht_ros_description'
            ? model.links?.get(model.rootLink)?.threeObject
            : null;
        this.controls.maxDistance = base ? 2.8 : Infinity;
        const platform = this.materialScene.root;
        platform.visible = Boolean(base);
        if (base) {
            base.getWorldPosition(platform.position);
            platform.position.x += 0.39;
            platform.position.y = this.groundPlane.position.y;
            bboxGlobal.expandByObject(platform);
        }

        // If camera adjustment needed, perform auto-zoom and positioning
        if (fitCamera) {
            const visualBounds = new THREE.Box3();
            for (const mesh of this.visualizationManager.visualMeshes) visualBounds.expandByObject(mesh);
            if (base && !visualBounds.isEmpty()) visualBounds.expandByObject(platform);
            const pantheraInitialDirection = base ? new THREE.Vector3(0.08, 0.22, 1) : null;
            this.fitCameraToModel(
                visualBounds.isEmpty() ? bboxGlobal : visualBounds,
                pantheraInitialDirection,
            );
        }

        // If ground position changed, trigger measurement update callback
        if (groundChanged && this.onMeasurementUpdate) {
            this.onMeasurementUpdate();
        }

        this.environmentManager.updateShadowCamera(bboxGlobal, base ? platform.position : null);

        this.redraw();
    }

    /**
     * Auto-adjust camera position to fit model size
     * View angle: oblique from side-back (looking at model from side-back)
     * @param {THREE.Box3} bounds - Model bounding box
     * @param {THREE.Vector3|null} viewDirection - Optional direction from target to camera
     */
    fitCameraToModel(bounds, viewDirection = null) {
        const center = bounds.getCenter(new THREE.Vector3());
        const direction = (viewDirection || new THREE.Vector3(1, 0.62, 1)).clone().normalize();
        const right = new THREE.Vector3().crossVectors(this.camera.up, direction).normalize();
        const up = new THREE.Vector3().crossVectors(direction, right);
        const vertical = Math.tan(THREE.MathUtils.degToRad(this.camera.fov / 2)) * 0.82;
        const horizontal = vertical * this.camera.aspect;
        const corner = new THREE.Vector3();
        let distance = 0;
        for (const x of [bounds.min.x, bounds.max.x]) {
            for (const y of [bounds.min.y, bounds.max.y]) {
                for (const z of [bounds.min.z, bounds.max.z]) {
                    corner.set(x, y, z).sub(center);
                    distance = Math.max(distance, corner.dot(direction) + Math.max(
                        Math.abs(corner.dot(right)) / horizontal, Math.abs(corner.dot(up)) / vertical, this.camera.near,
                    ));
                }
            }
        }
        this.camera.position.copy(center).addScaledVector(direction, distance);
        this.controls.target.copy(center);

        // Update controls and camera
        this.controls.update();
        this.camera.updateProjectionMatrix();

        this.redraw();
    }

    /**
     * Set coordinate system up direction
     */
    setUp(up) {
        if (!up) up = '+Z';
        up = up.toUpperCase();
        const sign = up.replace(/[^-+]/g, '')[0] || '+';
        const axis = up.replace(/[^XYZ]/gi, '')[0] || 'Z';

        const PI = Math.PI;
        const HALFPI = PI / 2;

        // If world doesn't exist, create it
        if (!this.world) {
            this.world = new THREE.Object3D();
            this.scene.add(this.world);
            // If current model in scene, move to world
            if (this.currentModel && this.currentModel.threeObject && this.currentModel.threeObject.parent === this.scene) {
                this.scene.remove(this.currentModel.threeObject);
                this.world.add(this.currentModel.threeObject);
            }
        }

        // Apply coordinate system rotation
        if (axis === 'X') {
            this.world.rotation.set(0, 0, sign === '+' ? HALFPI : -HALFPI);
        } else if (axis === 'Z') {
            this.world.rotation.set(sign === '+' ? -HALFPI : HALFPI, 0, 0);
        } else if (axis === 'Y') {
            this.world.rotation.set(sign === '+' ? 0 : PI, 0, 0);
        }

        // Ensure matrix update
        this.world.updateMatrixWorld(true);

        // Trigger render immediately to show coordinate system change
        this.redraw();
    }

    /**
     * Set ground visibility
     */
    setGroundVisible(visible) {
        if (this.groundPlane) {
            this.groundPlane.visible = visible;
            this.redraw();
        }
    }

    getMotionEnvironment(includeWorkpieces = false) {
        const obstacles = [];
        if (this.materialScene.root.visible) {
            obstacles.push(this.materialScene.deck);
            if (includeWorkpieces) {
                obstacles.push(...this.materialScene.getWorkpieceObstacles());
            }
        }
        return {
            groundY: this.groundPlane?.position.y,
            obstacles,
        };
    }

    /**
     * Focus object (center camera on object)
     */
    focusObject(object) {
        if (!object) return;

        // Calculate object's bounding box
        const box = new THREE.Box3().setFromObject(object);
        const center = box.getCenter(new THREE.Vector3());
        const size = box.getSize(new THREE.Vector3());

        // Calculate appropriate camera distance
        const maxDim = Math.max(size.x, size.y, size.z);
        const fov = this.camera.fov * (Math.PI / 180);
        let cameraDistance = Math.abs(maxDim / Math.sin(fov / 2)) * 1.5;

        // Get current camera direction
        const direction = new THREE.Vector3();
        this.camera.getWorldDirection(direction);

        // Set camera position
        const newCameraPosition = center.clone().sub(direction.multiplyScalar(cameraDistance));
        this.camera.position.copy(newCameraPosition);

        // Update controls target
        this.controls.target.copy(center);
        this.controls.update();

        this.redraw();
    }

    // ==================== Drag Controls ====================

    initDragControls(model) {
        if (this.dragControls) {
            this.dragControls.dispose();
        }

        this.dragControls = new PointerJointDragControls(
            this.scene,
            this.camera,
            this.canvas,
            model
        );

        // Pass renderer reference for rendering during drag
        this.dragControls.renderer = this.renderer;

        // Pass ignoreLimits flag to model's userData (need to set in two locations)
        if (model) {
            // Set on model object itself
            if (!model.userData) {
                model.userData = {};
            }
            model.userData.ignoreLimits = this.ignoreLimits;

            // Set on model's threeObject
            if (model.threeObject) {
                if (!model.threeObject.userData) {
                    model.threeObject.userData = {};
                }
                model.threeObject.userData.ignoreLimits = this.ignoreLimits;
            }
        }

        // Also pass model itself to dragControls
        this.dragControls.model = model;
        this.dragControls.onPointerPending = () => this.onRedraw?.();
        this.dragControls.isCoordinateMode = () => this.axesManager.showAxesEnabled;
        this.dragControls.getCoordinateHandles = () => {
            const handles = this.axesManager.showAxesEnabled
                ? [...this.axesManager.linkAxesHelpers.values()]
                : Array.from(this.axesManager.jointAxesHelpers.values(), ({ mesh }) => mesh);
            return handles.filter(handle => handle.parent && handle.visible);
        };
        this.dragControls.onSelectJoint = (joint, frame, axis, operation) =>
            this.onJointSelected?.(joint, frame, axis, operation);
        this.dragControls.isTcpAxis = (frame) => this.isTcpAxis?.(frame);
        this.dragControls.onTcpPositionDrag = (frame, target) => this.onTcpPositionDrag?.(frame, target);

        this.dragControls.onUpdateJoint = (joint, angle) => {
            // Check ignoreLimits flag (try getting from multiple locations, ensure reading latest value)
            const checkIgnoreLimits = this.ignoreLimits ||
                                     (model && model.userData && model.userData.ignoreLimits) ||
                                     (this.dragControls && this.dragControls.model &&
                                      this.dragControls.model.userData &&
                                      this.dragControls.model.userData.ignoreLimits);

            if (!checkIgnoreLimits && joint.limits) {
                angle = Math.max(joint.limits.lower, Math.min(joint.limits.upper, angle));
            }

            const accepted = this.onJointDragUpdate?.(joint, angle, model);
            if (accepted === true) return;
            if (Number.isFinite(accepted)) angle = accepted;

            // Offline mode: update visualization directly
            ModelLoaderFactory.setJointAngle(model, joint.name, angle);
            joint.currentValue = angle;

            // Apply parallel mechanism constraints
            this.constraintManager.applyConstraints(model, joint);

            // Update corresponding slider (if exists)
            const slider = document.querySelector(`input[data-joint="${joint.name}"]`);
            if (slider) {
                slider.value = angle;

                // Update input box
                const valueInput = document.querySelector(`input[data-joint-input="${joint.name}"]`);
                if (valueInput) {
                    const angleUnit = document.querySelector('#unit-deg.active') ? 'deg' : 'rad';
                    if (angleUnit === 'deg') {
                        valueInput.value = (angle * 180 / Math.PI).toFixed(2);
                    } else {
                        valueInput.value = angle.toFixed(2);
                    }
                }
            }

            // Only render during drag, no complex calculations
            this.redraw();

            // Trigger measurement update
            if (this.onMeasurementUpdate) {
                this.onMeasurementUpdate();
            }
        };

        // Hover highlight callback (handle immediately, like urdf-loaders)
        this.dragControls.onHover = (link) => {
            if (link && !this.fileSelectedLink) {
                this.highlightManager.highlightLink(link, this.currentModel);
            }
        };

        this.dragControls.onUnhover = (link) => {
            if (link && !this.fileSelectedLink) {
                this.highlightManager.unhighlightLink(link, this.currentModel);
            }
        };

        this.dragControls.onDragStart = (link) => {
            this.beginInteractiveDrag();
            this.controls.enabled = false;
            this.onJointDragStart?.();

            // If joint axes switch on, temporarily show only dragging joint's rotation axis
            if (link && link.threeObject) {
                // Find link's parent joint
                let currentLink = link.threeObject;
                while (currentLink) {
                    const parentObject = currentLink.parent;
                    if (parentObject && (parentObject.type === 'URDFJoint' || parentObject.isURDFJoint)) {
                        const jointName = parentObject.name;
                        if (jointName && model.joints && model.joints.has(jointName)) {
                            const joint = model.joints.get(jointName);
                            if (joint.type !== 'fixed') {
                                this.axesManager.showOnlyJointAxis(joint);
                                break;
                            }
                        }
                    }
                    currentLink = parentObject;
                }
            }
        };

        this.dragControls.onDragEnd = (link, cancelled) => {
            this.controls.enabled = true;
            this.onJointDragEnd?.(cancelled);

            // Restore all joint axes display
            this.axesManager.restoreAllJointAxes();

            // Only update environment after drag ends (ground position, shadows, etc.)
            this.updateEnvironment();
            this.endInteractiveDrag();
        };
    }

    // ==================== Core Settings ====================

    setIgnoreLimits(ignore) {
        this.ignoreLimits = ignore;

        // Update model's userData (need to set in two locations)
        if (this.currentModel) {
            // Set on model object itself
            if (!this.currentModel.userData) {
                this.currentModel.userData = {};
            }
            this.currentModel.userData.ignoreLimits = ignore;

            // Set on model's threeObject
            if (this.currentModel.threeObject) {
                if (!this.currentModel.threeObject.userData) {
                    this.currentModel.threeObject.userData = {};
                }
                this.currentModel.threeObject.userData.ignoreLimits = ignore;
            }
        }

        // Update drag controls' model reference
        if (this.dragControls && this.dragControls.model) {
            if (!this.dragControls.model.userData) {
                this.dragControls.model.userData = {};
            }
            this.dragControls.model.userData.ignoreLimits = ignore;

            if (this.dragControls.model.threeObject) {
                if (!this.dragControls.model.threeObject.userData) {
                    this.dragControls.model.threeObject.userData = {};
                }
                this.dragControls.model.threeObject.userData.ignoreLimits = ignore;
            }
        }
    }

    // ==================== Mesh Coordinate System Display ====================

    /**
     * Show mesh local coordinate system and grid
     */
    showMeshCoordinateSystem(meshObject) {
        if (!meshObject) {
            return;
        }
        // Clear previous coordinate system and grid helpers
        this.clearMeshHelper();

        // Find actual mesh (meshObject might be Group)
        let actualMesh = null;
        meshObject.traverse((child) => {
            if (child.isMesh && !actualMesh) {
                actualMesh = child;
            }
        });

        if (!actualMesh) {
            return;
        }
        // Calculate mesh bounding box to determine appropriate axes size
        actualMesh.geometry.computeBoundingBox();
        const bbox = new THREE.Box3().setFromObject(actualMesh);
        const size = bbox.getSize(new THREE.Vector3());
        const maxDim = Math.max(size.x, size.y, size.z);
        const center = bbox.getCenter(new THREE.Vector3());

        // Create axes helper - reasonably scaled based on model size
        const axesSize = Math.max(maxDim * 2.5, 0.5); // 2.5x model size, minimum 0.5m
        const axesGroup = new THREE.Group();
        axesGroup.name = 'meshCoordinateAxes';

        // Create three axes (X-red, Y-green, Z-blue)
        const axisRadius = Math.max(axesSize * 0.02, 0.008); // Axis thickness 2% of length, minimum 8mm
        const axisGeometry = new THREE.CylinderGeometry(axisRadius, axisRadius, axesSize, 16);
        // X axis (red)
        const xAxisMaterial = new THREE.MeshPhongMaterial({
            color: 0xff0000,
            shininess: 30,
            depthTest: true,
            side: THREE.DoubleSide
        });
        const xAxis = new THREE.Mesh(axisGeometry, xAxisMaterial);
        xAxis.position.x = axesSize / 2;
        xAxis.rotation.z = -Math.PI / 2;
        xAxis.castShadow = false;
        xAxis.receiveShadow = false;
        xAxis.name = 'xAxis';
        axesGroup.add(xAxis);

        // Y axis (green)
        const yAxisMaterial = new THREE.MeshPhongMaterial({
            color: 0x00ff00,
            shininess: 30,
            depthTest: true,
            side: THREE.DoubleSide
        });
        const yAxis = new THREE.Mesh(axisGeometry, yAxisMaterial);
        yAxis.position.y = axesSize / 2;
        yAxis.castShadow = false;
        yAxis.receiveShadow = false;
        yAxis.name = 'yAxis';
        axesGroup.add(yAxis);

        // Z axis (blue)
        const zAxisMaterial = new THREE.MeshPhongMaterial({
            color: 0x0000ff,
            shininess: 30,
            depthTest: true,
            side: THREE.DoubleSide
        });
        const zAxis = new THREE.Mesh(axisGeometry, zAxisMaterial);
        zAxis.position.z = axesSize / 2;
        zAxis.rotation.x = Math.PI / 2;
        zAxis.castShadow = false;
        zAxis.receiveShadow = false;
        zAxis.name = 'zAxis';
        axesGroup.add(zAxis);

        // Add directly to meshObject, display at its local coordinate system origin
        meshObject.add(axesGroup);
        // Create wireframe helper (WireframeGeometry)
        const wireframeGeometry = new THREE.WireframeGeometry(actualMesh.geometry);
        const wireframeMaterial = new THREE.LineBasicMaterial({
            color: 0x00ff00, // Green wireframe
            linewidth: 1,
            transparent: true,
            opacity: 0.6,
            depthTest: true
        });
        const wireframe = new THREE.LineSegments(wireframeGeometry, wireframeMaterial);
        wireframe.name = 'meshWireframe';

        // Add wireframe as sibling node of actualMesh, maintain same local transform
        if (actualMesh.parent) {
            wireframe.position.copy(actualMesh.position);
            wireframe.rotation.copy(actualMesh.rotation);
            wireframe.scale.copy(actualMesh.scale);
            actualMesh.parent.add(wireframe);
        }

        // Save references for later cleanup
        this.meshCoordinateAxes = axesGroup;
        this.meshWireframe = wireframe;

        // Update matrix to ensure immediate display
        if (axesGroup.parent) {
            axesGroup.parent.updateMatrixWorld(true);
        }
        if (wireframe && wireframe.parent) {
            wireframe.parent.updateMatrixWorld(true);
        }

        // Clear highlight (don't auto-highlight mesh)
        this.highlightManager.clearHighlight();

        this.redraw();
    }

    /**
     * Clear mesh helpers (coordinate system and wireframe)
     */
    clearMeshHelper() {
        if (this.meshCoordinateAxes) {
            if (this.meshCoordinateAxes.parent) {
                this.meshCoordinateAxes.parent.remove(this.meshCoordinateAxes);
            }
            this.meshCoordinateAxes = null;
        }

        if (this.meshWireframe) {
            if (this.meshWireframe.parent) {
                this.meshWireframe.parent.remove(this.meshWireframe);
            }
            this.meshWireframe = null;
        }

        this.redraw();
    }

    // ==================== Visual Transparency Update ====================

    /**
     * Update visual model transparency
     * When COM, axes, or joint axes enabled, set model to semi-transparent
     * Note: Only affects robot models with joints, not single meshes
     */
    updateVisualTransparency() {
        // Check if single mesh model (no joints)
        const isSingleMesh = !this.currentModel || !this.currentModel.joints || this.currentModel.joints.size === 0;

        this.visualizationManager.updateVisualTransparency(
            this.inertialVisualization.showCOM,
            this.axesManager.showAxesEnabled && (isSingleMesh || (
                Boolean(this.axesManager.selectedLinkAxes) && !this.isTcpAxis?.(this.currentModel.links?.get('tcp_link')?.threeObject)
            )),
            this.axesManager.showJointAxesEnabled && !this.axesManager.showAxesEnabled,
            isSingleMesh
        );
    }

    // ==================== Theme & Resize ====================

    setupThemeListener() {
        const observer = new MutationObserver(() => {
            this.updateBackgroundColor();
        });

        observer.observe(document.documentElement, {
            attributes: true,
            attributeFilter: ['data-theme']
        });
    }

    updateBackgroundColor() {
        this.scene.background = new THREE.Color(0x101e2b);
        this.scene.fog ??= new THREE.FogExp2(this.scene.background, 0.26);
        this.environmentManager?.updateGridColorForTheme('dark');
        this.redraw();
    }

    setupResizeObserver() {
        // Use ResizeObserver to listen for canvas container size changes
        const container = this.canvas.parentElement;
        if (!container) {
            window.addEventListener('resize', () => this.onWindowResize());
            return;
        }

        // Create ResizeObserver
        this.resizeObserver = new ResizeObserver(entries => {
            for (const entry of entries) {
                // Use contentBoxSize to get more precise dimensions
                if (entry.contentBoxSize) {
                    const contentBoxSize = Array.isArray(entry.contentBoxSize)
                        ? entry.contentBoxSize[0]
                        : entry.contentBoxSize;

                    const width = contentBoxSize.inlineSize;
                    const height = contentBoxSize.blockSize;

                    this.handleResize(width, height);
                } else {
                    // Fallback
                    this.onWindowResize();
                }
            }
        });

        // Start observing container
        this.resizeObserver.observe(container);
    }

    handleResize(width, height) {
        // Ensure dimensions are valid
        if (width === 0 || height === 0 || !isFinite(width) || !isFinite(height)) {
            return;
        }

        // Update camera aspect ratio
        this.camera.aspect = width / height;
        this.camera.updateProjectionMatrix();

        // Update renderer size
        this.renderer.setSize(width, height, true);

        // Update screen-sized handles and the canvas together on the next frame.
        this.redraw();
        if (!this.onRedraw) this.render();
    }

    onWindowResize() {
        this.handleResize(this.canvas.clientWidth, this.canvas.clientHeight);
    }

    // ==================== Event System ====================

    on(eventName, callback) {
        if (!this._eventListeners[eventName]) {
            this._eventListeners[eventName] = [];
        }
        this._eventListeners[eventName].push(callback);
    }

    off(eventName, callback) {
        if (!this._eventListeners[eventName]) return;
        this._eventListeners[eventName] = this._eventListeners[eventName].filter(cb => cb !== callback);
    }

    emit(eventName, ...args) {
        if (!this._eventListeners[eventName]) return;
        this._eventListeners[eventName].forEach(callback => callback(...args));
    }

    update(timestamp, simulateRobot) {
        if (this.controls.autoRotate || this.controls.enableDamping) this.controls.update();
        const model = simulateRobot ? this.currentModel : null;
        const tcp = model?.getLink?.('tcp_link')?.threeObject;
        if (this.materialScene.update(timestamp, model, tcp)) {
            this._shadowDirty = true;
            this.redraw();
        }
    }
}
