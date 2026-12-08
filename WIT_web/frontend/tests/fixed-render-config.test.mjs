import assert from 'node:assert/strict';
import test from 'node:test';

import { applyFixedRenderConfig, fixedRenderConfig } from '../src/renderer/RenderQuality.js';
import { SceneManager } from '../src/renderer/SceneManager.js';


test('the fixed renderer keeps the former balanced colour and shadow settings', () => {
    const previousWindow = globalThis.window;
    globalThis.window = { devicePixelRatio: 2 };
    let disposed = false;
    let pixelRatio = null;
    const renderer = {
        shadowMap: {},
        setPixelRatio(value) { pixelRatio = value; },
    };
    const mapSize = {
        x: 512,
        y: 512,
        set(x, y) { this.x = x; this.y = y; },
    };
    const light = {
        shadow: {
            mapSize,
            map: { dispose() { disposed = true; } },
        },
    };

    try {
        applyFixedRenderConfig(renderer, light);
    } finally {
        globalThis.window = previousWindow;
    }

    assert.equal(pixelRatio, 0.95);
    assert.equal(fixedRenderConfig.shadowSize, 1024);
    assert.equal(light.shadow.mapSize.x, 1024);
    assert.equal(light.shadow.mapSize.y, 1024);
    assert.equal(disposed, true);
    assert.equal(light.shadow.map, null);
    assert.equal(renderer.toneMappingExposure, 1.10);
    assert.equal(renderer.shadowMap.autoUpdate, false);
    assert.equal(renderer.shadowMap.needsUpdate, true);
});

test('drag frames reuse the shadow map and release renders the pending pose', () => {
    const scene = Object.create(SceneManager.prototype);
    const shadow = { needsUpdate: false };
    const passes = [];
    const joint = { currentValue: 0.1 };
    const shadowMap = { enabled: true, needsUpdate: false };
    Object.assign(scene, {
        renderer: {
            shadowMap,
            render() {
                passes.push(shadowMap.needsUpdate && shadow.needsUpdate);
                shadowMap.needsUpdate = shadow.needsUpdate = false;
            },
        },
        currentModel: { joints: new Map([['joint1', joint]]) },
        visualizationManager: { visualMeshes: [] },
        directionalLight: { shadow },
        shadowPose: new Map(),
    });
    scene.beginInteractiveDrag();
    scene.redraw();
    scene.render(true);
    assert.equal(scene._shadowDirty, true);
    scene.endInteractiveDrag();
    scene.render(true);
    scene.redraw();
    scene.render(true);
    assert.deepEqual(passes, [false, true, false]);
});
