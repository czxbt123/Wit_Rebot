import { AgXToneMapping, PCFSoftShadowMap, SRGBColorSpace } from 'three';

// Motion Studio intentionally exposes one tuned rendering configuration. These
// values are the former Balanced preset, so materials and colour reproduction
// remain unchanged across upgrades and browsers.
export const fixedRenderConfig = Object.freeze({
    pixelRatioCap: 0.95,
    shadowSize: 1024,
    shadowDragIntervalMs: 80,
});

export function applyFixedRenderConfig(renderer, light) {
    const { pixelRatioCap, shadowSize } = fixedRenderConfig;
    renderer.outputColorSpace = SRGBColorSpace;
    renderer.toneMapping = AgXToneMapping;
    renderer.toneMappingExposure = 1.10;
    renderer.shadowMap.type = PCFSoftShadowMap;
    // Static shadows do not need to be regenerated for camera-only redraws.
    // SceneManager explicitly invalidates them after model/light changes.
    renderer.shadowMap.autoUpdate = false;
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, pixelRatioCap));
    const shadow = light.shadow;
    if (shadow.mapSize.x !== shadowSize || shadow.mapSize.y !== shadowSize) {
        shadow.map?.dispose();
        shadow.map = null;
        shadow.mapSize.set(shadowSize, shadowSize);
    }
    renderer.shadowMap.needsUpdate = true;
}
