import { MeshStandardMaterial } from 'three';

const surfaces = {
    aluminum: { color: 0xc7cbd1, metalness: 0.76, roughness: 0.37, envMapIntensity: 0.85 },
    anodized: { color: 0x27313a, metalness: 0.48, roughness: 0.43, envMapIntensity: 0.78 },
    plastic: { color: 0x272d32, metalness: 0, roughness: 0.66, envMapIntensity: 0.4 },
    polymer: { color: 0xdededa, metalness: 0, roughness: 0.68, envMapIntensity: 0.38 },
    rubber: { color: 0x232528, metalness: 0, roughness: 0.9, envMapIntensity: 0.22 },
    panel: { color: 0x3986aa, metalness: 0.15, roughness: 0.52, envMapIntensity: 0.55 },
};

function surfaceForVisual(node) {
    const name = node?.getAttribute('name') || '';
    const material = node?.querySelector('material')?.getAttribute('name');
    if (/rubber|bumper|_pad(?:_|$)/i.test(name)) return 'rubber';
    if (material === 'panthera_silver' || material === 'wit_rebot_ht_silver') return 'aluminum';
    if (material === 'panthera_gripper_jaw' || material === 'wit_rebot_ht_white') return 'polymer';
    if (material === 'panthera_panel_blue' || material === 'wit_rebot_ht_blue') return 'panel';
    if (material === 'panthera_black' || material === 'wit_rebot_ht_black') {
        return /cover|camera_body/.test(name) ? 'plastic' : 'anodized';
    }
    return null;
}

export function stylePantheraVisual(mesh, cache) {
    let visual = mesh.parent;
    while (visual && !visual.isURDFVisual) visual = visual.parent;
    const surface = surfaceForVisual(visual?.urdfNode);
    if (!surface) return;
    const replace = source => {
        if (!source?.isMaterial || source.userData.pantheraPbr) return source;
        let variants = cache.get(source);
        if (!variants) {
            variants = new Map();
            cache.set(source, variants);
        }
        if (!variants.has(surface)) {
            const material = new MeshStandardMaterial({
                ...surfaces[surface],
                name: source.name,
                map: source.map,
                side: source.side,
                transparent: source.transparent,
                opacity: source.opacity,
                depthWrite: source.depthWrite,
                alphaTest: source.alphaTest,
                alphaMap: source.alphaMap,
                vertexColors: source.vertexColors,
            });
            material.userData.pantheraPbr = true;
            variants.set(surface, material);
        }
        return variants.get(surface);
    };
    mesh.material = Array.isArray(mesh.material) ? mesh.material.map(replace) : replace(mesh.material);
}
