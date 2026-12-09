import pantheraHulls from './panthera-hulls.json' with { type: 'json' };

const verifiedHulls = new WeakMap();

export async function verifyCollisionHull(file, geometry) {
    const hull = Object.hasOwn(pantheraHulls, file.name) ? pantheraHulls[file.name] : null;
    if (!hull || !globalThis.crypto?.subtle) return;
    const digest = await crypto.subtle.digest('SHA-256', await file.arrayBuffer());
    const hex = Array.from(new Uint8Array(digest), byte => byte.toString(16).padStart(2, '0')).join('');
    if (hex === hull.digest) verifiedHulls.set(geometry, hull);
}

export function getCollisionHull(geometry) {
    return verifiedHulls.get(geometry);
}
