import { BufferAttribute } from 'three';

// STL visual meshes repeat each triangle corner. Reuse exactly matching
// vertices so the GPU can reuse its vertex shader results in both passes.
const indexedGeometries = new WeakMap();

export function indexVisualGeometry(geometry) {
    const count = geometry?.attributes.position?.count;
    if (!count || count < 3000 || geometry.index || Object.keys(geometry.morphAttributes).length) return geometry;
    if (indexedGeometries.has(geometry)) return indexedGeometries.get(geometry);
    indexedGeometries.set(geometry, geometry);
    const attributes = Object.entries(geometry.attributes);
    if (attributes.some(([, a]) => a.isInterleavedBufferAttribute ||
        !(a.array instanceof Float32Array) || a.count !== count)) return geometry;

    const buffers = attributes.map(([, { array, itemSize }]) => ({
        bits: new Uint32Array(array.buffer, array.byteOffset, array.length),
        itemSize,
    }));
    const table = new Uint32Array(2 ** Math.ceil(Math.log2(count * 2)));
    const mask = table.length - 1;
    const originals = new Uint32Array(count);
    const indices = new Uint32Array(count);
    let unique = 0;
    const matches = (a, b) => {
        for (const { bits, itemSize } of buffers) {
            for (let k = 0; k < itemSize; k++) {
                if (bits[a * itemSize + k] !== bits[b * itemSize + k]) return false;
            }
        }
        return true;
    };
    for (let i = 0; i < count; i++) {
        let hash = 2166136261;
        for (const { bits, itemSize } of buffers) {
            for (let k = 0; k < itemSize; k++) {
                hash = Math.imul(hash ^ bits[i * itemSize + k], 16777619);
            }
        }
        let slot = (hash ^ (hash >>> 16)) & mask;
        while (table[slot] && !matches(i, originals[table[slot] - 1])) slot = (slot + 1) & mask;
        if (!table[slot]) {
            originals[unique++] = i;
            table[slot] = unique;
        }
        indices[i] = table[slot] - 1;
    }
    if (unique > count * 0.9) return geometry;

    // Keep the source available for any collision meshes sharing it.
    const indexed = geometry.clone();
    for (const [name, attribute] of attributes) {
        const { array, itemSize, normalized } = attribute;
        const packed = new Float32Array(unique * itemSize);
        for (let i = 0; i < unique; i++) {
            const start = originals[i] * itemSize;
            for (let k = 0; k < itemSize; k++) packed[i * itemSize + k] = array[start + k];
        }
        indexed.setAttribute(name, new BufferAttribute(packed, itemSize, normalized));
    }
    indexed.setIndex(new BufferAttribute(unique <= 65536 ? Uint16Array.from(indices) : indices, 1));
    indexedGeometries.set(geometry, indexed);
    return indexed;
}
