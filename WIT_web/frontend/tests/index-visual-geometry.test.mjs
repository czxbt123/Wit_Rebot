import assert from 'node:assert/strict';
import test from 'node:test';
import { BufferGeometry, Float32BufferAttribute } from 'three';
import { indexVisualGeometry } from '../src/renderer/IndexVisualGeometry.js';

test('visual indexing preserves triangle order, sharp normals, colors and source geometry', () => {
    const source = new BufferGeometry();
    const size = 3000;
    const position = new Float32Array(size * 3);
    const normal = new Float32Array(size * 3);
    const color = new Float32Array(size * 3);
    for (let i = 0; i < size; i++) {
        position[i * 3] = i % 3;
        normal[i * 3 + 2] = i < size / 2 ? 1 : -1;
        color[i * 3] = i % 2;
    }
    source.setAttribute('position', new Float32BufferAttribute(position, 3));
    source.setAttribute('normal', new Float32BufferAttribute(normal, 3));
    source.setAttribute('color', new Float32BufferAttribute(color, 3));
    source.addGroup(0, size / 2, 0);
    source.addGroup(size / 2, size / 2, 1);
    const indexed = indexVisualGeometry(source);
    assert.notEqual(indexed, source);
    assert.equal(source.index, null);
    assert.equal(indexed.index.count, size);
    assert.equal(indexed.attributes.position.count, 12);
    assert.deepEqual(indexed.groups, source.groups);
    for (const name of ['position', 'normal', 'color']) {
        const attribute = indexed.attributes[name].array;
        const rebuilt = Array.from(indexed.index.array).flatMap(i => [...attribute.subarray(i * 3, i * 3 + 3)]);
        assert.deepEqual(rebuilt, Array.from(source.attributes[name].array));
    }
});
