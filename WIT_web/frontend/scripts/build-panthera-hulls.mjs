import { createHash } from 'node:crypto';
import { readFile, writeFile } from 'node:fs/promises';
import Rapier from '@dimforge/rapier3d-compat';
import { STLLoader } from 'three/examples/jsm/loaders/STLLoader.js';

const description = new URL('../../../WIT_description/', import.meta.url);
const target = new URL('../src/renderer/panthera-hulls.json', import.meta.url);
const urdf = await readFile(new URL('urdf/Wit_Rebot_HT.urdf', description), 'utf8');
const collisionMeshes = new Set([...urdf.matchAll(/<collision(?:\s[^>]*)?>\s*([\s\S]*?)<\/collision>/g)]
    .flatMap(([, collision]) => [...collision.matchAll(/filename="package:\/\/wit_description_ros\/([^"]+\.stl)"/gi)]
        .map(([, path]) => path)));

await Rapier.init();
const world = new Rapier.World({ x: 0, y: 0, z: 0 });
const loader = new STLLoader();
const hulls = {};
try {
    for (const path of collisionMeshes) {
        const filename = path.split('/').at(-1);
        const stl = await readFile(new URL(path, description));
        const bytes = stl.buffer.slice(stl.byteOffset, stl.byteOffset + stl.byteLength);
        const geometry = loader.parse(bytes);
        const descriptor = Rapier.ColliderDesc.convexHull(geometry.getAttribute('position').array);
        if (!descriptor) throw new Error(`Cannot compute convex hull for ${filename}`);
        const collider = world.createCollider(descriptor);
        hulls[filename] = {
            digest: createHash('sha256').update(stl).digest('hex'),
            vertices: Array.from(collider.vertices()),
            indices: Array.from(collider.indices()),
        };
        world.removeCollider(collider, false);
    }
    await writeFile(target, '{\n' + Object.entries(hulls).map(([name, hull]) =>
        `    ${JSON.stringify(name)}: ${JSON.stringify(hull)}`).join(',\n') + '\n}\n');
} finally {
    world.free();
}
