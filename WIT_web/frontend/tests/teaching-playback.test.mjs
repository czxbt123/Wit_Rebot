import test from 'node:test';
import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';

const source = await readFile(new URL('../src/ui/TeachingUI.js', import.meta.url), 'utf8');
const helpers = source
    .replace(/^import .*;?\r?\n/gm, '')
    .replace(/export class TeachingUI[\s\S]*/, '');
const { directPlaybackTimeoutMs, directTargetReached } = await import(
    `data:text/javascript;base64,${Buffer.from(helpers).toString('base64')}`
);

test('direct teaching timeout scales with distance and configured speed', () => {
    assert.equal(directPlaybackTimeoutMs([0, 0, 0, 0, 0, 0], [0.1, 0, 0, 0, 0, 0], 0.3), 12000);
    assert.ok(directPlaybackTimeoutMs([0, 0, 0, 0, 0, 0], [3, 0, 0, 0, 0, 0], 0.2) > 12000);
    assert.equal(directPlaybackTimeoutMs([0, 0, 0, 0, 0, 0], [10, 0, 0, 0, 0, 0], 0.05), 120000);
});

test('direct teaching accepts normal POS_VEL endpoint error but rejects larger error', () => {
    const target = [0.5, 0.4, 0.3, 0.2, 0.1, 0];
    assert.equal(directTargetReached([0.48, 0.42, 0.3, 0.2, 0.1, 0], target), true);
    assert.equal(directTargetReached([0.46, 0.4, 0.3, 0.2, 0.1, 0], target), false);
});

test('direct teaching keeps stop available and latches a hold command', () => {
    assert.match(source, /await this\.connection\.enableHold\(/);
    assert.match(source, /this\.stopButton\.disabled = !active \|\| this\.status\.state === 'stopping'/);
    assert.match(source, /teachingEnableBeforePlayback/);
    assert.match(source, /const ready = this\.connection\.isRosConnected\(\)[\s\S]*?: feedback;/);
    assert.match(source, /await this\.waitForDirectTarget\(point\.positions, token, velocity, startPositions\)/);
});
