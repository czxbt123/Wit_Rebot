import test from 'node:test';
import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';

const source = await readFile(new URL('../src/ui/TeachingUI.js', import.meta.url), 'utf8');
const helpers = source
    .replace(/^import .*;?\r?\n/gm, '')
    .replace(/export class TeachingUI[\s\S]*/, '');
const { directPlaybackTimeoutMs, directTargetReached, directTargetMetrics,
    directPositionDelta, minimumJerkProgress } = await import(
    `data:text/javascript;base64,${Buffer.from(helpers).toString('base64')}`
);

test('direct teaching timeout scales with distance and configured speed', () => {
    assert.equal(directPlaybackTimeoutMs([0, 0, 0, 0, 0, 0], [0.1, 0, 0, 0, 0, 0], 0.3), 12000);
    assert.ok(directPlaybackTimeoutMs([0, 0, 0, 0, 0, 0], [3, 0, 0, 0, 0, 0], 0.2) > 12000);
    assert.equal(directPlaybackTimeoutMs([0, 0, 0, 0, 0, 0], [10, 0, 0, 0, 0, 0], 0.05), 120000);
});

test('direct teaching streams a smooth minimum-jerk segment between waypoints', () => {
    assert.equal(minimumJerkProgress(0), 0);
    assert.equal(minimumJerkProgress(1), 1);
    assert.ok(minimumJerkProgress(0.5) > 0.49 && minimumJerkProgress(0.5) < 0.51);
    assert.match(source, /async streamDirectTarget\(/);
    assert.match(source, /DIRECT_STREAM_INTERVAL_MS = 50/);
    assert.match(source, /await send\(start\)/);
    assert.match(source, /minimumJerkProgress\(step \/ steps\)/);
});

test('direct teaching can distinguish a settled loaded joint from active motion', () => {
    const target = [0.5, 0.4, 0.3, 0.2, 0.1, 0];
    const settled = directTargetMetrics(
        [0.455, 0.4, 0.3, 0.2, 0.1, 0], target,
        [0.002, 0.001, 0, 0, 0, 0],
    );
    assert.equal(settled.worstJoint, 1);
    assert.ok(settled.worstError > 0.04 && settled.worstError < 0.05);
    assert.equal(settled.maxSpeed, 0.002);
    const moving = directTargetMetrics(
        [0.455, 0.4, 0.3, 0.2, 0.1, 0], target,
        [0.08, 0, 0, 0, 0, 0],
    );
    assert.equal(moving.maxSpeed, 0.08);
    assert.ok(directPositionDelta(
        [0.455, 0.4, 0.3, 0.2, 0.1, 0],
        [0.456, 0.4, 0.3, 0.2, 0.1, 0],
    ) < 0.0011);
    assert.equal(directPositionDelta(null, target), Number.POSITIVE_INFINITY);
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
    assert.match(source, /settledSamples >= DIRECT_SETTLED_SAMPLES/);
    assert.match(source, /positionDelta <= DIRECT_STABLE_DELTA_RAD/);
    assert.match(source, /await this\.connection\.moveJoints\(targets, velocity, null\)/);
    assert.match(source, /worstError\.toFixed\(4\)/);
});
