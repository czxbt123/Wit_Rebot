import test from 'node:test';
import assert from 'node:assert/strict';
import { performance } from 'node:perf_hooks';
import { RosMirrorFeedback } from '../src/robot/RosMirrorFeedback.js';

const state = (sequence, value) => ({
    feedback_sequence: sequence,
    positions: [value, value / 2, value / 3, 0, 0, 0],
    gripper_position: value / 10,
});

test('ROS mirror fills render frames without extrapolating and ends on the last measured pose', () => {
    const mirror = new RosMirrorFeedback(55);
    assert.equal(mirror.push(state(1, 0), 0), true);
    assert.deepEqual(mirror.sample(0).positions, state(1, 0).positions);
    assert.equal(mirror.push(state(2, 1), 50), true);
    const intermediate = mirror.sample(55);
    assert.ok(intermediate.positions[0] > 0 && intermediate.positions[0] < 1);
    assert.equal(mirror.sample(100).positions[0], 1);
    assert.equal(mirror.sample(116), null, 'display must stop rather than extrapolate');

    mirror.push(state(3, 1.5), 150);
    mirror.freezeAtLatest();
    assert.equal(mirror.sample(166.67).positions[0], 1.5);
    assert.equal(mirror.sample(183.34), null);
});

test('stationary feedback snaps to the final measured pose and reports latency percentiles', () => {
    const mirror = new RosMirrorFeedback();
    mirror.push({ ...state(1, 0), feedback_age_ms: 2 }, 0);
    mirror.sample(0);
    mirror.push({ ...state(2, 0.4), feedback_age_ms: 2 }, 20);
    mirror.sample(40);
    mirror.push({ ...state(3, 0.4), feedback_age_ms: 2 }, 40);
    assert.equal(mirror.sample(40).positions[0], 0.4);
    const metrics = mirror.snapshot();
    assert.ok(Number.isFinite(metrics.display_delay_ms.median));
    assert.ok(Number.isFinite(metrics.display_delay_ms.p95));
});

test('duplicate REST and heartbeat responses do not restart interpolation', () => {
    const mirror = new RosMirrorFeedback();
    assert.equal(mirror.push(state(10, 0.2), 0), true);
    assert.equal(mirror.push(state(10, 0.2), 20), false);
    assert.equal(mirror.snapshot().sample_interval_ms.count, 0);
    assert.equal(mirror.push(state(11, 0.3), 50), true);
    assert.equal(mirror.snapshot().sample_interval_ms.mean, 50);
});

test('mirror bookkeeping stays far below a browser frame budget', () => {
    const mirror = new RosMirrorFeedback();
    const started = performance.now();
    for (let index = 0; index < 10000; index += 1) {
        mirror.push(state(index, index / 10000), index * 50);
        mirror.sample(index * 50 + 16.67);
    }
    const perFrame = (performance.now() - started) / 10000;
    assert.ok(perFrame < 0.2, `interpolation bookkeeping ${perFrame.toFixed(3)} ms/frame`);
});
