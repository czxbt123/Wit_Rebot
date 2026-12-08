const DEFAULT_WINDOW_MS = 18;
const MIN_WINDOW_MS = 8;
const MAX_WINDOW_MS = 24;
const START_WINDOW_MS = 10;
const STATIONARY_DELTA_RAD = 0.0003;
const METRIC_LIMIT = 240;

function appendMetric(values, value) {
    if (!Number.isFinite(value)) return;
    values.push(value);
    if (values.length > METRIC_LIMIT) values.shift();
}

function percentile(sorted, fraction) {
    if (!sorted.length) return null;
    const index = Math.min(sorted.length - 1, Math.max(0, Math.ceil(sorted.length * fraction) - 1));
    return sorted[index];
}

function summarize(values) {
    if (!values.length) return { count: 0, mean: null, median: null, p95: null, jitter: null, min: null, max: null };
    const mean = values.reduce((sum, value) => sum + value, 0) / values.length;
    const variance = values.reduce((sum, value) => sum + (value - mean) ** 2, 0) / values.length;
    const sorted = [...values].sort((left, right) => left - right);
    return {
        count: values.length,
        mean: Number(mean.toFixed(2)),
        median: Number(percentile(sorted, 0.5).toFixed(2)),
        p95: Number(percentile(sorted, 0.95).toFixed(2)),
        jitter: Number(Math.sqrt(variance).toFixed(2)),
        min: Number(Math.min(...values).toFixed(2)),
        max: Number(Math.max(...values).toFixed(2)),
    };
}

/**
 * Smooths only the Three.js pose. Raw measured values continue to feed the
 * sliders and diagnostics. It never extrapolates beyond the newest sample.
 */
export class RosMirrorFeedback {
    constructor(windowMs = DEFAULT_WINDOW_MS) {
        this.windowMs = windowMs;
        this.lastSequence = null;
        this.lastArrival = null;
        this.latest = null;
        this.segment = null;
        this.lastDelta = 0;
        this.metrics = { arrivalIntervals: [], modelCosts: [], renderCosts: [], displayDelays: [] };
    }

    push(state, now) {
        const positions = state?.positions;
        if (!Array.isArray(positions) || positions.length !== 6 || !positions.every(Number.isFinite)) return false;
        const sequence = state.feedback_sequence;
        if (sequence != null && sequence === this.lastSequence) return false;
        if (this.lastArrival != null) appendMetric(this.metrics.arrivalIntervals, now - this.lastArrival);
        const arrivalInterval = this.lastArrival == null ? this.windowMs : now - this.lastArrival;
        this.lastArrival = now;
        this.lastSequence = sequence;
        const next = {
            ...state,
            positions: [...positions],
            gripper_position: Number.isFinite(state.gripper_position) ? state.gripper_position : undefined,
        };
        const from = this.segment ? this.poseAt(now) : next;
        const delta = this.latest
            ? Math.max(...positions.map((value, index) => Math.abs(value - this.latest.positions[index])))
            : 0;
        const wasStationary = this.lastDelta <= STATIONARY_DELTA_RAD;
        const isStationary = delta <= STATIONARY_DELTA_RAD;
        let duration = this.latest
            ? Math.max(MIN_WINDOW_MS, Math.min(MAX_WINDOW_MS, arrivalInterval * 0.9))
            : 0;
        if (isStationary) duration = 0;
        else if (wasStationary) duration = Math.min(duration, START_WINDOW_MS);
        this.latest = next;
        this.segment = { from, to: next, start: now, duration, finished: false };
        this.lastDelta = delta;
        return true;
    }

    poseAt(now) {
        if (!this.segment) return null;
        const { from, to, start, duration } = this.segment;
        const fraction = duration <= 0 ? 1 : Math.max(0, Math.min(1, (now - start) / duration));
        const gripper = Number.isFinite(from.gripper_position) && Number.isFinite(to.gripper_position)
            ? from.gripper_position + (to.gripper_position - from.gripper_position) * fraction
            : to.gripper_position;
        return {
            ...to,
            positions: from.positions.map((value, index) => value + (to.positions[index] - value) * fraction),
            gripper_position: gripper,
            mirror_display_delay_ms: Math.min(Math.max(0, now - start), duration),
        };
    }

    sample(now) {
        if (!this.segment || this.segment.finished) return null;
        const pose = this.poseAt(now);
        const elapsed = Math.max(0, now - this.segment.start);
        const sourceAge = Number(this.latest?.feedback_age_ms) || 0;
        // Estimate the visual time lag on every rendered frame.  This remains
        // meaningful for a continuous 50 Hz stream where a segment may be
        // superseded just before a render frame reaches its exact endpoint.
        appendMetric(
            this.metrics.displayDelays,
            sourceAge + Math.max(0, this.segment.duration - elapsed),
        );
        this.segment.finished = this.segment.duration <= 0 || now >= this.segment.start + this.segment.duration;
        return this.segment.finished ? { ...this.latest, mirror_display_delay_ms: now - this.segment.start } : pose;
    }

    freezeAtLatest() {
        if (!this.latest) return;
        this.segment = { from: this.latest, to: this.latest, start: 0, duration: 0, finished: false };
    }

    recordModelCost(value) { appendMetric(this.metrics.modelCosts, value); }
    recordRenderCost(value) { appendMetric(this.metrics.renderCosts, value); }

    snapshot() {
        return {
            sample_interval_ms: summarize(this.metrics.arrivalIntervals),
            model_update_ms: summarize(this.metrics.modelCosts),
            render_ms: summarize(this.metrics.renderCosts),
            display_delay_ms: summarize(this.metrics.displayDelays),
            latest_sequence: this.lastSequence,
        };
    }

    clear() {
        this.lastSequence = null;
        this.lastArrival = null;
        this.latest = null;
        this.segment = null;
        this.lastDelta = 0;
    }
}
