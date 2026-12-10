"""Acceptance metrics for the NEXTAGE's one-axis admittance configuration."""

import numpy as np

FORCE_LIMIT_N = 15.0
TORQUE_LIMIT_NM = 1.5


def estimate_stationary_wrench(stamps, samples, force_std_limit, torque_std_limit):
    """Distinguish sample noise from drift between six contiguous blocks."""
    if len(stamps) < 12 or len(stamps) != len(samples):
        raise ValueError('At least twelve timestamped samples are required')
    gaps = np.diff(stamps)
    if np.any(gaps <= 0) or np.max(gaps) >= 100_000_000:
        raise ValueError('Wrench timestamps are non-monotonic or have a gap during capture')
    values = np.asarray(samples, dtype=float)
    if values.shape != (len(stamps), 6) or not np.isfinite(values).all():
        raise ValueError('Expected finite six-axis samples')
    limits = [force_std_limit] * 3 + [torque_std_limit] * 3
    if not np.isfinite(limits).all() or min(limits) <= 0:
        raise ValueError('Standard deviation limits must be finite and positive')
    noise = values.std(axis=0, ddof=1)
    if np.any(noise > limits):
        raise ValueError(f'Wrench is not stable; standard deviations (N, Nm): {noise.tolist()}')
    blocks = np.asarray([block.mean(axis=0) for block in np.array_split(values, 6)])
    drift = np.ptp(blocks, axis=0)
    if max(drift[:3]) > 0.18 or max(drift[3:]) > 0.02:
        raise ValueError(f'Wrench block averages drifted (N, Nm): {drift.tolist()}')
    return values.mean(axis=0).tolist(), noise.tolist(), drift.tolist()


def assess_wrench_window(samples, minimum_samples=20):
    values = np.asarray(samples, dtype=float)
    if (values.ndim != 2 or values.shape[1] != 6 or len(values) < minimum_samples
            or not np.isfinite(values).all()):
        raise ValueError(f'Expected at least {minimum_samples} fresh six-axis samples')
    return {
        'samples': len(values),
        'mean': values.mean(axis=0).tolist(),
        'absolute_p95': np.percentile(np.abs(values), 95, axis=0).tolist(),
        'absolute_peak': np.max(np.abs(values), axis=0).tolist(),
    }


def static_window_passes(metrics, mean_fx_limit, p95_fx_limit):
    return (
        abs(metrics['mean'][0]) <= mean_fx_limit
        and metrics['absolute_p95'][0] <= p95_fx_limit
        and within_transport_envelope(metrics)
    )


def within_transport_envelope(metrics):
    peak = metrics['absolute_peak']
    return max(peak[:3]) < FORCE_LIMIT_N and max(peak[3:]) < TORQUE_LIMIT_NM


def wrist_speed_metrics(samples):
    """Estimate speeds from measured angles over roughly 100 ms."""
    stamps = np.asarray([stamp for stamp, _ in samples], dtype=np.int64)
    if len(stamps) < 3:
        raise ValueError('Not enough wrist feedback to evaluate motion')
    if np.any(np.diff(stamps) <= 0):
        raise ValueError('Wrist feedback timestamps must increase')
    now = np.arange(len(stamps))
    earlier = np.searchsorted(stamps, stamps - 100_000_000, side='right') - 1
    valid = (earlier >= 0) & (stamps - stamps[earlier] <= 200_000_000)
    if not np.any(valid):
        raise ValueError('Wrist feedback rate was too low for motion validation')
    current, previous = now[valid], earlier[valid]
    angles = np.asarray([position for _, position in samples], dtype=float)
    speed = np.abs((angles[current] - angles[previous]) / ((stamps[current] - stamps[previous])[:, None] * 1e-9))
    return {'absolute_p95_rad_s': np.percentile(speed, 95, axis=0).tolist(),
            'absolute_peak_rad_s': np.max(speed, axis=0).tolist()}
