"""Delay required to interpolate between completed states without prediction."""
import numpy as np


def buffer_metrics(latency, dt=1/120, completion_lateness=None):
    durations = np.asarray(latency, dtype=float)
    if durations.ndim != 1 or not np.isfinite(durations).all() or np.any(durations < 0):
        raise ValueError('Expected finite nonnegative step durations')
    if not np.isfinite(dt) or dt <= 0:
        raise ValueError('Expected a positive update period')
    if completion_lateness is None:
        lag = 0.0
        lateness = []
        for duration in durations:
            finish = lag + duration - dt
            lateness.append(finish)
            lag = max(0.0, finish)
        kind = 'reconstructed from service times, excludes scheduler and harness overhead'
    else:
        lateness = np.asarray(completion_lateness, dtype=float)
        if lateness.shape != durations.shape or not np.isfinite(lateness).all():
            raise ValueError('Completion times must match the recorded steps')
        kind = 'wall-clock paced replay, includes scheduler and harness overhead'
    lateness = np.asarray(lateness)
    # State i must arrive before playback passes state i-1. This includes the
    # communication interval, unlike lateness relative to state i's timestamp.
    interpolation_delay = lateness + dt
    return {
        'measurement': kind,
        'buffer_definition': 'total playback delay needed for interpolation, measured from input release',
        'maximum_state_lateness_ms': max(0.0, float(np.max(lateness, initial=0))) * 1000,
        'minimum_observed_buffer_ms': max(0.0, float(np.max(interpolation_delay, initial=0))) * 1000,
        'late_states_by_buffer_ms': {
            str(ms): int(np.count_nonzero(interpolation_delay > ms/1000))
            for ms in (0, 2, 4, 6, 8, 10, 12, 15, 16, 18, 20, 25)
        },
        'recorded_steps': len(durations),
        'real_time_qualified': False,
    }
