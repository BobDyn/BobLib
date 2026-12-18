"""Common driver comparison cases and event-aware reference interpolation."""

from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
CASES = (
    ("launch", 2, 0.3, 0, 0, "LiteDAEReferenceCurrentLaunch", {"initialVel": 0}),
    ("brake", 4, 0, 0.3, 0.08, "LiteDAEReferenceBrakeAligned", {}),
    ("steer", 2, 0, 0, 0.08, "LiteDAEReferenceSteerAligned", {}),
    ("launch_steer", 2, 0.3, 0, 0.08, "LiteDAEReferenceLaunchSteer", {"initialVel": 0}),
)


def event_aligned_reference(candidate_time, reference_time, values):
    """Preserve both limits at coincident event times (within 1e-10 seconds).

    Ordinary interpolation selects the last reference value at duplicate time
    stamps, wrongly pairing every candidate pre-event sample with a post-event
    value. Match emitted sample order when counts agree. With differing counts,
    compare intermediate candidate samples to the pre-event reference and the
    final sample to the post-event reference. No candidate sample is discarded.
    Events separated by more than the timestamp tolerance remain unaligned.
    """
    result = np.interp(candidate_time, reference_time, values)
    breaks = np.r_[0, np.flatnonzero(np.diff(candidate_time) > 1e-10) + 1, len(candidate_time)]
    for start, end in zip(breaks[:-1], breaks[1:], strict=False):
        if end - start < 2:
            continue
        lo = np.searchsorted(reference_time, candidate_time[start] - 1e-10, side="left")
        hi = np.searchsorted(reference_time, candidate_time[end - 1] + 1e-10, side="right")
        if hi - lo < 2:
            continue
        if hi - lo == end - start:
            result[start:end] = values[lo:hi]
        else:
            result[start : end - 1] = values[lo]
            result[end - 1] = values[hi - 1]
    return result
