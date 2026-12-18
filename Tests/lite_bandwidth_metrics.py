"""Offline band-limited error diagnostics, with an independent raw-error gate."""

import numpy as np
from scipy.signal import butter, sosfiltfilt, welch


def metrics(reference, candidate, fs, cutoffs=(5, 20, 50, 100)):
    if not np.isfinite(fs) or fs <= 0:
        raise ValueError("Positive finite sample rate required")
    reference = np.asarray(reference)
    candidate = np.asarray(candidate)
    if reference.shape != candidate.shape or reference.ndim != 1:
        raise ValueError("Aligned one-dimensional signals required")
    if len(reference) < int(fs):
        raise ValueError("At least one second required")
    if not np.isfinite(reference).all() or not np.isfinite(candidate).all():
        raise ValueError("Finite signals required")
    error = candidate - reference
    result = {
        "raw_peak_error": float(max(abs(error))),
        "raw_rms_error": float(np.sqrt(np.mean(error**2))),
        "bands": {},
    }
    for cutoff in cutoffs:
        if not 0 < cutoff < fs / 2:
            raise ValueError("Cutoff must be below Nyquist")
        sos = butter(4, cutoff, fs=fs, output="sos")
        filtered = sosfiltfilt(sos, error)
        result["bands"][str(cutoff)] = {
            "peak_error": float(max(abs(filtered))),
            "rms_error": float(np.sqrt(np.mean(filtered**2))),
        }
    frequencies, power = welch(
        reference, fs=fs, nperseg=min(len(reference), int(2 * fs)), detrend="linear"
    )
    total = float(np.trapezoid(power, frequencies))
    result["reference_ac_power_fraction_above_hz"] = {
        str(f): float(np.trapezoid(power[frequencies > f], frequencies[frequencies > f]) / total)
        if total > 1e-20
        else None
        for f in cutoffs
    }
    return result
