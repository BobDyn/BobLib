"""Check recovery of a known fundamental in the presence of a drifting offset."""

import numpy as np
import pytest
from sweep_native_response import harmonic


@pytest.mark.parametrize("frequency", [0.25, 1, 4])
def test_harmonic_with_drift(frequency):
    t = np.arange(7 / frequency, 8 / frequency, 0.002)
    phase = -0.7
    y = 3 * np.sin(2 * np.pi * frequency * t + phase) + 0.1 * t + 7
    result = harmonic(t, y, frequency, detrend=True)
    assert result["amplitude"] == pytest.approx(3, abs=1e-10)
    assert result["phase"] == pytest.approx(np.degrees(phase), abs=1e-10)
    assert result["drift_per_cycle"] == pytest.approx(0.1 / frequency, abs=1e-10)
    assert result["distortion"] < 1e-10


def test_periodic_harmonics_do_not_look_like_drift():
    t = np.linspace(0, 1, 1024, endpoint=False)
    y = 3 * np.sin(2 * np.pi * t - 0.7) + 0.4 * np.sin(6 * np.pi * t) + 2
    result = harmonic(t, y, 1)
    assert result["amplitude"] == pytest.approx(3, abs=1e-10)
    assert result["offset"] == pytest.approx(2, abs=1e-10)
    assert result["phase"] == pytest.approx(np.degrees(-0.7), abs=1e-10)
    assert result["distortion"] == pytest.approx(0.4 / 3, abs=1e-10)
