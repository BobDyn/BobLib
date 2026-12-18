import numpy as np
from analyze_lite_dynamics import modal_summary
from lite_bandwidth_metrics import metrics


def test_high_frequency_error_cannot_disappear_from_raw_gate():
    fs = 960
    t = np.arange(4 * fs) / fs
    ref = np.sin(2 * np.pi * 3 * t)
    trial = ref + 0.3 * np.sin(2 * np.pi * 180 * t)
    result = metrics(ref, trial, fs)
    assert result["raw_peak_error"] > 0.29
    assert result["bands"]["20"]["rms_error"] < 0.02


def test_low_frequency_error_is_preserved():
    fs = 960
    t = np.arange(4 * fs) / fs
    ref = np.zeros_like(t)
    result = metrics(ref, 0.2 * np.sin(2 * np.pi * 3 * t), fs)
    assert result["bands"]["20"]["rms_error"] > 0.13


def test_modal_participation_with_defective_neutral_block():
    a = np.array([[0, 1, 0], [0, 0, 0], [0, 0, -1000.0]])
    b = np.array([[0.0], [0.0], [2.0]])
    c = np.array([[0.0, 0.0, 3.0]])
    modes, _ = modal_summary(a, b, c, ["position", "velocity", "fast"])
    fast = modes[0]
    assert fast["modal_residue_reliable"]
    assert fast["dominant_states"][0]["name"] == "fast"
    np.testing.assert_allclose(fast["residue_output_by_input"], [[6.0]])
    assert fast["decay_time_s"] == 0.001
