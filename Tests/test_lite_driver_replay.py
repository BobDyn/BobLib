"""Check timing attribution and matching of controller policies."""

import numpy as np
import pytest
from check_lite_bobdil_fmu import ramp_endpoints
from check_lite_held_reference import check
from check_lite_unity_replay import step_profile


def test_steering_ramp_preserves_pedal_targets():
    targets = np.array([[0.0, 0.4, 0.2], [0.3, 0.0, 0.2], [0.2, 0.0, -0.2]])
    applied = ramp_endpoints(targets, 2)
    np.testing.assert_array_equal(applied[:, :2], targets[:, :2])
    np.testing.assert_allclose(applied[:, 2], [0.1, 0.2, 0.0])
    np.testing.assert_allclose(targets[:, 2], [0.2, 0.2, -0.2])
    assert ramp_endpoints(targets, 1) is targets


def test_late_delivery_window(tmp_path):
    path = tmp_path / "steps.csv"
    # Two slow calls span ticks 2 and 3, then the next tick catches up.
    data = np.zeros((4, 10))
    data[:, 0] = [0, 0.009, 0.020, 0.031]
    data[:, 1] = [0.004, 0.020, 0.030, 0.033]
    data[:, 2] = [0.003, 0.008, 0.006, 0.001]
    data[:, 8] = [0.003, 0.007, 0.005, 0.001]
    data[:, 9] = [0, 0.002, 0.004, 0]
    np.savetxt(path, data, delimiter=",")
    report = step_profile(path, 4)
    assert report["max_lag_ms"] == pytest.approx(5)
    assert report["misses_25ms"] == 0
    peak = report["worst_window"]
    assert (peak["first_tick"], peak["last_tick"]) == (2, 3)
    assert peak["main_cpu_ms"] == pytest.approx(12)
    assert peak["aux_cpu_ms"] == pytest.approx(2)
    assert peak["other_call_ms"] == pytest.approx(9)
    assert peak["queued_ms"] == pytest.approx(6)
    assert peak["dispatch_ms"] == pytest.approx(9 - 1000 / 120)


@pytest.mark.parametrize("linear", [True, False])
def test_incompatible_reference_policy(tmp_path, linear):
    path = tmp_path / "input.npz"
    np.savez(path, commands=np.zeros((3, 3)), linear=linear)
    with pytest.raises(ValueError, match="interpolation policy"):
        check(path, tmp_path, tmp_path / "reference", linear=not linear)
