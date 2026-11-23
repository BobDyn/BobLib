"""Mechanical checks for the diagnostic rig, not vehicle acceptance criteria."""

import pytest
from investigate_differential_friction import fixture, summarize, tire_fixture
from test_brake_placement import run_model


@pytest.mark.parametrize('curve', ['reference', 'continuous', 'strengthening'])
@pytest.mark.parametrize('rig', ['shaft', 'tire'])
def test_friction_rig_energy_and_limiting_behavior(tmp_path, curve, rig):
    source = fixture(curve, 2, 1e-7) if rig == 'shaft' else tire_fixture(curve, 0.2, 1e-7)
    model = tmp_path / 'FrictionRig.mo'
    model.write_text(source)
    run_model(tmp_path, f'loadFile("{model}"); simulate(FrictionRig, stopTime=1, tolerance=1e-7, outputFormat="csv");')
    result = summarize(tmp_path / 'FrictionRig_res.csv')
    assert result['max_energy_residual_J'] < 1e-3
    assert result['max_power_residual_W'] < 1e-6
    assert result['min_clutch_loss_W'] > -1e-6
    if rig == 'shaft':
        # Verify each explicitly specified high-slip plateau.
        torque = 26.0375 if curve == 'strengthening' else 22.131875
        assert result['late_torque_range_Nm'] == pytest.approx([torque, torque], abs=1e-6)
    else:
        # The candidate must preserve actual static locking under unequal loads.
        assert result['late_slip_range_rad_s'] == pytest.approx([0, 0], abs=1e-8)
        assert min(result['late_torque_range_Nm']) > 10


@pytest.mark.parametrize('tolerance', [1e-6, 1e-7])
def test_loaded_halfshafts_return_to_sliding_without_changing_friction(tmp_path, tolerance):
    from investigate_differential_friction import loaded_tire_fixture

    model = tmp_path / 'FrictionRig.mo'
    model.write_text(loaded_tire_fixture(tolerance))
    run_model(tmp_path, f'loadFile("{model}"); simulate(FrictionRig, stopTime=1, tolerance={tolerance}, outputFormat="csv");')
    result = summarize(tmp_path / 'FrictionRig_res.csv')
    assert result['late_lock_transitions'] == 0
    assert result['late_slip_range_rad_s'] == pytest.approx([-0.110566, -0.110566], abs=5e-5)
    assert result['late_torque_range_Nm'] == pytest.approx([22.131875, 22.131875], abs=1e-6)
    assert result['max_energy_residual_J'] < 1e-6
    assert result['max_power_residual_W'] < 1e-6
    assert result['min_clutch_loss_W'] >= 0
