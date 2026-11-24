"""Mechanical checks for the diagnostic rig, not vehicle acceptance criteria."""

import csv

import pytest
from investigate_differential_friction import fixture, summarize, tire_fixture
from test_brake_placement import run_model


def test_summary_uses_last_half_second_of_requested_duration(tmp_path):
    path = tmp_path/'trace.csv'
    fields = ['time', 'diff.locked', 'diff.dw', 'diff.T_lock', 'energyResidual',
              'powerResidual', 'diff.lossPower']
    with path.open('w') as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        for time, locked, slip in [(0, 1, 0), (0.6, 0, -1), (0.7, 1, 0),
                                   (1, 0, -1), (2.5, 0, -0.1), (3, 0, -0.1)]:
            writer.writerow(dict(zip(fields, [time, locked, slip, 1, 0, 0, -slip], strict=True)))
    result = summarize(path, stop_time=3)
    assert result['late_lock_transitions'] == 0
    assert result['late_slip_range_rad_s'] == [-0.1, -0.1]
    assert result['last_complete_late_cycle'] is None
    with pytest.raises(ValueError, match='Incomplete trace'):
        summarize(path, stop_time=4)


@pytest.mark.parametrize('curve', ['reference', 'continuous', 'strengthening', 'strengthening_pack_speed'])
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
        torque = 26.0375 if curve.startswith('strengthening') else 22.131875
        assert result['late_torque_range_Nm'] == pytest.approx([torque, torque], abs=1e-6)
    else:
        # The candidate must preserve actual static locking under unequal loads.
        assert result['late_slip_range_rad_s'] == pytest.approx([0, 0], abs=1e-8)
        assert min(result['late_torque_range_Nm']) > 10


def test_reference_cycle_energy_accounting(tmp_path):
    model = tmp_path/'FrictionRig.mo'
    model.write_text(tire_fixture('reference', 0.45, 1e-7))
    run_model(tmp_path, f'loadFile("{model}"); simulate(FrictionRig, stopTime=1, numberOfIntervals=10000, tolerance=1e-7, outputFormat="csv");')
    result = summarize(tmp_path/'FrictionRig_res.csv')
    cycle = result['last_complete_late_cycle']
    assert cycle is not None
    assert cycle['clutch_dissipation_trapezoid_J'] > 0
    assert cycle['shaft_damping_dissipation_by_difference_J'] > 0
    assert abs(cycle['energy_balance_residual_J']) < 1e-4
    assert abs(cycle['stored_mechanical_energy_change_J']) < 1e-4


def test_public_pack_curve_matches_diagnostic_sliding_branch(tmp_path):
    source = tire_fixture('reference', 0.45, 1e-7).replace('  Differential diff;',
        '  Differential diff(pDifferential(slidingFrictionShape=[0,1;0.1,0.875/0.85;0.2,0.925/0.85;0.4,1/0.85;0.8,1/0.85]));')
    model = tmp_path/'FrictionRig.mo'
    model.write_text(source)
    run_model(tmp_path, f'loadFile("{model}"); simulate(FrictionRig, stopTime=1, tolerance=1e-7, outputFormat="csv");')
    result = summarize(tmp_path/'FrictionRig_res.csv')
    assert result['late_lock_transitions'] == 0
    assert result['late_slip_range_rad_s'] == pytest.approx([-0.105703, -0.105703], abs=2e-5)
    assert result['max_energy_residual_J'] < 1e-4
    assert result['max_power_residual_W'] < 1e-6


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
