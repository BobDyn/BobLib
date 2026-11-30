"""Keep trace comparison strict away from explicitly identified force jumps."""
import csv

import pytest
from compare_response_solvers import compare


def write_trace(path, times, loads):
    fields = ['time', 'accY', 'accX', 'velX', 'yawVel', 'roll', 'sideslip',
              'Fz_FL', 'Fz_FR', 'Fz_RL', 'Fz_RR']
    with path.open('w') as file:
        writer = csv.DictWriter(file, fieldnames=fields)
        writer.writeheader()
        for time, load in zip(times, loads, strict=True):
            row = dict.fromkeys(fields, 0.)
            row.update(time=time, Fz_FL=load)
            writer.writerow(row)


def test_explicit_force_jump_preserves_unfiltered_error(tmp_path):
    a, b = tmp_path / 'a.csv', tmp_path / 'b.csv'
    write_trace(a, [0, .00999, .010001, .03], [700, 700, 703, 703])
    write_trace(b, [0, .009999, .01001, .03], [700, 700, 703, 703])
    assert not compare(a, b)['passed']
    result = compare(a, b, force_discontinuities=[.01])
    assert result['passed']
    assert result['force_excluded_times_s'] == [.01]
    assert result['metrics']['Fz_FL']['full_grid_max_abs'] > 2
    # Excluding a known jump cannot hide a persistent load difference.
    write_trace(b, [0, .009999, .01001, .03], [700, 700, 708, 708])
    assert not compare(a, b, force_discontinuities=[.01])['passed']


def test_nonfinite_and_reversed_time_are_rejected(tmp_path):
    a, b = tmp_path / 'a.csv', tmp_path / 'b.csv'
    write_trace(a, [0, .03], [700, 703])
    write_trace(b, [0, .03], [700, float('nan')])
    with pytest.raises(ValueError, match='nonfinite'):
        compare(a, b)
    write_trace(b, [.03, 0], [700, 703])
    with pytest.raises(ValueError, match='Nonmonotonic'):
        compare(a, b)
