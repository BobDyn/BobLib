"""Moving-base projection compared against independently assembled mechanisms."""

import json

import pytest
from test_minimal_coordinate_corner import simulate

FIXTURE = "BobLibTest.Chassis.Internal.MinimalCoordinates.TestMovingCorner"


@pytest.mark.parametrize("rear,side", [(False, 1), (False, -1), (True, 1), (True, -1)])
def test_moving_corner_inverse_dynamics(tmp_path, rear, side):
    rows = simulate(tmp_path, f"rear={str(rear).lower()},side={side}", FIXTURE)
    maxima = {
        key: max(abs(row[key]) for row in rows)
        for key in rows[0] if "Error" in key
    }
    (tmp_path / "comparison.json").write_text(json.dumps(maxima, indent=2) + "\n")
    for key, error in maxima.items():
        assert error < 2e-7, (key, error)


@pytest.mark.parametrize("rear", [False, True])
def test_moving_corner_independent_responses(tmp_path, rear):
    rows = simulate(tmp_path, f"rear={str(rear).lower()},prescribed=false", FIXTURE)
    limits = {
        "coordinateError": 2e-7, "speedError": 2e-6, "wheelError": 2e-7,
        "rotationError": 2e-6, "torqueError": 3e-5, "rackForceError": 2e-4,
        "forceError": 2e-4, "momentError": 2e-4,
        "geometryPositionError": 2e-7, "geometryRotationError": 2e-7, "geometryWheelError": 2e-7,
    }
    maxima = {}
    for prefix, limit in limits.items():
        values = [abs(row[key]) for row in rows for key in row if key.startswith(prefix)]
        assert values, prefix
        maxima[prefix] = max(values)
        assert maxima[prefix] < limit, (prefix, maxima[prefix], limit)
    (tmp_path / "comparison.json").write_text(json.dumps(maxima, indent=2) + "\n")
