"""Compare compact dynamics with independently assembled suspension mechanisms."""

import json

import pytest
from test_minimal_coordinate_corner import simulate


@pytest.mark.parametrize("rear,side", [(False, 1), (False, -1), (True, 1), (True, -1)])
def test_compact_corner_loads(tmp_path, rear, side):
    rows = simulate(
        tmp_path, f"rear={str(rear).lower()},side={side}",
        "BobLibTest.Chassis.Internal.Lite.CornerTermsReference",
    )
    maxima = {
        key: max(abs(row[key]) for row in rows)
        for key in rows[0] if key.startswith(("compact", "symmetryError"))
    }
    assert maxima
    (tmp_path / "compact_comparison.json").write_text(json.dumps(maxima, indent=2) + "\n")
    for key, error in maxima.items():
        assert error < 2e-7, (key, error)


def test_compact_vehicle_free_fall(tmp_path):
    rows = simulate(tmp_path, "", "BobLibTest.Chassis.Internal.Lite.TestMechanism")
    for key in rows[0]:
        if "Error" in key:
            assert max(abs(row[key]) for row in rows) < 2e-7, key


def test_compact_vehicle_conserves_energy_and_momentum(tmp_path):
    rows = simulate(tmp_path, "stiffness=100", "BobLibTest.Chassis.Internal.Lite.TestMechanism")
    for key in rows[0]:
        if key.startswith("momentumError") or key == "energyError":
            assert max(abs(row[key]) for row in rows) < 2e-5, key
    assert max(abs(row["coordinateError[1]"]) for row in rows) > 0.01


def test_bulk_geometry_matches_modelica(tmp_path):
    rows = simulate(tmp_path, "", "BobLibTest.Chassis.Internal.Lite.VehicleGeometryReference")
    for key in rows[0]:
        if "Error" in key:
            assert max(abs(row[key]) for row in rows) < 2e-12, key


def test_mechanical_ports_with_attached_inertia(tmp_path):
    rows = simulate(tmp_path, "", "BobLibTest.Chassis.Internal.Lite.TestMechanicalPorts")
    assert max(abs(row["energyError"]) for row in rows) < 2e-5
