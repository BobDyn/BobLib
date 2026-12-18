"""Yaw fixture export and command ordering contracts."""

from types import SimpleNamespace

import numpy as np
import pytest
from export_native_ymd import add_yaw_fixture
from native_ymd import HoldingTorqueSystem


def test_fixture_is_world_torque_without_force():
    source = add_yaw_fixture("model Vehicle\n extends SomeVehicle;\nend Vehicle;", "Vehicle")
    assert "ResolveInFrameB.world" in source
    assert "yawFixture.torque = {0, 0, yawHoldingTorque}" in source
    assert "connect(yawFixture.frame_b, chassis.chassisFrame)" in source
    assert "extends SomeVehicle;" in source
    with pytest.raises(ValueError):
        add_yaw_fixture("model Wrong end Wrong;", "Vehicle")


def test_input_order_is_export_order():
    native = SimpleNamespace(
        input_names=(
            "yawHoldingTorque",
            "steeringAngleCommand",
            "brakePedalCommand",
            "acceleratorPedalCommand",
        )
    )
    system = HoldingTorqueSystem(native)
    system.torque = -125
    np.testing.assert_equal(system.inputs([0.3, 0, 0.2]), [-125, 0.2, 0, 0.3])
    with pytest.raises(ValueError):
        HoldingTorqueSystem(SimpleNamespace(input_names=system.input_names))


@pytest.mark.parametrize("acceleration", [-2.0, 0.0, 3.0])
def test_yaw_acceleration_in_tilted_xyz_coordinates(acceleration):
    from benchmark_python_ggv import acceleration_targets
    from benchmark_python_operating_points import yaw_rates
    from validate_native_ymd import yaw_acceleration

    x = np.zeros(49)
    x[2:5] = [0.12, -0.08, 0.3]
    x[11] = 15
    qdot, qddot, _ = acceleration_targets(x, 15, 0, 0.7)
    x[5:8] = qdot
    dx = np.zeros(49)
    dx[2:5] = qdot
    dx[5:8] = qddot + yaw_rates(x[2:5], acceleration)
    assert yaw_acceleration(x, dx) == pytest.approx(acceleration, abs=1e-8)


def test_stale_chord_matrix_rebuilds_before_acceptance():
    from native_ymd import cached_correct
    from scipy.sparse import csc_matrix
    from scipy.sparse.linalg import splu

    system = SimpleNamespace(
        mode_signature=lambda: "mode",
        ymd_jacobian_cache={(1, "mode"): (splu(csc_matrix([[-1.0]])), np.ones(1))},
        ymd_cache_stats=dict(cache_hits=0, jacobian_builds=0, stale_matrix_fallbacks=0),
    )
    equations = SimpleNamespace(fun=lambda x: x - 2, jac=lambda x: csc_matrix([[1.0]]))
    solution, _ = cached_correct(system, equations, np.zeros(1))
    assert solution[0] == pytest.approx(2)
    assert system.ymd_cache_stats["stale_matrix_fallbacks"] == 1
    assert system.ymd_cache_stats["jacobian_builds"] == 1
    # A different native mode cannot borrow this factorization.
    system.mode_signature = lambda: "changed"
    cached_correct(system, equations, np.zeros(1))
    assert system.ymd_cache_stats["cache_hits"] == 1
    assert system.ymd_cache_stats["jacobian_builds"] == 2
