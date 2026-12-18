"""Independent kinematic checks for the experimental cornering trim constraints."""
from importlib import import_module

import pytest

np = pytest.importorskip('numpy')
Rotation = pytest.importorskip('scipy.spatial.transform').Rotation
pytest.importorskip('fmpy')

yaw_rates = import_module('benchmark_python_operating_points').yaw_rates


@pytest.mark.parametrize('angles,rate', [([.13, -.08, .2], .7), ([-.2, .1, -.4], -.8),
                                         ([0., 0., 0.], 0.)])
def test_xyz_relative_equilibrium_against_world_rotation(angles, rate):
    """Differentiate a world-Z rotation independently of the analytical rate map."""
    q = np.array(angles)
    orientation = Rotation.from_euler('XYZ', q)
    step = 1e-4
    plus = (Rotation.from_rotvec([0, 0, rate*step])*orientation).as_euler('XYZ')
    minus = (Rotation.from_rotvec([0, 0, -rate*step])*orientation).as_euler('XYZ')
    expected_velocity = (plus-minus)/(2*step)
    expected_acceleration = (plus-2*q+minus)/step**2
    qdot = yaw_rates(q, rate)
    qddot = (yaw_rates(q+1e-5*qdot, rate)-yaw_rates(q-1e-5*qdot, rate))/2e-5
    np.testing.assert_allclose(qdot, expected_velocity, atol=1e-8)
    np.testing.assert_allclose(qddot, expected_acceleration, atol=1e-7)
