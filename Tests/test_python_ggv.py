"""Independent path-kinematics checks for accelerating MBD operating points."""
from importlib import import_module

import pytest

np = pytest.importorskip('numpy')
Rotation = pytest.importorskip('scipy.spatial.transform').Rotation
pytest.importorskip('fmpy')
ggv = import_module('benchmark_python_ggv')


@pytest.mark.parametrize('ax,rate', [(4., .6), (-8., -.4), (0., .3)])
def test_constant_curvature_acceleration_against_trajectory(ax, rate):
    speed, heading = 15., .17
    state = np.zeros(49)
    state[2:5] = [.12, -.07, .2]
    state[11:14] = [speed*np.cos(heading), speed*np.sin(heading), 0.]
    qdot, qddot, acceleration = ggv.acceleration_targets(state, speed, ax, rate)
    orientation = Rotation.from_euler('XYZ', state[2:5])
    curvature = rate/speed
    h = 1e-4

    def trajectory(t):
        yaw_change = curvature*(speed*t+ax*t*t/2)
        rotation = Rotation.from_rotvec([0, 0, yaw_change])
        q = (rotation*orientation).as_euler('XYZ')
        v = rotation.apply(state[11:14])*(speed+ax*t)/speed
        return q, v

    plus, vplus = trajectory(h)
    minus, vminus = trajectory(-h)
    np.testing.assert_allclose(qdot, (plus-minus)/(2*h), atol=1e-8)
    np.testing.assert_allclose(qddot, (plus-2*state[2:5]+minus)/h**2, atol=1e-7)
    np.testing.assert_allclose(acceleration, (vplus-vminus)/(2*h), atol=1e-7)
    derivative = np.zeros(49)
    derivative[11:14] = acceleration
    np.testing.assert_allclose(ggv.path_accelerations(state, derivative), [ax, rate*speed], atol=1e-10)


@pytest.mark.parametrize('pedal,expected', [(.3, (.3, 0.)), (-.4, (0., .4)), (0., (0., 0.))])
def test_pedals_do_not_overlap(pedal, expected):
    state = np.zeros(52)
    state[49], state[50] = pedal, .1
    result = ggv.commands(state)
    assert (result['acceleratorPedalCommand'], result['brakePedalCommand']) == expected
    assert result['steeringAngleCommand'] == .1
