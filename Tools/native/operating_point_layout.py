"""State layout and kinematic targets shared by the native and Python trim solvers."""

import numpy as np

OUTPUTS = ['velX', 'velY', 'accX', 'accY', 'yawVel', 'Fz_FL', 'Fz_FR', 'Fz_RL', 'Fz_RR',
           'driveline.differential.T_lock', 'driveline.differential.capacity',
           'driveline.differential.dw']
SHAFTS = [f'der(driveline.{side}Halfshaft.compliance.phi_rel)' for side in ('left', 'right')]


def yaw_rates(q, rate):
    """XYZ intrinsic angle rates for rotation about the fixed world Z axis."""
    a, b, _ = q
    return np.array([-np.cos(a)*np.tan(b), np.sin(a), np.cos(a)/np.cos(b)])*rate


def check_state_layout(state_names):
    """Reject any state ordering different from this experimental formulation."""
    expected = ['battery.battery.SOC_state', 'battery.battery.v_rc']
    for field in ('phi', 'phi_d', 'r_rel_a', 'v_rel_a'):
        expected += [f'chassis.cgFreeMotion.{field}[{i}]' for i in (1, 2, 3)]
    for axle in ('fr', 'rr'):
        for side in ('left', 'right'):
            prefix = f'chassis.{axle}AxleDW.{side}'
            expected += [prefix+'Tire.slipModel.u', prefix+'Tire.slipModel.v',
                         prefix+'Tire.wheelModel.hubAxis.phi', prefix+'Tire.wheelModel.hubAxis.w',
                         prefix+'WishboneUprightLoop.lowerJoint_i.phi',
                         prefix+'WishboneUprightLoop.lowerJoint_i.w']
    expected += ['chassis.spaceFrame.torsionalRevolute.phi', 'chassis.spaceFrame.torsionalRevolute.w',
                 'driveline.differential.clutch.phi_rel', 'driveline.differential.clutch.w_rel',
                 'driveline.leftHalfshaft.spatialRotor.phi', 'driveline.leftHalfshaft.spatialRotor.w',
                 'driveline.leftHalfshaft.transport.articulationAngle',
                 'driveline.rightHalfshaft.transport.articulationAngle',
                 'driverEnvironment.steeringPosition.phi', 'driverEnvironment.steeringPosition.w',
                 'motor.motor.tau_act']
    if tuple(expected) != tuple(state_names):
        raise ValueError('Unsupported state layout; derive and audit new trim constraints')


def acceleration_targets(state, speed, ax, yaw_rate):
    """Constant-curvature, constant-sideslip instantaneous kinematic derivatives."""
    growth = ax/speed
    qdot = yaw_rates(state[2:5], yaw_rate)
    qddot = ((yaw_rates(state[2:5]+1e-5*qdot, yaw_rate)
              - yaw_rates(state[2:5]-1e-5*qdot, yaw_rate))/2e-5 + growth*qdot)
    acceleration = np.cross([0., 0., yaw_rate], state[11:14])+growth*state[11:14]
    return qdot, qddot, acceleration
