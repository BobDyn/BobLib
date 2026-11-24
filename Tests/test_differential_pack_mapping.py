"""Compare the equivalent cross-shaft clutch with two real pack connections.

The two packs are prescribed to slide: simultaneous independent ideal sticking
constraints are redundant with symmetric gearing. No friction calibration changes.
"""
import csv

import pytest
from test_brake_placement import run_model

TWO_PACK_MODEL = '''  model Differential
    parameter BobLib.Records.VehicleRecord.Drivelines.DifferentialRecord pDifferential "Reference clutch calibration";
    Modelica.Mechanics.Rotational.Interfaces.Flange_a shaft_in;
    Modelica.Mechanics.Rotational.Interfaces.Flange_b shaft_left, shaft_right;
    BobLib.Drivelines.Internal.OpenDifferential1D gearing;
    Modelica.Mechanics.Rotational.Components.Clutch leftPack(fn_max=1, cgeo=1, stateSelect=StateSelect.never,
      mu_pos=[0,pDifferential.slidingFrictionRatio], peak=1/pDifferential.slidingFrictionRatio);
    Modelica.Mechanics.Rotational.Components.Clutch rightPack(fn_max=1, cgeo=1, stateSelect=StateSelect.never,
      mu_pos=[0,pDifferential.slidingFrictionRatio], peak=1/pDifferential.slidingFrictionRatio);
    constant Modelica.Units.SI.Torque unitTorque=1;
    Modelica.Units.SI.AngularVelocity w_in=der(shaft_in.phi), w_l=der(shaft_left.phi), w_r=der(shaft_right.phi), dw=w_l-w_r;
    Modelica.Units.SI.Torque T_in=shaft_in.tau, T_left_drive=-shaft_left.tau, T_right_drive=-shaft_right.tau;
    Modelica.Units.SI.Torque capacity=pDifferential.preloadTorque +
      (if noEvent(pDifferential.driveSideTorqueSign*T_in>=0) then pDifferential.driveLockingFraction else pDifferential.coastLockingFraction)*abs(T_in)/2;
    Modelica.Units.SI.Torque T_lock=(T_left_drive-T_right_drive)/2;
    Modelica.Units.SI.Power lossPower=leftPack.lossPower+rightPack.lossPower;
    Boolean locked=leftPack.locked and rightPack.locked;
  equation
    connect(shaft_in, gearing.shaft_in);
    connect(shaft_left, gearing.shaft_left);
    connect(shaft_right, gearing.shaft_right);
    connect(shaft_in, leftPack.flange_a);
    connect(shaft_left, leftPack.flange_b);
    connect(shaft_in, rightPack.flange_a);
    connect(shaft_right, rightPack.flange_b);
    leftPack.f_normalized=capacity/unitTorque;
    rightPack.f_normalized=capacity/unitTorque;
  end Differential;'''


def pack_mapping_fixture(direction):
    return 'model PackMapping\n' + TWO_PACK_MODEL + f'''
  BobLib.Drivelines.Internal.Differential1D equivalent;
  Differential physical;
  Modelica.Mechanics.Rotational.Sources.Torque equivalentInput, physicalInput;
  Modelica.Mechanics.Rotational.Sources.Speed equivalentLeft(exact=true), equivalentRight(exact=true);
  Modelica.Mechanics.Rotational.Sources.Speed physicalLeft(exact=true), physicalRight(exact=true);
  Modelica.Units.SI.Torque leftError, rightError;
  Modelica.Units.SI.Power lossError;
  Modelica.Units.SI.AngularVelocity packSpeedError;
equation
  connect(equivalentInput.flange, equivalent.shaft_in);
  connect(physicalInput.flange, physical.shaft_in);
  connect(equivalentLeft.flange, equivalent.shaft_left);
  connect(equivalentRight.flange, equivalent.shaft_right);
  connect(physicalLeft.flange, physical.shaft_left);
  connect(physicalRight.flange, physical.shaft_right);
  equivalentInput.tau=34.5*cos(Modelica.Constants.pi*time);
  physicalInput.tau=equivalentInput.tau;
  equivalentLeft.w_ref=10+({direction})*(0.1+time);
  equivalentRight.w_ref=10-({direction})*(0.1+time);
  physicalLeft.w_ref=equivalentLeft.w_ref;
  physicalRight.w_ref=equivalentRight.w_ref;
  leftError=physical.T_left_drive-equivalent.T_left_drive;
  rightError=physical.T_right_drive-equivalent.T_right_drive;
  lossError=physical.lossPower-equivalent.lossPower;
  packSpeedError=physical.leftPack.w_rel-physical.dw/2;
  assert(abs(leftError)<1e-7 and abs(rightError)<1e-7, "Pack torque mapping");
  assert(abs(lossError)<1e-7, "Pack dissipation mapping");
  assert(abs(packSpeedError)<1e-7, "Pack speed mapping");
end PackMapping;
'''


@pytest.mark.parametrize('direction', [-1, 1])
def test_pack_mapping_both_slip_directions_drive_and_coast(tmp_path, direction):
    model = tmp_path/'PackMapping.mo'
    model.write_text(pack_mapping_fixture(direction))
    run_model(tmp_path, f'loadFile("{model}"); simulate(PackMapping, stopTime=1, tolerance=1e-8, outputFormat="csv");')
    with (tmp_path/'PackMapping_res.csv').open() as stream:
        rows = [{key: float(value) for key, value in row.items()} for row in csv.DictReader(stream)]
    assert rows[-1]['time'] == pytest.approx(1)
    for key in ('leftError', 'rightError', 'lossError', 'packSpeedError'):
        assert max(abs(row[key]) for row in rows) < 1e-7
    assert min(row['physical.T_in'] for row in rows) < -34
    assert max(row['physical.T_in'] for row in rows) > 34
    assert min(row['physical.lossPower'] for row in rows) > 0
