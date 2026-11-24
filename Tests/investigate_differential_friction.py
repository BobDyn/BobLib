"""Serial, retained-artifact differential/shaft friction experiment.

Candidate curves are diagnostic assumptions, not vehicle calibrations. Prescribed
wheel speeds deliberately remove tires and controllers to isolate shaft/clutch
coupling. Run directly with --output pointing to a new directory.
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import re
import subprocess
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def fixture(curve: str, split: float, tolerance: float) -> str:
    # Keep real static locking. The candidate removes only the torque jump at
    # breakaway, using MSL's C1 monotone interpolation and the same 0.85 asymptote.
    modifier = {
        'reference': '',
        'continuous': ', clutch(mu_pos=[0,1;0.1,0.975;0.2,0.925;0.4,0.85;0.8,0.85], peak=1, smoothness=Modelica.Blocks.Types.Smoothness.MonotoneContinuousDerivative1)',
        'unity': ', pDifferential(slidingFrictionRatio=1)',
        # Literature motivates testing the sign of the velocity gradient, not
        # these unmeasured values. Keep the original breakaway drop for isolation.
        'strengthening': ', clutch(mu_pos=[0,0.85;0.1,0.875;0.2,0.925;0.4,1;0.8,1], peak=1/0.85, smoothness=Modelica.Blocks.Types.Smoothness.MonotoneContinuousDerivative1)',
        # Same hypothetical pack curve evaluated at |dw|/2, because each pack
        # connects a side gear to the carrier, not to the opposite side gear.
        'strengthening_pack_speed': ', clutch(mu_pos=[0,0.85;0.2,0.875;0.4,0.925;0.8,1;1.6,1], peak=1/0.85, smoothness=Modelica.Blocks.Types.Smoothness.MonotoneContinuousDerivative1)',
    }[curve]
    return f'''model FrictionRig
  model Differential
    extends BobLib.Drivelines.Internal.Differential1D({modifier.removeprefix(', ')});
  end Differential;
  inner Modelica.Mechanics.MultiBody.World world;
  Differential diff;
  Modelica.Mechanics.Rotational.Sources.ConstantTorque inputTorque(tau_constant=34.5);
  BobLib.Drivelines.Internal.Halfshaft left(initialAngularVelocity=10, fixInitialSpeed=true);
  BobLib.Drivelines.Internal.Halfshaft right(initialAngularVelocity=10);
  Modelica.Mechanics.Rotational.Sources.Speed leftWheel(exact=true), rightWheel(exact=true);
  Modelica.Units.SI.Power inputPower;
  Modelica.Units.SI.Power wheelPower;
  Modelica.Units.SI.Power dissipatedPower;
  Modelica.Units.SI.Energy storedEnergy;
  Modelica.Units.SI.Energy suppliedEnergy(start=0, fixed=true);
  Modelica.Units.SI.Energy dissipatedEnergy(start=0, fixed=true);
  Modelica.Units.SI.Energy energyResidual;
  parameter Modelica.Units.SI.Energy initialEnergy(fixed=false) "Initial stored mechanical energy";
  Real powerResidual;
initial equation
  initialEnergy = storedEnergy;
equation
  connect(inputTorque.flange, diff.shaft_in);
  connect(diff.shaft_left, left.flange_a);
  connect(diff.shaft_right, right.flange_a);
  connect(left.flange_b, leftWheel.flange);
  connect(right.flange_b, rightWheel.flange);
  leftWheel.w_ref = 10 - {split}/2;
  rightWheel.w_ref = 10 + {split}/2;
  inputPower = diff.T_in*diff.w_in;
  wheelPower = leftWheel.flange.tau*leftWheel.w_ref + rightWheel.flange.tau*rightWheel.w_ref;
  dissipatedPower = diff.lossPower + left.pHalfshaft.damping*left.compliance.w_rel^2 + right.pHalfshaft.damping*right.compliance.w_rel^2;
  storedEnergy = (left.pHalfshaft.inertia*left.rotor.w^2 + right.pHalfshaft.inertia*right.rotor.w^2 + left.pHalfshaft.stiffness*left.compliance.phi_rel^2 + right.pHalfshaft.stiffness*right.compliance.phi_rel^2)/2;
  der(suppliedEnergy) = inputPower - wheelPower;
  der(dissipatedEnergy) = dissipatedPower;
  energyResidual = storedEnergy - initialEnergy - suppliedEnergy + dissipatedEnergy;
  powerResidual = inputPower - diff.T_left_drive*diff.w_l - diff.T_right_drive*diff.w_r - diff.lossPower;
  assert(abs(powerResidual) < 1e-6, "Differential power balance");
  assert(diff.lossPower > -1e-6, "Differential must dissipate power");
  annotation(experiment(StopTime=1, Tolerance={tolerance}));
end FrictionRig;
'''.replace('Differential1D();', 'Differential1D;')


def tire_fixture(curve: str, split: float, tolerance: float,
                 inertia_scale: float = 1, relaxation_scale: float = 1) -> str:
    """Add wheel inertia and the shipped longitudinal tire relaxation/force law.

    Road velocities and normal loads are held fixed; this isolates the axle
    mode, without steering, lateral motion, load transfer or rolling resistance.
    """
    source = fixture(curve, split, tolerance)
    source = source.replace('initialAngularVelocity=10', 'initialAngularVelocity=12.5/radius')
    source = source.replace(
        'Modelica.Mechanics.Rotational.Sources.Speed leftWheel(exact=true), rightWheel(exact=true);',
        '''parameter BobLib.Records.VehicleDefn.EVBatInvMotDiff_DWBC_DWBCRecord vehicle "Shipped vehicle calibration";
  parameter Modelica.Units.SI.Radius radius=vehicle.chassis.rearAxle.tire.wheel.geometry.R0 "Rolling radius";
  Modelica.Mechanics.Rotational.Components.Inertia leftWheel(J=vehicle.chassis.rearAxle.tire.wheel.rotation.wheelJ, w(start=12.5/radius, fixed=true), phi(start=0, fixed=true));
  Modelica.Mechanics.Rotational.Components.Inertia rightWheel(J=vehicle.chassis.rearAxle.tire.wheel.rotation.wheelJ, w(start=12.5/radius, fixed=true), phi(start=0, fixed=true));
  Modelica.Mechanics.Rotational.Sources.Torque leftRoad, rightRoad;
  BobLib.Chassis.Suspension.Tires.MF52.SlipModel.TransientSlip leftSlip(pSlip=vehicle.chassis.rearAxle.tire.force.relaxation);
  BobLib.Chassis.Suspension.Tires.MF52.SlipModel.TransientSlip rightSlip(pSlip=vehicle.chassis.rearAxle.tire.force.relaxation);
  Modelica.Units.SI.Force leftFx, rightFx;''')
    source = source.replace('leftWheel.flange)', 'leftWheel.flange_a)').replace('rightWheel.flange)', 'rightWheel.flange_a)')
    source = source.replace(
        f'leftWheel.w_ref = 10 - {split}/2;\n  rightWheel.w_ref = 10 + {split}/2;',
        f'''connect(leftRoad.flange, leftWheel.flange_b);
  connect(rightRoad.flange, rightWheel.flange_b);
  leftSlip.Vx = 12.5 - radius*{split}/2;
  rightSlip.Vx = 12.5 + radius*{split}/2;
  leftSlip.Vy=0; rightSlip.Vy=0;
  leftSlip.omega=leftWheel.w; rightSlip.omega=rightWheel.w;
  leftSlip.R0=radius; rightSlip.R0=radius;
  leftSlip.Fz=721; rightSlip.Fz=721;
  leftSlip.gamma=0; rightSlip.gamma=0;
  (leftFx,,,,,,)=BobLib.Chassis.Suspension.Tires.MF52.Eval(721,0,leftSlip.kappa,0,leftSlip.Vx,vehicle.chassis.rearAxle.tire.force);
  (rightFx,,,,,,)=BobLib.Chassis.Suspension.Tires.MF52.Eval(721,0,rightSlip.kappa,0,rightSlip.Vx,vehicle.chassis.rearAxle.tire.force);
  leftRoad.tau=-radius*leftFx;
  rightRoad.tau=-radius*rightFx;''')
    source = source.replace('leftWheel.flange.tau*leftWheel.w_ref + rightWheel.flange.tau*rightWheel.w_ref',
                            'radius*(leftFx*leftWheel.w + rightFx*rightWheel.w)')
    source = source.replace('storedEnergy = (', 'storedEnergy = (leftWheel.J*leftWheel.w^2 + rightWheel.J*rightWheel.w^2 + ')
    source = source.replace('J=vehicle.chassis.rearAxle.tire.wheel.rotation.wheelJ',
                            f'J={inertia_scale}*vehicle.chassis.rearAxle.tire.wheel.rotation.wheelJ')
    # The shipped record inherits a 0.5 m longitudinal relaxation fallback.
    source = source.replace('Record vehicle "Shipped vehicle calibration"',
                            f'Record vehicle(chassis(rearAxle(tire(force(relaxation(sigma_kappa_default={relaxation_scale}*0.5)))))) "Shipped vehicle calibration with diagnostic relaxation scale"')
    return source


def summarize(path: Path, stop_time: float = 1) -> dict:
    with path.open() as stream:
        rows = [{k: float(v) for k, v in row.items()} for row in csv.DictReader(stream)]
    if not rows or any(not math.isfinite(v) for row in rows for v in row.values()):
        raise ValueError(f'Empty or nonfinite trace: {path}')
    if abs(rows[-1]['time'] - stop_time) > 1e-9:
        raise ValueError(f'Incomplete trace: {path}')
    late = [row for row in rows if row['time'] >= stop_time - 0.5]
    transitions = sum(a['diff.locked'] != b['diff.locked'] for a, b in zip(late, late[1:], strict=False))
    releases = [i for i in range(1, len(late))
                if late[i-1]['diff.locked'] and not late[i]['diff.locked']]
    cycle = None
    if len(releases) >= 2:
        segment = late[releases[-2]:releases[-1]+1]
        first, last = segment[0], segment[-1]
        clutch_work = sum((b['time']-a['time'])*(a['diff.lossPower']+b['diff.lossPower'])/2
                          for a, b in zip(segment, segment[1:], strict=False))
        dissipated = last['dissipatedEnergy']-first['dissipatedEnergy']
        supplied = last['suppliedEnergy']-first['suppliedEnergy']
        stored = last['storedEnergy']-first['storedEnergy']
        cycle = {
            'frequency_hz': 1/(last['time']-first['time']),
            'start_time_s': first['time'], 'end_time_s': last['time'],
            'net_input_minus_wheel_work_J': supplied,
            'stored_mechanical_energy_change_J': stored,
            'total_dissipation_J': dissipated,
            'clutch_dissipation_trapezoid_J': clutch_work,
            'shaft_damping_dissipation_by_difference_J': dissipated-clutch_work,
            'energy_balance_residual_J': stored-supplied+dissipated,
        }
    return {
        'final_time_s': rows[-1]['time'],
        'late_lock_transitions': transitions,
        'late_slip_range_rad_s': [min(r['diff.dw'] for r in late), max(r['diff.dw'] for r in late)],
        'late_torque_range_Nm': [min(r['diff.T_lock'] for r in late), max(r['diff.T_lock'] for r in late)],
        'max_energy_residual_J': max(abs(r['energyResidual']) for r in rows),
        'max_power_residual_W': max(abs(r['powerResidual']) for r in rows),
        'min_clutch_loss_W': min(r['diff.lossPower'] for r in rows),
        'last_complete_late_cycle': cycle,
        'csv_sha256': hashlib.sha256(path.read_bytes()).hexdigest(),
    }


def run(output: Path, rig: str, splits: list[float], curves: list[str],
        inertia_scale: float, relaxation_scale: float) -> None:
    output.mkdir(parents=True, exist_ok=False)
    report = {
        'scope': f'{rig} isolation; not a vehicle fidelity test',
        'candidate': 'Uncalibrated diagnostic curves: continuous weakens from 1 to 0.85; strengthening rises from 0.85 to 1 at 0.4 rad/s cross-shaft speed; strengthening_pack_speed reaches the same plateau at 0.4 rad/s pack speed (0.8 rad/s cross-shaft). Unity removes the breakaway drop.',
        'revision': subprocess.check_output(['git', '-C', str(ROOT), 'rev-parse', 'HEAD'], text=True).strip(),
        'script_sha256': hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        'wheel_inertia_scale': inertia_scale,
        'longitudinal_relaxation_scale': relaxation_scale,
        'omc_version': subprocess.check_output(['omc', '--version'], text=True).strip(),
        'cases': [],
    }
    for split in splits:
        for curve in curves:
            for tolerance in (1e-6, 1e-7):
                work = output / f'{curve}-{split}-{tolerance}'
                work.mkdir()
                model = work / 'FrictionRig.mo'
                model.write_text(fixture(curve, split, tolerance) if rig == 'shaft' else
                                 tire_fixture(curve, split, tolerance, inertia_scale, relaxation_scale))
                mos = work / 'run.mos'
                mos.write_text(f'''loadModel(Modelica, {{"4.1.0"}});
loadModel(VehicleInterfaces, {{"2.0.2"}});
loadFile("{ROOT}/BobLib/package.mo");
loadFile("{model}");
setCommandLineOptions("--numProcs=2");
simulate(FrictionRig, stopTime=1, numberOfIntervals=10000, tolerance={tolerance}, outputFormat="csv", variableFilter="time|diff.*|.*Energy|.*Residual|.*Power|leftFx|rightFx|.*Slip.kappa|.*Wheel.w", simflags="-lv=LOG_STATS");
getErrorString();
''')
                start = time.perf_counter()
                result = subprocess.run(['omc', str(mos)], cwd=work, capture_output=True, text=True, timeout=120)
                wall = time.perf_counter() - start
                (work / 'omc.log').write_text(result.stdout + result.stderr)
                if result.returncode or 'The simulation finished successfully' not in result.stdout or 'Error:' in result.stdout:
                    raise RuntimeError(f'Failed experiment: {work}/omc.log')
                case = {'curve': curve, 'wheel_speed_split_rad_s': split, 'tolerance': tolerance,
                        'build_and_run_wall_s': wall,
                        'fixture_sha256': hashlib.sha256(model.read_bytes()).hexdigest(),
                        'state_events': int(re.search(r'(\d+) state events', result.stdout)[1]),
                        'native_simulation_s': float(re.search(r'timeSimulation = ([\d.eE+-]+)', result.stdout)[1]),
                        **summarize(work / 'FrictionRig_res.csv')}
                report['cases'].append(case)
                (output / 'report.json').write_text(json.dumps(report, indent=2) + '\n')
                print(json.dumps(case), flush=True)


def loaded_tire_fixture(tolerance: float) -> str:
    """Reference tire rig near loaded sliding equilibrium, with a small disturbance.

    Only initial conditions differ from tire_fixture('reference', 0.45, ...).
    Initial twist follows MSL's wheel-minus-differential angle convention.
    """
    source = tire_fixture('reference', 0.45, tolerance)
    source = source.replace(
        'fixInitialSpeed=true',
        'fixInitialSpeed=false, initialTwist=-(34.5/2+0.85*(20+0.35*34.5/2))/15000')
    source = source.replace(
        'right(initialAngularVelocity=12.5/radius)',
        'right(initialAngularVelocity=12.5/radius, initialTwist=-(34.5/2-0.85*(20+0.35*34.5/2))/15000)')
    source = source.replace('w(start=12.5/radius, fixed=true)',
                            'w(start=12.5/radius, fixed=false)')
    return source.replace('initial equation\n', '''initial equation
  left.rotor.w=leftWheel.w+1e-4;
  right.rotor.w=rightWheel.w-1e-4;
  der(leftWheel.w)=0;
  der(rightWheel.w)=0;
''')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--rig', choices=('shaft', 'tire'), default='shaft')
    parser.add_argument('--splits', type=float, nargs='+', default=[0.02, 0.2, 2.0])
    parser.add_argument('--curves', choices=('reference', 'continuous', 'unity', 'strengthening', 'strengthening_pack_speed'), nargs='+', default=['reference', 'continuous', 'unity'])
    parser.add_argument('--inertia-scale', type=float, default=1)
    parser.add_argument('--relaxation-scale', type=float, default=1)
    args = parser.parse_args()
    if any(not math.isfinite(v) or v <= 0 for v in [*args.splits, args.inertia_scale, args.relaxation_scale]):
        parser.error('Splits and sensitivity scales must be finite and positive')
    if args.rig == 'shaft' and (args.inertia_scale != 1 or args.relaxation_scale != 1):
        parser.error('Sensitivity scales require --rig tire')
    run(args.output.resolve(), args.rig, args.splits, args.curves, args.inertia_scale, args.relaxation_scale)
