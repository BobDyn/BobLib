#!/usr/bin/env python3
"""Export the experimental full-vehicle compact chassis for DIL evaluation.

The artifact retains the full EV plant. Real-time qualification remains pending.
"""
import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'Tools'))
import export_fmu as exporter  # noqa: E402

ACTUATION = {'direct': 'Direct', 'bellcrank': 'Bellcrank', 'stabar': 'Stabilizer'}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--front', choices=ACTUATION, default='stabar')
    parser.add_argument('--rear', choices=ACTUATION, default='stabar')
    parser.add_argument('--differential', choices=('Open', 'ClutchLSD', 'TorqueBiasing', 'Locked'), default='ClutchLSD')
    parser.add_argument('--front-brakes', choices=('Outboard', 'Inboard'), default='Outboard')
    parser.add_argument('--rear-brakes', choices=('Outboard', 'Inboard', 'DifferentialInput'), default='Outboard')
    parser.add_argument('--rotor-effects', action='store_true')
    parser.add_argument('--rigid-halfshafts', action='store_true',
                        help='Use algebraic shafts with retained inertia and spatial reaction transport')
    parser.add_argument('--output', type=Path, default=ROOT / 'build/compact-fmu')
    parser.add_argument('--jobs', type=int, default=2)
    parser.add_argument('--cmake-option', action='append', default=[], help='Additional CMake cache setting, passed as --cmake-option=-DNAME=VALUE')
    args = parser.parse_args()
    if args.jobs < 1:
        parser.error('jobs must be positive')
    front, rear = (exporter.AXLES[key][0] for key in (args.front, args.rear))
    name = f'LiteDIL_{front}_{rear}_{args.differential}_{args.front_brakes}_{args.rear_brakes}'
    if args.rotor_effects:
        name += '_Rotors'
    if args.rigid_halfshafts:
        name += '_RigidShafts'
    record = f'BobLib.Records.VehicleDefn.EVBatInvMotDiff_{front}_{rear}Record'
    source = '\n'.join((ROOT/'Tools/lite/models'/file).read_text().replace('within;', '', 1)
                       for file in ('PortActuation.mo', 'PortVehicle.mo'))
    source += f'''\nmodel {name}
  constant {record} defaultVehicle;
  extends PortVehicle.FMI(
    initialVel=0,
    pVehicle({exporter.calibration_modifiers()}),
    redeclare record VehicleRecord = {record},
    final differentialArchitecture=BobLib.Drivelines.Types.DifferentialArchitecture.{args.differential},
    final frontBrakePlacement=BobLib.Brakes.Types.Placement.{args.front_brakes},
    final rearBrakePlacement=BobLib.Brakes.Types.Placement.{args.rear_brakes},
    final includeRotorEffects={str(args.rotor_effects).lower()},
    driveline(rigidHalfshafts={str(args.rigid_halfshafts).lower()}),
    chassis(redeclare model FrActuationModel=PortActuation.{ACTUATION[args.front]},
      redeclare model RrActuationModel=PortActuation.{ACTUATION[args.rear]}));
end {name};
'''
    exporter.FLAGS = exporter.FLAGS.replace('--generateDynamicJacobian=none', '--generateDynamicJacobian=numeric').replace(
        '-d=NLSanalyticJacobian,disableStartCalc', '-d=-NLSanalyticJacobian,-LSanalyticJacobian,disableStartCalc')
    exporter.FLAGS += ' --postOptModules+=cseBinary --numProcs=2'
    destination = args.output.resolve() / name
    if destination.exists() and any(destination.iterdir()):
        parser.error(f'Artifact directory must be empty: {destination}')
    options = tuple(args.cmake_option)
    artifact = exporter.build_source(name, source, args.output.resolve(), args.jobs, {
        'kind': 'compact_full_vehicle_experimental',
        'architecture': {'front': args.front, 'rear': args.rear, 'differential': args.differential,
                         'front_brakes': args.front_brakes, 'rear_brakes': args.rear_brakes,
                         'rotor_effects': args.rotor_effects,
                         'rigid_halfshafts': args.rigid_halfshafts},
        'real_time_qualified': False,
        'initialization': 'Shared prototype pose. Per-calibration equilibrium initialization is pending.',
    }, cmake_options=options, optimization="-O2")
    print(artifact)


if __name__ == '__main__':
    main()
