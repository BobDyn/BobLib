"""Bounded native Modelica friction/damping sensitivity; no calibration fitting.

Build once, run serially, verify actual runtime parameters and retain traces.
The rig holds road velocities and normal loads fixed; it is not the MBD vehicle.
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import subprocess
import time
from pathlib import Path

from investigate_differential_friction import ROOT, summarize, tire_fixture


def sensitivity_fixture():
    source = tire_fixture('reference', 0.45, 1e-7)
    source = source.replace('model FrictionRig\n', '''model FrictionRig
  parameter Real dampingScale(min=0)=1 "Diagnostic multiplier of default halfshaft damping";
  Real gainProbe=diff.frictionGain+time;
  Real leftDampingProbe=left.pHalfshaft.damping+time;
  Real rightDampingProbe=right.pHalfshaft.damping+time;
''', 1)
    source = source.replace('    extends BobLib.Drivelines.Internal.Differential1D;', '''    parameter Real frictionGain(min=0,max=1)=0 "Fraction of hypothetical pack-speed strengthening; zero retains reference";
    Real frictionTableProbe=clutch.mu_pos[3,2]+time;
    extends BobLib.Drivelines.Internal.Differential1D(clutch(
      mu_pos=[0,0.85;0.2,0.85+0.025*frictionGain;0.4,0.85+0.075*frictionGain;0.8,0.85+0.15*frictionGain;1.6,0.85+0.15*frictionGain],
      peak=1/0.85, smoothness=Modelica.Blocks.Types.Smoothness.MonotoneContinuousDerivative1));''')
    source = source.replace('left(initialAngularVelocity=',
                            'left(pHalfshaft(damping=dampingScale*2*sqrt(15000*0.02)), initialAngularVelocity=')
    source = source.replace('right(initialAngularVelocity=',
                            'right(pHalfshaft(damping=dampingScale*2*sqrt(15000*0.02)), initialAngularVelocity=')
    return source


def run(output):
    output.mkdir(parents=True, exist_ok=False)
    model = output/'FrictionRig.mo'
    model.write_text(sensitivity_fixture())
    mos = output/'build.mos'
    mos.write_text(f'''loadModel(Modelica, {{"4.1.0"}});
loadModel(VehicleInterfaces, {{"2.0.2"}});
loadFile("{ROOT}/BobLib/package.mo");
loadFile("{model}");
setCommandLineOptions("--numProcs=2");
buildModel(FrictionRig, stopTime=3, numberOfIntervals=30000, tolerance=1e-7, outputFormat="csv",
  variableFilter="time|diff.dw|diff.T_lock|diff.locked|diff.lossPower|.*Energy|.*Residual|.*Probe");
getErrorString();
''')
    built = subprocess.run(['omc', str(mos)], cwd=output, capture_output=True, text=True, timeout=120)
    (output/'build.log').write_text(built.stdout+built.stderr)
    binary = output/'FrictionRig'
    if built.returncode or 'Error:' in built.stdout or not binary.exists():
        raise RuntimeError(f'Build failed: {output}/build.log')
    report = {
        'scope': 'Unmeasured sensitivity, not calibration; 0.85 low-speed sliding/static ratio retained',
        'revision': subprocess.check_output(['git', '-C', str(ROOT), 'rev-parse', 'HEAD'], text=True).strip(),
        'fixture_sha256': hashlib.sha256(model.read_bytes()).hexdigest(),
        'binary_sha256': hashlib.sha256(binary.read_bytes()).hexdigest(),
        'omc_version': subprocess.check_output(['omc', '--version'], text=True).strip(),
        'artifacts': str(output), 'cases': [],
    }
    for gain in (0, 0.25, 0.5, 1):
        for damping in (0.25, 1, 4):
            for tolerance in (1e-6, 1e-7):
                name = f'gain-{gain}-damping-{damping}-tol-{tolerance}'
                trace = output/f'{name}.csv'
                command = [str(binary), f'-override=diff.frictionGain={gain},dampingScale={damping}', f'-tolerance={tolerance}',
                           f'-r={trace}', '-lv=LOG_STATS']
                start = time.perf_counter()
                result = subprocess.run(command, cwd=output, capture_output=True, text=True, timeout=30)
                elapsed = time.perf_counter()-start
                (output/f'{name}.log').write_text(result.stdout+result.stderr)
                if result.returncode or 'The simulation finished successfully' not in result.stdout or 'override variable name not found' in result.stdout:
                    raise RuntimeError(f'Failed case: {name}')
                with trace.open() as stream:
                    first = {k: float(v) for k, v in next(csv.DictReader(stream)).items()}
                for key, expected in {
                    'gainProbe': gain,
                    'leftDampingProbe': damping*2*math.sqrt(15000*0.02),
                    'rightDampingProbe': damping*2*math.sqrt(15000*0.02),
                    'diff.frictionTableProbe': 0.85+0.075*gain,
                }.items():
                    if not math.isclose(first[key], expected, abs_tol=1e-10):
                        raise RuntimeError(f'Override not applied: {key}')
                case = {'gain': gain, 'damping_scale': damping, 'tolerance': tolerance,
                        'wall_s': elapsed, 'command': command,
                        'applied_probes': {key: first[key] for key in
                                          ('gainProbe', 'leftDampingProbe', 'rightDampingProbe', 'diff.frictionTableProbe')},
                        **summarize(trace, stop_time=3)}
                report['cases'].append(case)
                (output/'report.json').write_text(json.dumps(report, indent=2)+'\n')
                print(json.dumps({k: case[k] for k in ('gain', 'damping_scale', 'tolerance', 'wall_s', 'late_lock_transitions', 'late_slip_range_rad_s')}), flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    run(parser.parse_args().output.resolve())
