"""Cold-start direct-boundary GGV benchmark, including seed and worker startup costs."""
from __future__ import annotations

import argparse
import copy
import hashlib
import json
import os
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from benchmark_ggv_continuation import correct, restore, verify
from benchmark_ggv_direct import BoundaryEquations, direct
from benchmark_python_ggv import System, check_layout, commands, run_ray, update_mode
from ggv_fold import DirectTrim


def local_search(trim, previous, attempts, *, optimize=True, skip_direct=False):
    """Try the known active set, then refine locally if the active set changed."""
    if trim.direction[0] < -1e-10 and previous['state'][49] >= 0:
        trim.activate_brakes(np.array(previous['state']))
    kinds = [previous['boundary_kind']]
    rpm = abs(previous['outputs']['motor.motor.rpm'])*trim.speed/previous['speed']
    if rpm > .98*trim.max_motor_rpm and 'motor_speed_limit' not in kinds:
        kinds.insert(0,'motor_speed_limit')
    if previous['boundary_kind'] == 'handwheel_limit':
        if trim.direction[0] > 1e-10:
            kinds.append('pedal_limit')
        kinds.append('local_stationary_maximum')
    for kind in ([] if skip_direct else kinds):
        try:
            row, stats = direct(trim, dict(previous,boundary_kind=kind))
            row['direct_stats'] = stats
            return row
        except Exception as error:
            attempts.append(dict(stage='direct',kind=kind,error=str(error)))
    if not optimize:
        raise RuntimeError('Direct active sets did not converge')
    z = np.array(previous['state'])
    radius = previous['radius']
    for _ in range(5):
        trial, row = trim.maximize(z, radius, trim.direction, min(40., radius+4.))
        attempts.append(row)
        if row['equation_valid'] and row['locked'] and not row['mode_valid']:
            trim.point.rhs(0., trial[:49], commands(trial))
            update_mode(trim.point)
            z, radius = trial, row['radius']
            continue
        if not row['accepted']:
            raise RuntimeError('Nearby optimization not physical')
        if row['boundary_kind'] == 'friction_transition':
            raise RuntimeError('Nearby branch reaches zero slip')
        if row['boundary_kind'] == 'search_cap' and row['radius'] < 40.-1e-4:
            z, radius = trial, row['radius']
            continue
        row = verify(trim, trial, row)
        if not row['boundary_verified']:
            raise RuntimeError('Nearby boundary not verified')
        trim.point.rhs(0., trial[:49], commands(trial))
        update_mode(trim.point)
        trim.begin()
        checked = trim.describe(trial, trim.ray_residual(np.r_[trial/trim.scale,row['radius']/10]), True)
        if not checked['accepted'] or checked['locked'] != row['locked']:
            raise RuntimeError('Nearby boundary changed at event iteration')
        return row
    raise RuntimeError('Nearby stage limit')



def walk(trim, previous, attempts, depth=0):
    target = trim.speed
    try:
        return local_search(trim,previous,attempts,optimize=False)
    except Exception:
        if depth >= 2 or abs(target-previous['speed']) <= 1.:
            raise
    trim.point.rhs(0.,np.array(previous['state'])[:49],commands(np.array(previous['state'])))
    trim.speed = (target+previous['speed'])/2
    middle = walk(trim,previous,attempts,depth+1)
    attempts.append(dict(middle,continuation_seed=True))
    trim.speed = target
    return walk(trim,middle,attempts,depth+1)


def bootstrap(trim, origin, attempts):
    """Continue steering control to the low-speed bound, avoiding failed radial steps."""
    if abs(trim.direction[1]) < 1e-10:
        if trim.direction[0] < 0:
            raise RuntimeError('Brake-axis seed requires an interior peak search')
        previous = dict(state=origin.tolist(),radius=0.,boundary_kind='pedal_limit')
        trim.begin()
        equations = BoundaryEquations(trim,previous)
        equations.anchor = 10.
        y,_,_ = correct(equations.fun,equations.jac,equations.center,maxiter=100)
        previous.update(state=(y[:52]*trim.scale).tolist(),radius=float(y[52]*10))
        return direct(trim,previous)[0]
    z = origin.copy()
    radius = 0.
    for steer in [.75,1.4,trim.max_handwheel]:
        trim.begin()
        equations = BoundaryEquations(trim,dict(state=z.tolist(),radius=radius,boundary_kind='handwheel_limit'))
        equations.anchor = np.sign(trim.direction[1])*steer/trim.scale[50]
        try:
            y,_,_ = correct(equations.fun,equations.jac,equations.center,maxiter=100)
        except Exception as error:
            attempts.append(dict(stage='steering_seed',steer=steer,error=str(error)))
            if steer == trim.max_handwheel:
                raise
            continue
        z, radius = y[:52]*trim.scale, float(y[52]*10)
        f = trim.ray_residual(y)
        row = trim.describe(z,f,True)
        attempts.append(row)
        trim.point.rhs(0.,z[:49],commands(z))
        update_mode(trim.point)
    return direct(trim,dict(state=z.tolist(),radius=radius,boundary_kind='handwheel_limit'))[0]


def chain(job):
    system_path, speeds, angle, budget, output = job
    tick = time.perf_counter()
    system = System(Path(system_path))
    check_layout(system)
    direction = np.array([np.cos(np.deg2rad(angle)), np.sin(np.deg2rad(angle))])
    direction[abs(direction)<1e-12] = 0.
    previous = None
    origin = None
    history = []
    releases = []
    results = []
    report = dict(angle_degrees=angle, rays=results)
    try:
        for speed in speeds:
            start = time.perf_counter()
            attempts = []
            boundary = None
            method = 'cold_ray'
            if previous is not None and system._fmu is not None:
                candidates = []
                sessions = [(system,'direct')]
                if not previous['locked']:
                    alternate = copy.copy(system)
                    alternate._fmu = None
                    alternate._unpacked = None
                    alternate.initialize(start_values={'initialVel':speed})
                    sessions.append((alternate,'locked_enumeration'))
                for optimize in (False,True):
                    for session,label in sessions:
                        try:
                            seed = dict(previous,state=list(previous['state']))
                            if label == 'locked_enumeration':
                                seed['state'][41] = 0.
                            session.rhs(0.,np.array(seed['state'])[:49],commands(np.array(seed['state'])))
                            trim = DirectTrim(session,speed,budget)
                            trim.direction = direction
                            if label == 'locked_enumeration' and seed['state'][49] < 0:
                                trim.activate_brakes(np.array(seed['state']))
                            if optimize:
                                candidate = local_search(trim,seed,attempts,skip_direct=True)
                            else:
                                candidate = walk(trim,seed,attempts)
                            candidates.append((candidate,session,label if label != 'direct' or not optimize else 'nearby'))
                        except Exception as error:
                            attempts.append(dict(stage=label,optimization=optimize,error=str(error)))
                    if candidates:
                        break
                if candidates:
                    boundary,winner,method = max(candidates,key=lambda item:item[0]['radius'])
                    for session,_ in sessions:
                        if session is not winner:
                            session.close()
                    system = winner
                else:
                    for session,_ in sessions:
                        if session is not system:
                            session.close()
            if boundary is None:
                system.close()
                point = system.initialize(start_values={'initialVel':speed})
                try:
                    trim = DirectTrim(point,speed,budget)
                    guess = origin if origin is not None else np.r_[point.initial_state,.06,0.,0.]
                    origin, origin_row = trim.solve_point(guess,0.,0.)
                    if origin_row['accepted'] and speed == speeds[0]:
                        trim.direction = direction
                        try:
                            boundary = bootstrap(trim,origin,attempts)
                            method = 'control_seed'
                        except Exception as error:
                            attempts.append(dict(stage='control_seed',error=str(error)))
                finally:
                    if boundary is None:
                        system.close()
                if boundary is None and origin_row['accepted']:
                    ray = run_ray(system,speed,angle,origin,max(budget,20.),40.,continuation_radius=12.)
                    attempts.extend(ray['attempts'])
                    releases.extend(ray['release_states'])
                    boundary = ray['boundary']
                    method = 'cold_ray' if previous is None else 'independent_fallback'
                elif boundary is None:
                    attempts.append(dict(stage='origin',error='No accepted zero-acceleration origin'))
            releases.extend(a['state'] for a in attempts if a.get('equation_valid')
                            and a.get('locked') and not a.get('mode_valid') and 'state' in a)
            history.extend(a for a in attempts if 'state' in a)
            if boundary is not None and boundary.get('boundary_verified'):
                history.append(boundary)
                previous = boundary
                if system._fmu is None:
                    system.initialize(start_values={'initialVel':speed})
                    restore(system,dict(boundary=boundary,attempts=history,release_states=releases))
            else:
                previous = None
                system.close()
            row = dict(speed=speed, angle_degrees=angle, direction=direction.tolist(), boundary=boundary,
                       method=method, attempts=attempts, release_states=list(releases),
                       wall_s=time.perf_counter()-start)
            results.append(row)
            report['wall_s'] = time.perf_counter()-tick
            Path(output).write_text(json.dumps(report,indent=2)+'\n')
            print(json.dumps(dict(speed=speed,angle=angle,method=method,wall_s=row['wall_s'],
                                  verified=bool((boundary or {}).get('boundary_verified')))),flush=True)
    finally:
        system.close()
    report['wall_s'] = time.perf_counter()-tick
    Path(output).write_text(json.dumps(report,indent=2)+'\n')
    return report


def launch(payload):
    job, directory, index = payload
    path = directory/f'{index}-job.json'
    path.write_text(json.dumps(job))
    with (directory/f'{index}.log').open('w') as log:
        process = subprocess.run([sys.executable,__file__,'--worker',str(path)],stdout=log,stderr=log,
                                 env={**os.environ,'OPENBLAS_NUM_THREADS':'1'})
    result = json.loads(Path(job[-1]).read_text()) if Path(job[-1]).exists() else dict(rays=[])
    if process.returncode:
        result['worker_error'] = dict(returncode=process.returncode, log=str(directory/f'{index}.log'))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--system',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--speeds',type=float,nargs='+',default=[1.,2.5,5.,10.,15.,20.,25.,30.,35.,40.,41.,41.5])
    parser.add_argument('--angles',type=float,nargs='+',default=list(np.arange(0.,360.,22.5)))
    parser.add_argument('--workers',type=int,default=4)
    parser.add_argument('--budget',type=float,default=5.)
    args = parser.parse_args()
    if args.workers < 1 or min(args.speeds)<=0 or not np.all(np.isfinite(args.speeds+args.angles+[args.budget])) or args.budget<=0:
        parser.error('Finite angles, positive speeds/budget/workers required')
    args.output.mkdir(parents=True,exist_ok=False)
    for name in ['generate_ggv_direct.py','benchmark_ggv_direct.py','ggv_fold.py','benchmark_ggv_continuation.py']:
        (args.output/name).write_bytes(Path(__file__).with_name(name).read_bytes())
    jobs = [(str(args.system),args.speeds,a,args.budget,str(args.output/f'{i}-result.json')) for i,a in enumerate(args.angles)]
    tick = time.perf_counter()
    with ThreadPoolExecutor(max_workers=args.workers) as pool:
        chains = list(pool.map(launch,[(j,args.output,i) for i,j in enumerate(jobs)]))
    report = dict(wall_s=time.perf_counter()-tick,arguments={k:str(v) if isinstance(v,Path) else v for k,v in vars(args).items()},
                  source_sha256=hashlib.sha256((args.output/Path(__file__).name).read_bytes()).hexdigest(),
                  fmu_sha256=json.loads((args.system/'system.json').read_text())['files']['model.fmu'],
                  rays=[r for c in chains for r in c['rays']],chains=chains)
    report['requested_points'] = len(args.speeds)*len(args.angles)
    report['verified_points'] = sum(bool((r['boundary'] or {}).get('boundary_verified')) for r in report['rays'])
    report['unresolved_points'] = report['requested_points']-report['verified_points']
    (args.output/'report.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(dict(wall_s=report['wall_s'],verified=sum(bool((r['boundary'] or {}).get('boundary_verified')) for r in report['rays']),total=len(report['rays']))),flush=True)


if __name__ == '__main__':
    if len(sys.argv)>1 and sys.argv[1]=='--worker':
        chain(json.loads(Path(sys.argv[2]).read_text()))
    else:
        main()
