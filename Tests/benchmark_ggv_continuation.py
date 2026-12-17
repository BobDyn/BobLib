"""Compare independent GGV rays with velocity predictor/corrector continuation.

Each angle is a separate process-safe chain. A common first slice bootstraps the
comparison; subsequent velocities use the previous boundary and discrete mode.
Newton solves impose a local control/operating-bound section, then SLSQP refines
interior peaks. All boundaries retain the original physical/local checks.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from benchmark_python_ggv import (
    GGVTrim,
    System,
    check_layout,
    commands,
    locked,
    run_ray,
    update_mode,
)
from scipy.linalg import lu_factor, lu_solve


def correct(fun, jac, seed, factor=None, tolerance=1e-7, maxiter=20, row_weights=None):
    """Damped modified Newton; refresh the factorization on poor contraction."""
    y = seed.copy()
    stats = dict(iterations=0, factorizations=0, linear_s=0.)
    weights = (1/np.maximum(np.linalg.norm(jac(y), axis=1), 1.)
               if row_weights is None else np.asarray(row_weights))
    for _iteration in range(maxiter):
        f = fun(y)
        norm = np.linalg.norm(f, np.inf)
        if norm < tolerance:
            return y, factor, stats
        merit = np.linalg.norm(f*weights)
        fresh = factor is None
        if fresh:
            factor = lu_factor(jac(y))
            stats['factorizations'] += 1
        started = time.perf_counter()
        step = lu_solve(factor, -f)
        stats['linear_s'] += time.perf_counter()-started
        accepted = False
        for alpha in (2.**-k for k in range(13)):
            candidate = y+alpha*step
            try:
                candidate_residual = fun(candidate)
                next_merit = np.linalg.norm(candidate_residual*weights)
            except TimeoutError:
                raise
            except Exception:
                continue
            if np.linalg.norm(candidate_residual, np.inf) < tolerance or next_merit < merit:
                y = candidate
                accepted = True
                if next_merit > .5*merit or alpha < 1:
                    factor = None
                break
        if not accepted:
            if fresh:
                raise RuntimeError('Newton line search did not reduce residual')
            factor = None
        stats['iterations'] += 1
    raise RuntimeError('Newton iteration limit')


def restore(point, ray):
    """Reconstruct mode history through FMI events; never copy hidden mode flags."""
    b = ray['boundary']
    if not b['locked']:
        releases = ray.get('release_states', [])
        for a in ray['attempts']:
            if 'state' in a and (a.get('equation_valid') or a['state'] in releases):
                z = np.array(a['state'])
                for _ in range(2):
                    point.rhs(0., z[:49], commands(z))
                    update_mode(point)
    z = np.array(b['state'])
    point.rhs(0., z[:49], commands(z))
    update_mode(point)
    if locked(point) != b['locked']:
        raise RuntimeError('Seed discrete mode does not match')


def verify(trim, z, row):
    kind = row['boundary_kind']
    if kind in ('stationary_candidate', 'power_request_candidate'):
        check = trim.check_local_maximum(z, row['radius'], allow_plateau=kind == 'power_request_candidate')
        row['local_maximum_check'] = check
        if check['verified']:
            row.update(boundary_verified=True, boundary_kind='power_request_limit'
                       if kind == 'power_request_candidate' else 'local_stationary_maximum')
    elif row['boundary_verified']:
        check = trim.check_active_bound(z, row['radius'], kind)
        row['active_bound_check'] = check
        row['boundary_verified'] = check['verified']
    return row


class Section:
    """53 equations: 52 MBD trim equations plus one local boundary section."""

    def __init__(self, trim, boundary):
        self.trim = trim
        self.kind = boundary['boundary_kind']
        self.index = (49 if self.kind in ('pedal_limit', 'power_request_limit')
                      or boundary['ax'] < -0.7*boundary['radius'] else 50)
        self.anchor = boundary['state'][self.index]/trim.scale[self.index]
        self.center = np.r_[np.array(boundary['state'])/trim.scale, boundary['radius']/10]
        self.normal = None
        if self.kind == 'local_stationary_maximum':
            self.normal = np.linalg.svd(trim.ray_jacobian(self.center), full_matrices=True)[2][-1]

    def fun(self, y):
        f, limits = self.trim.ray_constraints(y)
        extra = limits[9] if self.kind == 'motor_speed_limit' else y[self.index]-self.anchor
        if self.normal is not None:
            extra = self.normal @ (y-self.center)
        return np.r_[f, extra]

    def jac(self, y):
        j = self.trim.ray_jacobian(y)
        extra = np.zeros(53)
        if self.kind == 'motor_speed_limit':
            extra = self.trim._inequality_jacobian[9]
        else:
            extra[self.index] = 1.
        if self.normal is not None:
            extra = self.normal
        return np.vstack([j, extra])


def chain(job):
    system_path, seed_ray, speeds, budget, method = job
    started = time.perf_counter()
    system = System(Path(system_path))
    ray = seed_ray
    result = []
    point = system.initialize(start_values={'initialVel': ray['speed']})
    try:
        restore(point, ray)
        trim = GGVTrim(point, ray['speed'], budget)
        trim.direction = np.array(ray['direction'])
        for speed in speeds:
            tick = time.perf_counter()
            previous = ray['boundary']
            old_speed = trim.speed
            row = dict(speed=speed, angle_degrees=ray['angle_degrees'], method=method)
            rhs_stats = dict(calls=0, wall_s=0.)
            original_rhs = point.rhs

            def measured_rhs(*args, original_rhs=original_rhs, rhs_stats=rhs_stats, **kwargs):
                t = time.perf_counter()
                try:
                    return original_rhs(*args, **kwargs)
                finally:
                    rhs_stats['calls'] += 1
                    rhs_stats['wall_s'] += time.perf_counter()-t

            point.rhs = measured_rhs
            try:
                z = np.array(previous['state'])
                trim.begin()
                section = Section(trim, previous)
                center = np.r_[z/trim.scale, previous['radius']/10]
                factor = None
                predictor_s = 0.
                if method == 'predictor':
                    start_predict = time.perf_counter()
                    factor = lu_factor(section.jac(center))
                    h = .001
                    trim.speed = old_speed+h
                    plus = section.fun(center)
                    trim.speed = old_speed-h
                    minus = section.fun(center)
                    tangent = lu_solve(factor, -(plus-minus)/(2*h))
                    guess = center+(speed-old_speed)*tangent
                    predictor_s = time.perf_counter()-start_predict
                else:
                    guess = center
                trim.speed = speed
                trim._jacobian_point = None
                corrected, _, stats = correct(section.fun, section.jac, guess, factor)
                residual = trim.ray_residual(corrected)
                z = corrected[:52]*trim.scale
                candidate = trim.describe(z, residual, True)
                if not candidate['accepted']:
                    raise RuntimeError('Corrected section violates physical/mode constraints')
                correction_s = time.perf_counter()-tick
                z, boundary = trim.maximize(z, corrected[52]*10, trim.direction, 40.)
                boundary = verify(trim, z, boundary)
                if not boundary['boundary_verified']:
                    raise RuntimeError('Refined boundary failed local verification')
                # Check that FMI event iteration preserves the solved branch.
                point.rhs(0., z[:49], commands(z))
                update_mode(point)
                trim.begin()
                f = trim.ray_residual(np.r_[z/trim.scale, boundary['radius']/10])
                checked = trim.describe(z, f, True)
                if not checked['accepted'] or checked['locked'] != boundary['locked']:
                    raise RuntimeError('Event iteration invalidated continued boundary')
                ray = dict(speed=speed, angle_degrees=ray['angle_degrees'],
                           direction=trim.direction.tolist(), boundary=boundary,
                           attempts=ray['attempts']+[candidate, boundary],
                           release_states=ray.get('release_states', []))
                row.update(boundary=boundary, predictor_s=predictor_s, correction_s=correction_s,
                           newton=stats, fallback=False)
            except Exception as error:
                row['continuation_error'] = str(error)
                point.rhs = original_rhs
                point.close()
                # A failed continuation is not a physical limit. Rebuild this ray
                # by the same independent solver and count the full fallback cost.
                with system.initialize(start_values={'initialVel': speed}) as p:
                    origin_trim = GGVTrim(p, speed, budget)
                    origin, origin_row = origin_trim.solve_point(np.r_[p.initial_state, .06, 0., 0.], 0., 0.)
                if not origin_row['accepted']:
                    row.update(boundary=None, fallback=True, error='Fallback origin failed')
                    row['wall_s'] = time.perf_counter()-tick
                    result.append(row)
                    break
                ray = run_ray(system, speed, ray['angle_degrees'], origin, budget, 40., continuation_radius=12.)
                row.update(boundary=ray['boundary'], fallback=True)
                if not (ray['boundary'] or {}).get('boundary_verified'):
                    row['wall_s'] = time.perf_counter()-tick
                    result.append(row)
                    break
                point = system.initialize(start_values={'initialVel': speed})
                restore(point, ray)
                trim = GGVTrim(point, speed, budget)
                trim.direction = np.array(ray['direction'])
            finally:
                point.rhs = original_rhs if point._fmu is not None else point.rhs
            row.update(wall_s=time.perf_counter()-tick, continuation_rhs=rhs_stats)
            result.append(row)
    finally:
        point.close()
    return dict(angle_degrees=seed_ray['angle_degrees'], wall_s=time.perf_counter()-started, points=result, final_ray=ray)


def launch_job(payload):
    job, directory, index = payload
    job_path = directory/f'{index}-job.json'
    result_path = directory/f'{index}-result.json'
    job_path.write_text(json.dumps(job))
    with (directory/f'{index}.log').open('w') as log:
        subprocess.run([sys.executable, __file__, '--worker', str(job_path), str(result_path)],
                       stdout=log, stderr=log, check=True)
    return json.loads(result_path.read_text())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--system', type=Path, required=True)
    parser.add_argument('--seed-report', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--speeds', type=float, nargs='+', default=[15., 16., 17.])
    parser.add_argument('--angles', type=float, nargs='+', default=list(np.arange(0., 360., 45.)))
    parser.add_argument('--workers', type=int, default=2)
    parser.add_argument('--budget', type=float, default=20.)
    parser.add_argument('--baseline', action='store_true', help='Measure fresh independent rays at target speeds')
    args = parser.parse_args()
    if len(args.speeds) < 2 or not np.all(np.isfinite(args.speeds)) or min(args.speeds) <= 0:
        parser.error('Provide at least two finite positive speeds')
    if not np.all(np.isfinite(args.angles)) or args.workers < 1 or not np.isfinite(args.budget) or args.budget <= 0:
        parser.error('Angles must be finite; workers and budget must be positive')
    args.output.mkdir(parents=True, exist_ok=False)
    (args.output/'source.py').write_bytes(Path(__file__).read_bytes())
    source = json.loads(args.seed_report.read_bytes())
    system = System(args.system)
    check_layout(system)
    if source['fmu_sha256'] != system.metadata['files']['model.fmu']:
        raise ValueError('Seed binary mismatch')
    seeds = [next(r for r in source['rays'] if r['speed'] == args.speeds[0]
                  and r['angle_degrees'] == a) for a in args.angles]
    if not all((r['boundary'] or {}).get('boundary_verified') for r in seeds):
        raise ValueError('All seed boundaries must be verified')
    report = dict(arguments={k:str(v) if isinstance(v, Path) else v for k,v in vars(args).items()},
                  source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                  fmu_sha256=source['fmu_sha256'], seed_report_sha256=hashlib.sha256(args.seed_report.read_bytes()).hexdigest(),
                  seed_recorded_ray_s=sum(r['wall_s'] for r in seeds), runs=[])

    def save():
        (args.output/'report.json').write_text(json.dumps(report, indent=2)+'\n')

    if args.baseline:
        tick = time.perf_counter()
        rays = []
        origin = next(np.array(o['state']) for o in source['origins'] if o.get('accepted') and o['speed']==args.speeds[0])
        for speed in args.speeds[1:]:
            with system.initialize(start_values={'initialVel':speed}) as p:
                trim = GGVTrim(p,speed,args.budget)
                origin, row = trim.solve_point(origin,0.,0.)
                if not row['accepted']:
                    raise RuntimeError('Baseline origin failed')
            for angle in args.angles:
                ray = run_ray(system,speed,angle,origin,args.budget,40.,continuation_radius=12.)
                rays.append(ray)
                print(json.dumps(dict(method='baseline',speed=speed,angle=angle,wall_s=ray['wall_s'],
                                      verified=(ray['boundary'] or {}).get('boundary_verified'))),flush=True)
        report['baseline']=dict(wall_s=time.perf_counter()-tick,rays=rays)
        save()
    for method, workers in [('warm',1), ('predictor',1), ('predictor',args.workers)]:
        tick = time.perf_counter()
        jobs = [(str(args.system), r, args.speeds[1:], args.budget, method) for r in seeds]
        if workers == 1:
            chains = [chain(j) for j in jobs]
        else:
            directory = args.output/f'{method}-{workers}-workers'
            directory.mkdir()
            with ThreadPoolExecutor(max_workers=workers) as pool:
                chains = list(pool.map(launch_job, [(j, directory, i) for i,j in enumerate(jobs)]))
        run = dict(method=method, workers=workers, wall_s=time.perf_counter()-tick, chains=chains)
        report['runs'].append(run)
        save()
        print(json.dumps({k:v for k,v in run.items() if k!='chains'}),flush=True)
    save()


if __name__ == '__main__':
    if len(sys.argv) > 1 and sys.argv[1] == '--worker':
        Path(sys.argv[3]).write_text(json.dumps(chain(json.loads(Path(sys.argv[2]).read_text()))))
    else:
        main()
