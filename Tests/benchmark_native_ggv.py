"""Cold native-DAE radial continuation benchmark with explicit unresolved gaps.

A converged infeasible root brackets a local operating bound. A failed Newton
solve does not establish a tire-force maximum; those endpoints remain unresolved.
"""
from __future__ import annotations

import tool_paths  # noqa: F401

# isort: split
import argparse
import importlib.util
import json
import os
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from native_ggv_boundary import audited_peak
from native_trim import NativeTrim, solve_with_modes
from scipy.sparse import bmat, csc_matrix, diags
from scipy.sparse.linalg import splu


def active_bound(trim, seed, radius, direction, index, target, package, *, start_on_bound=False):
    """Solve F(y,r)=0 and a fixed control bound as one sparse bordered system."""
    point = np.r_[seed, radius]
    if start_on_bound:
        # A saturated actuator has no incremental authority. Fix its command
        # before Newton iteration; radius supplies the missing degree of freedom.
        point[index] = target
    def fun(p):
        trim.ax, trim.ay = p[-1]*direction
        return np.r_[trim.residual(p[:-1]), p[index]-target]
    for _ in range(12):
        residual = fun(point)
        if max(abs(residual)) < 1e-6:
            break
        jac = trim.jacobian(point[:-1], residual[:-1])
        shifted = point.copy()
        shifted[-1] += 1e-5
        dr = (fun(shifted)[:-1]-residual[:-1])/1e-5
        bound = np.zeros(trim.size)
        bound[index] = 1
        matrix = bmat([[jac, csc_matrix(dr[:,None])],
                       [csc_matrix(bound[None,:]), csc_matrix((1,1))]], format='csc')
        scale = 1/np.maximum(1,abs(matrix).max(axis=1).toarray().ravel())
        factor = splu((diags(scale)@matrix).tocsc())
        step = factor.solve(-scale*residual)
        for alpha in (1,.5,.25,.125,.0625):
            trial = point+alpha*step
            if np.linalg.norm(scale*fun(trial)) < np.linalg.norm(scale*residual):
                point = trial
                break
        else:
            raise RuntimeError('Active-bound line search failed')
    if max(abs(fun(point))) >= 1e-6 or point[-1] <= 0:
        raise RuntimeError('Active-bound equations did not converge')
    newtrim, candidate, row = solve_with_modes(trim,point[:-1],*(point[-1]*direction),package)
    if not row['accepted'] or abs(candidate[index]-target) > 1e-5:
        raise RuntimeError('Active bound failed event/physical validation')
    # Inward continuation must remain feasible; no global optimality claim.
    checkpoint = trim.s.frozen_checkpoint()
    inward_seed = candidate.copy()
    inward_seed[index] = seed[index] if index == trim.size-3 else candidate[index]*.999
    _, _, inward = solve_with_modes(newtrim,inward_seed,*(point[-1]*.999*direction),package)
    trim.s.restore_frozen(checkpoint)
    newtrim.ax, newtrim.ay = point[-1]*direction
    newtrim.residual(candidate)
    if not inward['accepted']:
        raise RuntimeError('Active bound failed inward verification')
    row.update(radius=float(point[-1]), bound_index=index, bound_target=target,
               inward_verification=inward)
    return row


def control_bounds(trim, seed, radius, direction, package):
    """Test nearby control limits without assuming the failed radial solve is a fold."""
    checkpoint = trim.s.frozen_checkpoint()
    # Straight running can require a small steering offset. Its sign must not
    # select the wrong full-lock target for a requested turn. Try the requested
    # direction first; retain the opposite candidate for countersteering roots.
    steering_limit = float(np.sign(direction[1]) or np.sign(seed[-2]) or 1)*np.deg2rad(120)
    limits = [(trim.size-3, float(np.sign(seed[-3]) or 1)),
              (trim.size-2, steering_limit), (trim.size-2, -steering_limit)]
    limits.sort(key=lambda pair: abs(seed[pair[0]]/pair[1]), reverse=True)
    errors = []
    for index, target in limits:
        for on_bound in (False, True) if index == trim.size-3 else (False,):
            trim.s.restore_frozen(checkpoint)
            trim.ax,trim.ay = radius*np.asarray(direction)
            trim.residual(seed)
            try:
                row = active_bound(trim,seed,radius,direction,index,target,package,
                                   start_on_bound=on_bound)
                if row['radius'] < radius-1e-5:
                    raise RuntimeError('Control boundary is inside known feasible radius')
                row['boundary_kind'] = 'pedal_limit' if index == trim.size-3 else 'handwheel_limit'
                return row
            except (RuntimeError,ValueError) as exc:
                errors.append(str(exc))
    trim.s.restore_frozen(checkpoint)
    trim.ax,trim.ay = radius*np.asarray(direction)
    trim.residual(seed)
    raise RuntimeError('Control-bound candidates failed: '+ '; '.join(errors))


def load_system(package, seed_speed):
    spec = importlib.util.spec_from_file_location('native_runtime', package / '_runtime.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.System(package, overrides={'initialVel': seed_speed})


def ray(package, speed, angle, budget, tolerance, *, system=None, checkpoint=None):
    started = time.perf_counter()
    seed_speed = min(speed, 15.)
    if system is None:
        if checkpoint is not None:
            raise ValueError('A checkpoint requires its owning native system')
        system = load_system(package, seed_speed)
    else:
        if checkpoint is None or system.read(['initialVel'])['initialVel'] != seed_speed:
            raise ValueError('Reused system must have the same initial-velocity configuration')
        system.restore_frozen(checkpoint)
        system.residual(0, system.initial_state, system.initial_derivative,
                        system.initial_algebraic)
    trim = NativeTrim(system, package, seed_speed)
    direction = np.array([np.cos(np.deg2rad(angle)), np.sin(np.deg2rad(angle))])
    direction[abs(direction) < 1e-12] = 0
    # Acceleration sign does not determine power sign: drag can require
    # positive drive power even at a negative longitudinal acceleration.
    initial_radius = min(1., .1*speed**2/max(abs(direction[1]), 1e-6)) if direction[0] < 0 else 0.
    pristine = system.frozen_checkpoint()
    attempts = []
    if speed > seed_speed:
        seed = trim.seed()
        old_speed = seed_speed
        speeds = [seed_speed, *np.arange(seed_speed+5, speed, 5), speed]
        for next_speed in speeds:
            ratio = next_speed/old_speed
            seed[[11,12,13,17,23,29,35,41,43]] *= ratio
            seed[[5,6,7]] /= ratio
            seed[-1] /= ratio
            trim.speed = next_speed
            trim, seed, origin = solve_with_modes(trim, seed, 0, 0, package)
            origin['stage'] = 'velocity_seed'
            attempts.append(origin)
            if not origin['accepted']:
                break
            old_speed = next_speed
        initial_radius = 0.
    else:
        for braking in (bool(direction[0] < 0), bool(direction[0] >= 0)):
            system.restore_frozen(pristine)
            system.residual(0, system.initial_state, system.initial_derivative,
                            system.initial_algebraic)
            trim = NativeTrim(system, package, speed)
            seed = trim.seed(braking=braking)
            trim, seed, origin = solve_with_modes(trim, seed, *(initial_radius*direction), package)
            origin['seed_braking'] = braking
            origin['stage'] = 'origin'
            attempts.append(origin)
            if origin['accepted']:
                break
    report = dict(speed=speed, angle=angle, attempts=attempts, boundary=None,
                  status='origin_failed', initialization_and_seed_s=time.perf_counter()-started)
    if not origin['accepted']:
        report['wall_s'] = time.perf_counter()-started
        return report
    if speed <= 5 and direction[0] > 0 and direction[0] >= abs(direction[1])-1e-12:
        # Longitudinally dominated low-speed drive can be actuator-limited. Solve the
        # bordered control constraint from the native straight-running seed
        # before radial continuation can follow a different friction branch.
        origin_checkpoint = system.frozen_checkpoint()
        try:
            boundary = control_bounds(trim, seed, initial_radius, direction, package)
            report.update(status='active_control_bound', boundary=boundary,
                          best_feasible=boundary, wall_s=time.perf_counter()-started,
                          startup_control_bound=True)
            return report
        except (RuntimeError, ValueError) as exc:
            report['startup_control_bound_error'] = str(exc)
            system.restore_frozen(origin_checkpoint)
            trim.residual(seed)
    lower, upper = initial_radius, None
    step = min(2., .15*speed**2/max(abs(direction[1]), 1e-6))
    best = origin
    checkpoint = system.frozen_checkpoint()
    upper_physical = False
    branch_retries = 0
    early_peak_tried = False
    while time.perf_counter()-started < budget:
        radius = lower + step if upper is None else (lower+upper)/2
        if radius > 40:
            report['status'] = 'search_cap'
            break
        system.restore_frozen(checkpoint)
        trim.residual(seed)
        candidate_trim, candidate, row = solve_with_modes(
            trim, seed, *(radius*direction), package)
        row['radius'] = radius
        attempts.append(row)
        if (not row['accepted'] and direction[0] < 0 and seed[-3] > 0
                and branch_retries < 2):
            branch_retries += 1
            system.restore_frozen(checkpoint)
            x = seed[:49].copy()
            x[48] = -1.
            commands = [0., .02, seed[-2]]
            try:
                consistent = system.solve_consistent(x=x, inputs=commands)
                system.update_mode(0, consistent['x'], consistent['xdot'], consistent['z'], commands)
                alternate = NativeTrim(system,package,speed)
                alternate_seed = np.r_[consistent['x'],consistent['z'],
                                       consistent['xdot'][alternate.free],-.02,seed[-2],seed[-1]]
                alternative_trim, alternative, retry = solve_with_modes(
                    alternate,alternate_seed,*(radius*direction),package)
                retry.update(stage='power_branch_retry',radius=radius)
                attempts.append(retry)
                if retry['accepted']:
                    candidate_trim,candidate,row = alternative_trim,alternative,retry
            except (RuntimeError,ValueError) as exc:
                report.setdefault('branch_seed_errors',[]).append(str(exc))
        if row['accepted']:
            lower, best, seed, trim = radius, row, candidate, candidate_trim
            checkpoint = system.frozen_checkpoint()
            step = min(4., step*1.5)
        else:
            upper = radius
            # Only a converged, stable-mode root outside operating constraints
            # supplies physical evidence for a local bracket.
            upper_physical = bool(row['residual_max'] < 1e-6 and row['mode_valid']
                                  and row.get('mode_before') == row.get('mode_after')
                                  and row.get('state_reset_max') == 0
                                  and row.get('post_event_residual_max', float('inf')) < 1e-6)
        if (upper is not None and (upper-lower <= tolerance or
                (upper-lower <= .5 and not early_peak_tried))) or (row['accepted'] and
                (abs(seed[-3]) > .95 or abs(seed[-2]) > .95*np.deg2rad(120))):
            system.restore_frozen(checkpoint)
            trim.ax, trim.ay = lower*direction
            trim.residual(seed)
            index = None
            if abs(seed[-3]) > .95 or direction[0] > .999:
                index, target = trim.size-3, float(np.sign(seed[-3]))
            elif abs(seed[-2]) > .95*np.deg2rad(120):
                index, target = trim.size-2, float(np.sign(seed[-2])*np.deg2rad(120))
            elif upper is not None and direction[0] > 0 and seed[-3] > 0:
                # Power limiting can remove pedal authority below full command.
                # Test the fixed-command bordered system before attempting a
                # smooth tire-force fold with a singular pedal column.
                index, target = trim.size-3, 1.
            if index is not None:
                try:
                    if speed <= 5:
                        boundary = control_bounds(trim,seed,lower,direction,package)
                    else:
                        boundary = active_bound(trim,seed,lower,direction,index,target,package,
                                                start_on_bound=index == trim.size-3 and target > 0)
                    report.update(status='active_control_bound', boundary=boundary,
                                  best_feasible=boundary, wall_s=time.perf_counter()-started)
                    return report
                except (RuntimeError, ValueError) as exc:
                    report['active_bound_error'] = str(exc)
            if upper is None:
                continue
            if not upper_physical:
                system.restore_frozen(checkpoint)
                trim.ax, trim.ay = lower*direction
                trim.residual(seed)
                try:
                    early_peak_tried = True
                    boundary = audited_peak(trim,seed,lower,direction,package)
                    report.update(status='verified_local_peak', boundary=boundary,
                                  best_feasible=boundary, wall_s=time.perf_counter()-started)
                    return report
                except (RuntimeError, ValueError) as exc:
                    report['peak_error'] = str(exc)
            if upper-lower > tolerance:
                continue
            report['status'] = 'operating_bound_bracket' if upper_physical else 'unresolved_solver_limit'
            break
    else:
        report['status'] = 'budget_exhausted'
    report.update(best_feasible=best, radius_lower=lower, radius_upper=upper,
                  bracket_width=None if upper is None else upper-lower,
                  wall_s=time.perf_counter()-started)
    if report['status'] == 'operating_bound_bracket':
        report['boundary'] = best
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('package', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--speeds', type=float, nargs='+', default=[1,2.5,5,10,15,20,25,30,35,40,41,41.5])
    parser.add_argument('--angles', type=float, nargs='+', default=list(np.arange(0,360,22.5)))
    parser.add_argument('--workers', type=int, default=4)
    parser.add_argument('--budget', type=float, default=40)
    parser.add_argument('--tolerance', type=float, default=.05)
    parser.add_argument('--worker', action='store_true')
    args = parser.parse_args()
    if (not np.isfinite(args.speeds+args.angles+[args.budget,args.tolerance]).all()
            or min(args.speeds) <= 0 or args.budget <= 0 or args.tolerance <= 0 or args.workers < 1):
        parser.error('Positive finite speeds, budget, tolerance and workers required')
    if args.worker:
        result = ray(args.package, args.speeds[0], args.angles[0], args.budget, args.tolerance)
        args.output.write_text(json.dumps(result, indent=2))
        return
    args.output.mkdir(parents=True, exist_ok=False)
    started = time.perf_counter()
    jobs = [(i,v,a) for i,(v,a) in enumerate((v,a) for v in args.speeds for a in args.angles)]
    def run(job):
        i,v,a = job
        output = args.output / f'ray_{i}.json'
        command = [sys.executable, __file__, str(args.package.resolve()), str(output.resolve()),
                   '--worker','--speeds',str(v),'--angles',str(a),'--budget',str(args.budget),
                   '--tolerance',str(args.tolerance)]
        tick = time.perf_counter()
        with (args.output / f'ray_{i}.log').open('w') as log:
            try:
                proc = subprocess.run(command, stdout=log, stderr=subprocess.STDOUT,
                                      env=dict(os.environ, OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1'),
                                      timeout=args.budget+90)
                if proc.returncode:
                    raise RuntimeError(f'Worker exit {proc.returncode}')
                result = json.loads(output.read_text())
            except (RuntimeError, subprocess.TimeoutExpired) as exc:
                result = dict(speed=v, angle=a, status='worker_failed', error=str(exc), boundary=None)
        result['process_wall_s'] = time.perf_counter()-tick
        print(f"v={v:g}, angle={a:g}: {result['status']} ({result['process_wall_s']:.2f}s)", flush=True)
        return result
    with ThreadPoolExecutor(max_workers=args.workers) as pool:
        rows = list(pool.map(run,jobs))
    result = dict(wall_s=time.perf_counter()-started, workers=args.workers, requested=len(jobs),
                  resolved_local_bounds=sum(r['boundary'] is not None for r in rows),
                  complete=all(r['boundary'] is not None for r in rows), rays=rows,
                  package_metadata=json.loads((args.package/'system.json').read_text()),
                  note='Control bounds and two-neighbor audited local peaks; no global optimality or transient validation. Includes cold worker startup and seeds; excludes compilation.')
    (args.output/'report.json').write_text(json.dumps(result,indent=2))
    print(json.dumps({k:v for k,v in result.items() if k not in ('rays','package_metadata')}), flush=True)


if __name__ == '__main__':
    main()
