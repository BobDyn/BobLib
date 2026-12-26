"""Re-solve unresolved native rays using prior continuous solutions as guesses.

The prior FMU is never loaded. Every recovered endpoint must pass native DAE
root, event and physical checks, plus a native local-boundary audit.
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
from benchmark_native_ggv import active_bound, control_bounds
from native_ggv_boundary import audited_peak
from native_trim import NativeTrim, solve_with_modes


def recover(package, prior, speed, angle, *, expected_mode=None):
    started=time.perf_counter()
    reference=next(r for r in prior['rays'] if r['speed']==speed
                   and r.get('angle',r.get('angle_degrees'))==angle)
    candidates=[a for a in reference.get('attempts',[]) if a.get('accepted') and 'state' in a]
    source=reference.get('boundary') or max(candidates,key=lambda a:np.hypot(a['ax'],a['ay']),default=None)
    report=dict(speed=speed,angle=angle,boundary=None,attempts=[],status='recovery_failed',
                seed_source=('Prior native continuous solution; native equations re-solved and audited'
                             if 'angle' in reference else
                             'Prior FMU continuous solution; native equations re-solved and audited'))
    try:
        if source is None:
            raise RuntimeError('No prior feasible continuous seed')
        # A seed supplies continuous guesses, not authority over the desired
        # native branch. Callers reconstructing a mapped native point specify
        # its mode; otherwise preserve the source branch by default.
        expected_mode = source.get('locked') if expected_mode is None else expected_mode
        report['expected_locked'] = expected_mode
        y=np.asarray(source['state'])
        spec=importlib.util.spec_from_file_location('native_runtime',package/'_runtime.py')
        module=importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        system=module.System(package,overrides={'initialVel':speed})
        if expected_mode is False:
            # Friction mode carries history. Replaying continuous branch points
            # through native event iteration establishes release before restart.
            replay=[a for a in reference.get('attempts',[]) if 'state' in a and
                    (a.get('equation_valid') or a.get('accepted') or
                     a.get('residual_max',float('inf')) < 1e-6)]
            for attempt in replay:
                state=np.asarray(attempt['state'])
                commands=[max(0,state[49]),max(0,-state[49]),state[50]]
                consistent=system.solve_consistent(x=state[:49],inputs=commands)
                for _ in range(2):
                    system.update_mode(0,consistent['x'],consistent['xdot'],consistent['z'],commands)
                    consistent=system.solve_consistent(x=consistent['x'],xdot=consistent['xdot'],
                                                       z=consistent['z'],inputs=commands)
            report['replayed_branch_points']=len(replay)
        u=[max(0,y[49]),max(0,-y[49]),y[50]]
        point=system.solve_consistent(x=y[:49],inputs=u)
        system.update_mode(0,point['x'],point['xdot'],point['z'],u)
        trim=NativeTrim(system,package,speed)
        seed=np.r_[point['x'],point['z'],point['xdot'][trim.free],y[-3:]]
        radius=float(np.hypot(source['ax'],source['ay']))
        direction=np.array([np.cos(np.deg2rad(angle)),np.sin(np.deg2rad(angle))])
        direction[abs(direction)<1e-12]=0.
        trim,candidate,row=solve_with_modes(trim,seed,*(radius*direction),package)
        row['stage']='native_recovery_root'
        report['attempts'].append(row)
        if not row['accepted']:
            raise RuntimeError('Prior continuous guess did not recover a physical native root')
        if expected_mode is not None and row['locked'] != expected_mode:
            raise RuntimeError('Native reconstruction changed the reference differential mode')
        report['best_feasible']=row
        kind=source.get('boundary_kind')
        report['prior_boundary_kind']=kind
        if kind in ('pedal_limit','power_request_limit','power_request_candidate'):
            inward=candidate.copy()
            inward[-3]=np.sign(candidate[-3])*min(.1,abs(candidate[-3]))
            boundary=active_bound(trim,inward,radius,direction,trim.size-3,
                                  float(np.sign(candidate[-3])),package,start_on_bound=True)
            report['status']='active_control_bound'
        elif kind=='handwheel_limit':
            boundary=active_bound(trim,candidate,radius,direction,trim.size-2,
                                  float(np.sign(candidate[-2])*np.deg2rad(120)),package)
            report['status']='active_control_bound'
        elif kind=='motor_speed_limit':
            if abs(abs(row['outputs']['motor.motor.rpm'])-trim.max_rpm)>1e-3:
                raise RuntimeError('Native root does not reach RPM constraint')
            checkpoint=system.frozen_checkpoint()
            checks=[]
            for offset in (-.025,.025):
                system.restore_frozen(checkpoint)
                _,_,check=solve_with_modes(trim,candidate,*((radius+offset)*direction),package)
                check['stage']='rpm_neighbor'
                report['attempts'].append(check)
                checks.append(check)
            outer=checks[1]
            if not (checks[0]['accepted'] and not outer['accepted']
                    and outer['residual_max']<1e-6 and outer['mode_valid']
                    and outer.get('post_event_residual_max',float('inf'))<1e-6
                    and outer.get('mode_before')==outer.get('mode_after')
                    and outer.get('state_reset_max')==0
                    and abs(outer['outputs']['motor.motor.rpm'])>trim.max_rpm+1e-3):
                raise RuntimeError('Native RPM boundary bracket failed')
            boundary=dict(row,radius=radius,boundary_kind='motor_speed_limit',
                          radius_bracket=[radius-.025,radius+.025])
            report['status']='operating_bound_bracket'
        else:
            if speed <= 5:
                try:
                    boundary=control_bounds(trim,candidate,radius,direction,package)
                    report['status']='active_control_bound'
                except (RuntimeError,ValueError):
                    boundary=audited_peak(trim,candidate,radius,direction,package)
                    report['status']='verified_local_peak'
            else:
                boundary=audited_peak(trim,candidate,radius,direction,package)
                report['status']='verified_local_peak'
        if expected_mode is not None and boundary['locked'] != expected_mode:
            raise RuntimeError('Recovered boundary changed the requested differential mode')
        report['boundary']=boundary
    except (RuntimeError,ValueError,KeyError) as exc:
        report['error']=str(exc)
    report['wall_s']=time.perf_counter()-started
    return report


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('package',type=Path)
    parser.add_argument('fresh_report',type=Path)
    parser.add_argument('prior_report',type=Path)
    parser.add_argument('output',type=Path)
    parser.add_argument('--workers',type=int,default=8)
    parser.add_argument('--worker',type=int)
    args=parser.parse_args()
    fresh=json.loads(args.fresh_report.read_text())
    if args.worker is not None:
        ray=fresh['rays'][args.worker]
        result=recover(args.package,json.loads(args.prior_report.read_text()),ray['speed'],ray['angle'])
        args.output.write_text(json.dumps(result,indent=2))
        return
    if args.workers<1:
        parser.error('Workers must be positive')
    args.output.mkdir(parents=True,exist_ok=False)
    jobs=[i for i,r in enumerate(fresh['rays']) if r.get('boundary') is None]
    started=time.perf_counter()
    def run(index):
        ray=fresh['rays'][index]
        path=args.output/f'ray_{index}.json'
        command=[sys.executable,__file__,str(args.package.resolve()),str(args.fresh_report.resolve()),
                 str(args.prior_report.resolve()),str(path.resolve()),'--worker',str(index)]
        tick=time.perf_counter()
        with (args.output/f'ray_{index}.log').open('w') as stream:
            try:
                subprocess.run(command,stdout=stream,stderr=subprocess.STDOUT,check=True,timeout=120,
                               env=dict(os.environ,OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1'))
                result=json.loads(path.read_text())
            except (subprocess.TimeoutExpired,subprocess.CalledProcessError) as exc:
                result=dict(speed=ray['speed'],angle=ray['angle'],status='recovery_worker_failed',
                            boundary=None,error=str(exc))
        result['process_wall_s']=time.perf_counter()-tick
        print(f"{ray['speed']:g} m/s, {ray['angle']:g} deg: {result['status']}",flush=True)
        return index,result
    with ThreadPoolExecutor(max_workers=args.workers) as pool:
        recovered=list(pool.map(run,jobs))
    recovery_wall=time.perf_counter()-started
    rows=list(fresh['rays'])
    for index,row in recovered:
        original=rows[index]
        known=[a for a in original.get('attempts',[]) if a.get('accepted') and a.get('speed')==original['speed']]
        known_radius=max((float(np.hypot(a['ax'],a['ay'])) for a in known),default=0.)
        if row.get('boundary') and row['boundary']['radius']+1e-5 < known_radius:
            row=dict(row,rejected_boundary=row['boundary'],boundary=None,status='recovery_failed',
                     error='Recovered local boundary lies inside a known feasible point')
        if row.get('boundary'):
            rows[index]=dict(row,fresh_attempt=original,
                             process_wall_s=original['process_wall_s']+row['process_wall_s'])
        else:
            rows[index]=dict(original,recovery_attempt=row)
    report=dict(fresh,rays=rows,fresh_wall_s=fresh['wall_s'],recovery_wall_s=recovery_wall,
                wall_s=fresh['wall_s']+recovery_wall,recovery_workers=args.workers,
                timing_note='Sum of fresh-generation and seeded-recovery batch wall times; excludes the time spent inspecting results between batches and prior seed production.',
                prior_seed_report=str(args.prior_report.resolve()),
                resolved_local_bounds=sum(r.get('boundary') is not None for r in rows),
                complete=all(r.get('boundary') is not None for r in rows))
    (args.output/'report.json').write_text(json.dumps(report,indent=2))
    print(json.dumps({k:report[k] for k in ['fresh_wall_s','recovery_wall_s','resolved_local_bounds','complete']}),flush=True)


if __name__=='__main__':
    main()
