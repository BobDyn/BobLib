"""Native DAE local transient reproducibility and timestep convergence checks.

Reconstructs each operating point with native equations and retains that same
instance's event state. Fixed-mode backward Euler rejects active events; failures
are explicit, not evidence of an invalid physical model. This checks local
constant-command behavior, not cold-start reachability or long-term stability.
"""
from __future__ import annotations

import tool_paths  # noqa: F401

# isort: split
import argparse
import hashlib
import json
import os
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import benchmark_native_ggv as ggv
import native_ggv_boundary as boundary
import numpy as np
import recover_native_ggv as recovery
from native_trim import solve_with_modes
from validate_native_operating_point import transient


def assess_pair(coarse, fine, target, *, rpm_boundary=False):
    """Keep numerical reproduction distinct from remaining inside operating limits."""
    if not all('final_acceleration' in c for c in (coarse,fine)):
        return dict(accepted=False,reproduced=False,classification='integration_failed')
    difference=float(np.linalg.norm(np.array(coarse['final_acceleration'])-fine['final_acceleration']))
    tolerance=.005*max(1.,np.linalg.norm(target))
    reproduced=bool(difference<=tolerance and
        np.linalg.norm(np.array(fine['initial_acceleration'])-target)<1e-4 and
        all(c.get('operating_point_consistent',c.get('acceleration_consistent',c['accepted'])) and
            c.get('load_bounds_respected',c['accepted']) for c in (coarse,fine)))
    accepted=bool(reproduced and all(c['accepted'] for c in (coarse,fine)))
    rpm_exit=bool(reproduced and rpm_boundary and
                  any(not c.get('rpm_bounds_respected',True) for c in (coarse,fine)))
    return dict(accepted=accepted,reproduced=reproduced,timestep_difference=difference,
                timestep_tolerance=tolerance,classification='reproduced_within_bounds' if accepted else
                'reproduced_rpm_boundary_exit' if rpm_exit else 'reproducibility_failed')


def validate(package, reference, prior, *, cold=False, duration_cap=.1,
             step_counts=(20,40,80,160),compare_evolving=False,comparison=None):
    saved=[]
    def capture(*args,**kwargs):
        trim,y,row=solve_with_modes(*args,**kwargs)
        if row['accepted']:
            saved.append((trim,y.copy(),dict(row),trim.s.frozen_checkpoint()))
            # Boundary auditing uses at most twelve neighbors after its center.
            # Do not retain every trim/dependency graph from cold continuation.
            del saved[:-32]
        return trim,y,row
    ggv.solve_with_modes=boundary.solve_with_modes=recovery.solve_with_modes=capture
    started=time.perf_counter()
    speed,angle=reference['speed'],reference['angle']
    result=dict(speed=speed,angle=angle,accepted=False,checks=[])
    metadata=json.loads((package/'system.json').read_text())
    result['model_fingerprint']=hashlib.sha256(json.dumps(metadata['sha256'],sort_keys=True).encode()).hexdigest()
    try:
        solved=(ggv.ray(package,speed,angle,180,.05) if cold else
                recovery.recover(package,prior,speed,angle,
                                 expected_mode=reference['boundary'].get('locked')))
        result['reconstruction_status']=solved['status']
        target=solved.get('boundary')
        if not target:
            raise RuntimeError('Native reconstruction failed: '+str(solved.get('error',solved.get('peak_error'))))
        original=reference['boundary']
        if 'locked' in original and target['locked'] != original['locked']:
            raise RuntimeError('Reconstruction differs from the mapped differential mode')
        radius_error=abs(np.hypot(target['ax'],target['ay'])-np.hypot(original['ax'],original['ay']))
        result['radius_difference']=float(radius_error)
        if radius_error>.05:
            raise RuntimeError('Reconstruction differs from mapped boundary by more than radial bracket tolerance')
        trim,y,row,checkpoint=next(q for q in reversed(saved)
            if abs(q[2]['ax']-target['ax'])+abs(q[2]['ay']-target['ay'])<1e-7)
        result['target']=[target['ax'],target['ay']]
        result['reconstructed_boundary']=target
        result['native_root_residual']=row['residual_max']
        rpm_boundary=(target.get('boundary_kind')=='motor_speed_limit' or
                      (reference['status']=='operating_bound_bracket' and
                       abs(row['outputs']['motor.motor.rpm'])>=trim.max_rpm-5))
        # Bound expected speed change to 5% for this local constant-command check.
        duration=min(duration_cap,.05*speed/max(abs(target['ax']),.01))
        if comparison is not None:
            old=comparison['reconstructed_boundary']
            previous=comparison['checks'][-1]
            names=sorted(old['outputs'])
            old_outputs=np.array([old['outputs'][n] for n in names])
            new_outputs=np.array([target['outputs'][n] for n in names])
            if (not previous['accepted'] or old['locked']!=target['locked'] or
                    comparison.get('model_fingerprint')!=result['model_fingerprint'] or
                    not np.allclose(old['state'],target['state'],rtol=1e-8,atol=1e-6) or
                    not np.allclose(old_outputs,new_outputs,rtol=1e-8,atol=1e-6) or
                    not np.isclose(previous['duration'],duration,rtol=1e-8,atol=1e-10) or
                    step_counts[0]!=2*round(duration/previous['step'])):
                raise RuntimeError('Saved comparison trace does not match the reconstructed point and step sequence')
            result['comparison_state_difference']=float(np.max(abs(np.array(old['state'])-target['state'])))
            result['comparison_outputs_difference']=float(np.max(abs(old_outputs-new_outputs)))
            result['checks'].append(dict(previous,reused_comparison_trace=True))
        for steps in step_counts:
            trim.s.restore_frozen(checkpoint)
            trim.ax,trim.ay=target['ax'],target['ay']
            trim.residual(y)
            try:
                check=transient(trim,y,duration=duration,step=duration/steps,
                                package=package,compare_evolving=compare_evolving)
            except (RuntimeError,ValueError) as exc:
                check=dict(accepted=False,error=str(exc),duration=duration,step=duration/steps)
            result['checks'].append(check)
            if len(result['checks']) >= 2:
                coarse,fine=result['checks'][-2:]
                result.update(assess_pair(coarse,fine,result['target'],rpm_boundary=rpm_boundary))
                if result['accepted'] or result['classification']=='reproduced_rpm_boundary_exit':
                    break
    except (RuntimeError,ValueError,StopIteration) as exc:
        result['error']=str(exc)
    result['wall_s']=time.perf_counter()-started
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('package',type=Path)
    parser.add_argument('report',type=Path)
    parser.add_argument('prior',type=Path)
    parser.add_argument('output',type=Path)
    parser.add_argument('--speeds',nargs='+',type=float)
    parser.add_argument('--angles',nargs='+',type=float)
    parser.add_argument('--workers',type=int,default=4)
    parser.add_argument('--timeout',type=float,default=360,
                        help='Wall-time limit per reconstruction/transient worker in seconds')
    parser.add_argument('--duration-cap',type=float,default=.1)
    parser.add_argument('--worker',type=int)
    parser.add_argument('--cold',action='store_true',help='Reconstruct from native cold continuation')
    parser.add_argument('--steps',nargs='+',type=int,default=[20,40,80,160])
    parser.add_argument('--compare-evolving',action='store_true')
    parser.add_argument('--reference-results',type=Path,
                        help='Reuse a completed trace only after matching its native state and timestep')
    args=parser.parse_args()
    if (args.workers<1 or not np.isfinite([args.duration_cap,args.timeout]).all() or
            args.duration_cap<=0 or args.timeout<=0):
        parser.error('Positive workers and finite positive duration required')
    if (len(args.steps)<(1 if args.reference_results else 2) or min(args.steps)<1 or
            any(b!=2*a for a,b in zip(args.steps[:-1],args.steps[1:],strict=True))):
        parser.error('Use positive doubling step counts; at least two without a saved comparison')
    source=json.loads(args.report.read_text())
    if args.worker is not None:
        ray=source['rays'][args.worker]
        comparison=None
        if args.reference_results:
            reference_results=json.loads(args.reference_results.read_text())
            comparison=next(r for r in reference_results['cases']
                            if (r['speed'],r['angle'])==(ray['speed'],ray['angle']))
            comparison=dict(comparison,model_fingerprint=comparison.get('model_fingerprint',
                            reference_results.get('model_fingerprint')))
        result=validate(args.package,ray,
                        json.loads(args.prior.read_text()),cold=args.cold,
                        duration_cap=args.duration_cap,step_counts=args.steps,
                        compare_evolving=args.compare_evolving,comparison=comparison)
        if args.reference_results:
            result['comparison_source']=str(args.reference_results.resolve())
        args.output.write_text(json.dumps(result,indent=2))
        return
    args.output.mkdir(parents=True,exist_ok=False)
    jobs=[i for i,r in enumerate(source['rays']) if r.get('boundary') and
          (args.speeds is None or r['speed'] in args.speeds) and
          (args.angles is None or r['angle'] in args.angles)]
    started=time.perf_counter()
    def run(index):
        output=args.output/f'case_{index}.json'
        command=[sys.executable,__file__,str(args.package.resolve()),str(args.report.resolve()),
                 str(args.prior.resolve()),str(output.resolve()),'--worker',str(index),
                 '--duration-cap',str(args.duration_cap)]
        if args.cold:
            command.append('--cold')
        command.extend(['--steps',*[str(n) for n in args.steps]])
        if args.compare_evolving:
            command.append('--compare-evolving')
        if args.reference_results:
            command.extend(['--reference-results',str(args.reference_results.resolve())])
        with output.with_suffix('.log').open('w') as stream:
            try:
                subprocess.run(command,stdout=stream,stderr=subprocess.STDOUT,check=True,timeout=args.timeout,
                               env=dict(os.environ,OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1'))
                result=json.loads(output.read_text())
                if not args.cold and not result.get('checks') and not result.get('accepted'):
                    first=result
                    cold_output=output.with_name(output.stem+'_cold.json')
                    cold_command=command.copy()
                    cold_command[5]=str(cold_output.resolve())
                    cold_command.append('--cold')
                    subprocess.run(cold_command,stdout=stream,stderr=subprocess.STDOUT,
                                   check=True,timeout=args.timeout,
                                   env=dict(os.environ,OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1'))
                    result=json.loads(cold_output.read_text())
                    result['warm_reconstruction_failure']=first
                    output.write_text(json.dumps(result,indent=2))
            except (subprocess.SubprocessError,OSError,ValueError) as exc:
                ray=source['rays'][index]
                result=dict(speed=ray['speed'],angle=ray['angle'],accepted=False,error=str(exc))
                if output.exists():
                    result['incomplete_attempt']=json.loads(output.read_text())
            output.write_text(json.dumps(result,indent=2))
        print(f"{result['speed']:g} m/s {result['angle']:g}°: {result['accepted']}",flush=True)
        return result
    with ThreadPoolExecutor(max_workers=args.workers) as pool:
        rows=list(pool.map(run,jobs))
    report=dict(wall_s=time.perf_counter()-started,workers=args.workers,
                accepted=sum(r['accepted'] for r in rows),requested=len(jobs),cases=rows,
                source=str(args.report.resolve()),scope=__doc__)
    (args.output/'report.json').write_text(json.dumps(report,indent=2))
    print(json.dumps({k:v for k,v in report.items() if k!='cases'}),flush=True)


if __name__=='__main__':
    main()
