"""Amortize native initialization while starting every ray from frozen initial arrays.

This fixed-vehicle residual benchmark is not an integrator checkpoint facility.
A worker owns one system with an immutable initialVel configuration. Every ray
restores the initial frozen arrays and reevaluates the full native residual.
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import time
from collections import defaultdict
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from benchmark_native_ggv import load_system, ray


def batches(jobs, workers):
    by_seed = defaultdict(list)
    for job in jobs:
        by_seed[min(job[1], 15.)].append(job)
    # At least one process per initialization configuration; the supervisor
    # limits simultaneous processes when there are fewer worker slots.
    allocation = {seed: 1 for seed in by_seed}
    while sum(allocation.values()) < min(workers, len(jobs)):
        available = [s for s in by_seed if allocation[s] < len(by_seed[s])]
        if not available:
            break
        seed = max(available, key=lambda s: len(by_seed[s])/allocation[s])
        allocation[seed] += 1
    return [group[i::allocation[seed]] for seed, group in by_seed.items()
            for i in range(allocation[seed])]


def run_batch(package, output, jobs, budget, tolerance):
    started = time.perf_counter()
    system = load_system(package, min(jobs[0][1], 15.))
    checkpoint = system.frozen_checkpoint()
    initialization_s = time.perf_counter()-started
    for index, speed, angle in jobs:
        result = ray(package, speed, angle, budget, tolerance,
                     system=system, checkpoint=checkpoint)
        result['process_reused'] = True
        result['process_wall_s'] = result['wall_s']
        result['timing_note'] = 'Per-ray time excludes shared startup/initialization; batch and map wall times include both.'
        target = output/f'ray_{index}.json'
        temporary = target.with_suffix('.tmp')
        temporary.write_text(json.dumps(result, indent=2))
        temporary.replace(target)
        print(f'{speed:g} m/s {angle:g}°: {result["status"]}', flush=True)
    return dict(initialization_s=initialization_s, wall_s=time.perf_counter()-started,
                indices=[j[0] for j in jobs])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('package', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--speeds', nargs='+', type=float,
                        default=[5,10,15,20,25,30,35,40,41,41.5])
    parser.add_argument('--angles', nargs='+', type=float, default=list(np.arange(0,360,22.5)))
    parser.add_argument('--workers', type=int, default=8)
    parser.add_argument('--budget', type=float, default=180)
    parser.add_argument('--tolerance', type=float, default=.05)
    parser.add_argument('--batch', type=Path)
    args = parser.parse_args()
    if (args.workers<1 or not np.isfinite(args.speeds+args.angles+[args.budget,args.tolerance]).all()
            or min(args.speeds)<=0 or args.budget<=0 or args.tolerance<=0):
        parser.error('Use positive finite speeds, budget, tolerance and workers')
    if args.batch:
        result = run_batch(args.package, args.output, json.loads(args.batch.read_text()),
                           args.budget, args.tolerance)
        args.batch.with_suffix('.result.json').write_text(json.dumps(result, indent=2))
        return
    args.output.mkdir(parents=True, exist_ok=False)
    jobs = [(i,v,a) for i,(v,a) in enumerate((v,a) for v in args.speeds for a in args.angles)]
    groups = batches(jobs, args.workers)
    started = time.perf_counter()
    def run(item):
        index, group = item
        path = args.output/f'batch_{index}.json'
        path.write_text(json.dumps(group))
        command = [sys.executable, __file__, str(args.package.resolve()), str(args.output.resolve()),
                   '--batch', str(path.resolve()), '--budget', str(args.budget),
                   '--tolerance', str(args.tolerance)]
        with path.with_suffix('.log').open('w') as stream:
            try:
                subprocess.run(command, check=True, stdout=stream, stderr=subprocess.STDOUT,
                               timeout=len(group)*args.budget+90,
                               env=dict(os.environ, OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1'))
                return json.loads(path.with_suffix('.result.json').read_text())
            except subprocess.SubprocessError as exc:
                return dict(indices=[j[0] for j in group], error=str(exc))
    with ThreadPoolExecutor(max_workers=args.workers) as pool:
        timings = list(pool.map(run, enumerate(groups)))
    rows = []
    for index, speed, angle in jobs:
        path = args.output/f'ray_{index}.json'
        rows.append(json.loads(path.read_text()) if path.exists() else dict(
            speed=speed, angle=angle, status='batch_worker_failed', boundary=None))
    report = dict(wall_s=time.perf_counter()-started, workers=args.workers,
                  requested=len(jobs), resolved_local_bounds=sum(r.get('boundary') is not None for r in rows),
                  complete=all(r.get('boundary') is not None for r in rows), rays=rows,
                  batches=timings, package_metadata=json.loads((args.package/'system.json').read_text()),
                  note='Includes process startup and native initialization; every ray resets frozen initial arrays. Excludes compilation and transient validation.')
    (args.output/'report.json').write_text(json.dumps(report, indent=2))
    print(json.dumps({k:v for k,v in report.items() if k not in ('rays','package_metadata')}), flush=True)


if __name__ == '__main__':
    main()
