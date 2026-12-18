"""Refine an existing native GGV with curvature-guided angular midpoint solves.

Geometric errors are sampling heuristics, not certified envelope error bounds.
Reference slices guide placement only; endpoints always use the native solver.
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np


def point(row):
    b = row.get('boundary')
    return None if b is None else np.array([b['ax'], b['ay']], dtype=float)


def curvature(a, b, c):
    ab, bc, ac = b-a, c-b, c-a
    denominator = np.linalg.norm(ab)*np.linalg.norm(bc)*np.linalg.norm(ac)
    return 0. if denominator < 1e-12 else 2*abs(ab[0]*ac[1]-ab[1]*ac[0])/denominator


def polygon_turns(group):
    """Measure tangent changes only across three consecutive resolved vertices.

    Missing vertices break the polygon: never bridge them to infer a turn.
    Angles describe the sampled polygon, not curvature of the unknown boundary.
    """
    angles = sorted(group)
    turns = {}
    for i, angle in enumerate(angles):
        a, b, c = (point(group[angles[j % len(angles)]]) for j in (i-1,i,i+1))
        if a is None or b is None or c is None:
            continue
        incoming, outgoing = b-a, c-b
        lengths = np.linalg.norm(incoming), np.linalg.norm(outgoing)
        if min(lengths) < 1e-12:
            continue
        turn = np.arctan2(abs(incoming[0]*outgoing[1]-incoming[1]*outgoing[0]),
                          np.dot(incoming,outgoing))
        turns[angle] = dict(angle=angle, turn_deg=float(np.rad2deg(turn)),
                            curvature_per_acceleration=float(turn/(sum(lengths)/2)))
    return turns


def candidates(rays, speeds, error=.1, min_angle=2., max_angle=30., turn_angle=60.):
    """Rank cyclic intervals; never use feasible interior points as boundaries."""
    groups = {}
    for row in rays:
        groups.setdefault(row['speed'], {})[row['angle'] % 360] = row
    proposals = []
    for speed in speeds:
        group = groups.get(speed, {})
        angles = sorted(group)
        if len(angles) < 3:
            continue
        turns = polygon_turns(group)
        references = sorted((s for s in groups if s != speed), key=lambda s: abs(s-speed))
        for i, left in enumerate(angles):
            right = angles[(i+1) % len(angles)]
            width = (right-left) % 360
            if width/2 < min_angle:
                continue
            a, b = point(group[left]), point(group[right])
            reasons = []
            corner_vertices = [turns[v] for v in (left,right)
                               if v in turns and turns[v]['turn_deg'] > turn_angle]
            if corner_vertices:
                reasons.append('polygon_turn')
            estimate = 0.
            if a is None or b is None:
                reasons.append('unresolved_endpoint')
            else:
                chord = np.linalg.norm(b-a)
                for other in (point(group[angles[i-1]]), point(group[angles[(i+2) % len(angles)]])):
                    if other is not None:
                        estimate = max(estimate, curvature(other,a,b)*chord**2/8)
                if group[left]['status'] != group[right]['status']:
                    reasons.append('constraint_transition')
            # Compare normalized reference shape to its chord at this midpoint.
            # A coarser reference still contributes a local curvature estimate.
            reference_speed = None
            for ref_speed in references:
                ref = groups[ref_speed]
                if left not in ref or right not in ref:
                    continue
                ra, rb = point(ref[left]), point(ref[right])
                if ra is None or rb is None:
                    continue
                reference_speed = ref_speed
                scale = ((np.linalg.norm(a)+np.linalg.norm(b))/(np.linalg.norm(ra)+np.linalg.norm(rb))
                         if a is not None and b is not None else 1.)
                for angle, row in ref.items():
                    rp = point(row)
                    if rp is None:
                        continue
                    fraction = ((angle-left) % 360)/width
                    if 0 < fraction < 1:
                        estimate = max(estimate, scale*np.linalg.norm(rp-((1-fraction)*ra+fraction*rb)))
                ref_angles = sorted(ref)
                j, k = ref_angles.index(left), ref_angles.index(right)
                for angle in (ref_angles[j-1], ref_angles[(k+1) % len(ref_angles)]):
                    rp = point(ref[angle])
                    if rp is not None:
                        estimate = max(estimate, scale*curvature(rp,ra,rb)*np.linalg.norm(rb-ra)**2/8)
                break
            if estimate > error:
                reasons.append('estimated_chord_error')
            if width > max_angle:
                reasons.append('coverage')
            if not reasons:
                continue
            score = max(estimate/error, width/max_angle,
                        max((v['turn_deg']/turn_angle for v in corner_vertices),default=0.),
                        2. if 'constraint_transition' in reasons else 0.,
                        3. if 'unresolved_endpoint' in reasons else 0.)
            proposals.append(dict(speed=speed, angle=(left+width/2) % 360,
                                  interval=[left,right], width_deg=width,
                                  estimated_error=estimate, reference_speed=reference_speed,
                                  corner_vertices=corner_vertices,
                                  reasons=reasons, score=score))
    return sorted(proposals,key=lambda p: (-p['score'],-p['width_deg'],p['speed'],p['angle']))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('package',type=Path)
    parser.add_argument('report',type=Path)
    parser.add_argument('output',type=Path)
    parser.add_argument('--speeds',type=float,nargs='+',required=True)
    parser.add_argument('--error',type=float,default=.1,help='Estimated chord error in m/s²')
    parser.add_argument('--min-angle',type=float,default=2.)
    parser.add_argument('--max-angle',type=float,default=30.)
    parser.add_argument('--turn-angle',type=float,default=60.,
                        help='Polygon tangent change in degrees triggering refinement on both sides')
    parser.add_argument('--max-new',type=int,default=16)
    parser.add_argument('--workers',type=int,default=4)
    parser.add_argument('--budget',type=float,default=60.)
    parser.add_argument('--plan-only',action='store_true')
    args = parser.parse_args()
    if (not np.isfinite(args.speeds+[args.error,args.min_angle,args.max_angle,args.budget,args.turn_angle]).all()
            or min(args.speeds+[args.error,args.min_angle,args.max_angle,args.budget,args.turn_angle]) <= 0
            or args.max_new < 1 or args.workers < 1):
        parser.error('Finite positive sampling settings required')
    report = json.loads(args.report.read_text())
    prior_refinement_wall_s = report.get('angular_refinement_total_wall_s',
                                         report.get('angular_refinement_wall_s',0.))
    if not set(args.speeds).issubset({r['speed'] for r in report['rays']}):
        parser.error('Requested speeds must already exist in the input report')
    args.output.mkdir(parents=True,exist_ok=False)
    def propose():
        return candidates(report['rays'],args.speeds,args.error,args.min_angle,args.max_angle,args.turn_angle)
    plan = propose()
    (args.output/'plan.json').write_text(json.dumps(plan,indent=2))
    if args.plan_only:
        print(json.dumps(plan[:args.max_new],indent=2))
        return
    started = time.perf_counter()
    added = []
    def run(job):
        index, proposal = job
        path = args.output/f'ray_{index}.json'
        command = [sys.executable,str(Path(__file__).with_name('benchmark_native_ggv.py')),
                   str(args.package.resolve()),str(path.resolve()),'--worker',
                   '--speeds',str(proposal['speed']),'--angles',str(proposal['angle']),
                   '--budget',str(args.budget)]
        tick = time.perf_counter()
        with path.with_suffix('.log').open('w') as log:
            try:
                subprocess.run(command,stdout=log,stderr=subprocess.STDOUT,check=True,
                               env=dict(os.environ,OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1'),
                               timeout=args.budget+90)
                row = json.loads(path.read_text())
            except (subprocess.SubprocessError, OSError, ValueError) as exc:
                row = dict(speed=proposal['speed'],angle=proposal['angle'],boundary=None,
                           status='worker_failed',error=str(exc))
        row.update(process_wall_s=time.perf_counter()-tick, angular_refinement=proposal)
        return row
    with ThreadPoolExecutor(max_workers=args.workers) as pool:
        while len(added) < args.max_new:
            plan = propose()[:min(args.workers,args.max_new-len(added))]
            if not plan:
                break
            batch = list(pool.map(run,enumerate(plan,start=len(added))))
            report['rays'].extend(batch)
            added.extend(batch)
            elapsed = time.perf_counter()-started
            report.update(angular_refinement_wall_s=elapsed, angular_refinement_workers=args.workers,
                          angular_refinement_total_wall_s=prior_refinement_wall_s+elapsed,
                          angular_refinement_source=str(args.report.resolve()),
                          angular_refinement_settings=dict(speeds=args.speeds,error=args.error,
                              min_angle=args.min_angle,max_angle=args.max_angle,max_new=args.max_new,
                              turn_angle=args.turn_angle),
                          requested=len(report['rays']),
                          resolved_local_bounds=sum(r.get('boundary') is not None for r in report['rays']),
                          complete=all(r.get('boundary') is not None for r in report['rays']),
                          angular_refinement_pending=propose())
            (args.output/'report.json').write_text(json.dumps(report,indent=2))
            print(f"Added {len(added)} directions in {elapsed:.2f}s; "
                  f"{sum(r.get('boundary') is not None for r in added)} resolved",flush=True)
    # No eligible intervals is a useful outcome too.
    if not added:
        (args.output/'report.json').write_text(json.dumps(report,indent=2))


if __name__ == '__main__':
    main()
