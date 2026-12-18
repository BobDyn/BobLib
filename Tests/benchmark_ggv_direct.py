"""Experimental direct MBD boundary equations; no change to physical acceptance."""
from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import numpy as np
from benchmark_ggv_continuation import correct, restore, verify
from benchmark_python_ggv import System, commands, update_mode
from ggv_fold import DirectTrim, FoldEquations
from scipy.linalg import solve


class BoundaryEquations:
    """Close a ray with an active bound or zero radial component of its tangent."""

    def __init__(self, trim, boundary):
        self.trim = trim
        self.kind = boundary['boundary_kind']
        state = np.array(boundary['state'])
        old_speed = boundary.get('speed',trim.speed)
        ratio = trim.speed/old_speed
        state[[11,12,13,17,23,29,35,41,43]] *= ratio
        growth = ratio if self.kind == 'handwheel_limit' else 1/ratio
        state[[5,6,7,51]] *= growth
        radius = boundary['radius']*(ratio**2 if self.kind == 'handwheel_limit' else 1.)
        if self.kind == 'motor_speed_limit' and boundary.get('outputs',{}).get('vcu.P_req',0.) >= .999*trim.max_drive_power:
            state[49] = min(state[49],.4)
        self.center = np.r_[state/trim.scale, radius/10]
        self.gauge = 0
        if self.kind == 'local_stationary_maximum':
            j = trim.ray_jacobian(self.center)
            tangent = np.linalg.svd(j, full_matrices=True)[2][-1]
            self.gauge = int(np.argmax(abs(tangent[:-1])))
        self.index = 49 if self.kind in ('pedal_limit', 'power_request_limit') else 50
        self.anchor = self.center[self.index]
        if self.kind == 'pedal_limit':
            self.anchor = (1. if trim.direction[0] >= 0 else -1.)/trim.scale[49]
        elif self.kind == 'handwheel_limit':
            self.anchor = np.sign(trim.direction[1])*trim.max_handwheel/trim.scale[50]
        self.cache_y = None

    def evaluate(self, y):
        if self.cache_y is not None and np.array_equal(y, self.cache_y):
            return self.cache
        f, limits = self.trim.ray_constraints(y)
        j = None
        extra = np.zeros(53)
        tangent = None
        if self.kind == 'local_stationary_maximum':
            j = self.trim.ray_jacobian(y).copy()
            gauge = np.eye(53)[self.gauge]
            bordered = np.vstack([j, gauge])
            tangent = solve(bordered, np.r_[np.zeros(52), 1.])
            scalar = tangent[-1]
        elif self.kind == 'motor_speed_limit':
            scalar = limits[9]

        elif self.kind == 'normal_load_limit':
            index = int(np.argmin(limits[:4]))
            scalar = limits[index]

        elif self.kind == 'wheel_lock_limit':
            index = 4+int(np.argmin(limits[4:8]))
            scalar = limits[index]

        else:
            scalar = y[self.index]-self.anchor
            extra[self.index] = 1.
        self.cache_y = y.copy()
        self.cache = np.r_[f, scalar], j, extra, tangent
        return self.cache

    def fun(self, y):
        return self.evaluate(y)[0]

    def jac(self, y):
        _, j, extra, tangent = self.evaluate(y)
        if j is None:
            j = self.trim.ray_jacobian(y).copy()
            if self.kind in ('motor_speed_limit','normal_load_limit','wheel_lock_limit'):
                limits = self.trim.ray_constraints(y)[1]
                index = 9 if self.kind == 'motor_speed_limit' else (int(np.argmin(limits[:4]))
                        if self.kind == 'normal_load_limit' else 4+int(np.argmin(limits[4:8])))
                extra = self.trim._inequality_jacobian[index].copy()
        if tangent is not None:
            # Directional difference of J gives H*v without a full Hessian.
            h = 1e-3/max(1., np.linalg.norm(tangent))
            shifted = self.trim.ray_jacobian(y+h*tangent).copy()
            hv = (shifted-j)/h
            gauge = np.eye(53)[self.gauge]
            adjoint = solve(np.vstack([j, gauge]).T, np.eye(53)[-1])
            extra = -adjoint[:52] @ hv
        return np.vstack([j, extra])


def direct(trim, previous):
    trim.begin()
    equations = BoundaryEquations(trim, previous)
    if previous['boundary_kind'] == 'local_stationary_maximum':
        fold = FoldEquations(trim,equations.center)
        unknown,_,stats = correct(fold.fun,fold.jac,fold.center,maxiter=50)
        y = unknown[:53]
    else:
        y, _, stats = correct(equations.fun, equations.jac, equations.center, maxiter=50)
    f = trim.ray_residual(y)
    z = y[:52]*trim.scale
    row = trim.describe(z, f, True)
    row.update(radius=float(y[52]*10), boundary_kind=previous['boundary_kind'], boundary_verified=False)
    if not row['accepted'] or not 0. < row['radius'] < 40.:
        raise RuntimeError('Direct boundary violates physical/mode constraints')
    kind = row['boundary_kind']
    if kind == 'handwheel_limit' and abs(abs(z[50])-trim.max_handwheel)>1e-5:
        raise RuntimeError('Handwheel section is not at the operating bound')
    if kind == 'pedal_limit' and abs(abs(z[49])-1.)>1e-5:
        raise RuntimeError('Pedal section is not at the operating bound')
    if kind == 'motor_speed_limit' and abs(abs(row['outputs']['motor.motor.rpm'])-trim.max_motor_rpm)>.01:
        raise RuntimeError('RPM section is not at the operating bound')
    if kind == 'local_stationary_maximum':
        row['boundary_kind'] = 'stationary_candidate'
    elif kind == 'power_request_limit':
        row['boundary_kind'] = 'power_request_candidate'
    else:
        row['boundary_verified'] = True
    row = verify(trim, z, row)
    if not row['boundary_verified']:
        raise RuntimeError('Direct boundary failed local verification')
    trim.point.rhs(0., z[:49], commands(z))
    update_mode(trim.point)
    trim.begin()
    checked = trim.describe(z, trim.ray_residual(y), True)
    if not checked['accepted'] or checked['locked'] != row['locked']:
        raise RuntimeError('Event iteration invalidated boundary')
    return row, stats


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--system', type=Path, required=True)
    parser.add_argument('--report', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--from-speed', type=float, default=15.)
    parser.add_argument('--to-speed', type=float, default=16.)
    parser.add_argument('--angles', type=float, nargs='+', default=[0.,45.,90.,135.,180.,225.,270.,315.])
    args = parser.parse_args()
    source = json.loads(args.report.read_text())
    system = System(args.system)
    results = []
    for angle in args.angles:
        ray = next(r for r in source['rays'] if r['speed']==args.from_speed and r['angle_degrees']==angle)
        tick = time.perf_counter()
        row = dict(speed=args.to_speed, angle_degrees=angle)
        try:
            with system.initialize(start_values={'initialVel': args.from_speed}) as point:
                restore(point,ray)
                trim = DirectTrim(point,args.to_speed,20.)
                trim.direction = np.array(ray['direction'])
                boundary,stats = direct(trim,ray['boundary'])
                row.update(boundary=boundary, stats=stats)
        except Exception as error:
            row['error'] = str(error)
        row['wall_s'] = time.perf_counter()-tick
        results.append(row)
        args.output.write_text(json.dumps(results,indent=2)+'\n')
        print(json.dumps({k:v for k,v in row.items() if k not in ('boundary','stats')}),flush=True)


if __name__ == '__main__':
    main()
