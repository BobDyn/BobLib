"""Sparse native-DAE ray sections and stationary-radius equations."""
from __future__ import annotations

import time

import numpy as np
from benchmark_native_operating_points import solve_with_modes
from scipy.sparse import bmat, csc_matrix, diags, vstack
from scipy.sparse.linalg import splu


def correct(fun, jac, initial, maxiter=25, tolerance=1e-7, reuse=3):
    y = initial.copy()
    factor = None
    age = 0
    for iteration in range(maxiter):
        f = fun(y)
        if np.max(abs(f)) < tolerance:
            return y, iteration
        if factor is None:
            matrix = jac(y)
            weights = 1 / np.maximum(1., abs(matrix).max(axis=1).toarray().ravel())
            factor = splu((diags(weights) @ matrix).tocsc())
            age = 0
        step = factor.solve(-weights*f)
        merit = np.linalg.norm(weights*f)
        for alpha in (1., .5, .25, .125, .0625, .03125, .015625):
            trial = y + alpha*step
            trial_merit = np.linalg.norm(weights*fun(trial))
            if trial_merit < merit:
                y = trial
                age += 1
                if trial_merit > .5*merit or alpha < 1 or age >= reuse:
                    factor = None
                break
        else:
            if age:
                factor = None
                continue
            raise RuntimeError(f'Boundary Newton line search failed at iteration {iteration}, residual {max(abs(f)):.6g}')
    raise RuntimeError('Boundary Newton iteration limit')


class RayEquations:
    def __init__(self, trim, seed, radius, direction):
        self.trim = trim
        self.direction = np.asarray(direction)
        physical = np.r_[seed, radius]
        self.scale = np.maximum(abs(physical), 1.)
        self.scale[-4:-1] = 1.
        self.scale[-1] = 10.
        self.center = physical/self.scale
        self.n = len(self.center)
        self.gauge = self.n-3 if abs(direction[1]) > .1 else self.n-4
        if direction[0] < -.9 and self.n > 49:
            self.gauge = 17  # Wheel speed remains a useful coordinate at brake-force peaks.

    def fun(self, y):
        p = y*self.scale
        self.trim.ax, self.trim.ay = p[-1]*self.direction
        return self.trim.residual(p[:-1])

    def jac(self, y):
        f = self.fun(y)
        p = y*self.scale
        j = self.trim.jacobian(p[:-1], f)
        shifted = y.copy()
        shifted[-1] += 1e-5
        dr = (self.fun(shifted)-f)/1e-5
        return bmat([[j @ diags(self.scale[:-1]), csc_matrix(dr[:,None])]], format='csc')

    def section(self, initial, target):
        gauge = np.zeros(self.n)
        gauge[self.gauge] = 1.
        def fun(y):
            return np.r_[self.fun(y), y[self.gauge]-target]
        def jac(y):
            return vstack([self.jac(y), csc_matrix(gauge[None,:])], format='csc')
        return correct(fun, jac, initial)

    def fold(self):
        j = self.jac(self.center)
        gauge = np.zeros(self.n)
        gauge[self.gauge] = 1.
        bordered = vstack([j, csc_matrix(gauge[None,:])], format='csc')
        tangent = splu(bordered).solve(np.r_[np.zeros(self.n-1),1.])
        if self.direction[0] < -.9 and self.n > 49:
            self.gauge = int(np.argmax(abs(tangent[:49])))
            tangent /= tangent[self.gauge]
            gauge[:] = 0.
            gauge[self.gauge] = 1.

        weights = 1/np.maximum(1., abs(j).max(axis=1).toarray().ravel())
        def fun(unknown):
            y,v = unknown[:self.n],unknown[self.n:]
            h = 1e-3/max(1.,np.linalg.norm(v))
            directional = (self.fun(y+h*v)-self.fun(y-h*v))/(2*h)
            return np.r_[self.fun(y), weights*directional, v[self.gauge]-1.,v[-1]]
        def jac(unknown):
            y,v = unknown[:self.n],unknown[self.n:]
            h = 1e-3/max(1.,np.linalg.norm(v))
            j = self.jac(y)
            hv = (self.jac(y+h*v)-self.jac(y-h*v))/(2*h)
            zero = csc_matrix((self.n-1,self.n))
            end = np.zeros(self.n)
            end[-1] = 1.
            return bmat([[j,zero],[diags(weights)@hv,diags(weights)@j],
                         [csc_matrix((1,self.n)),csc_matrix(gauge[None,:])],
                         [csc_matrix((1,self.n)),csc_matrix(end[None,:])]],format='csc')
        solution, iterations = correct(fun,jac,np.r_[self.center,tangent],tolerance=1e-6,
                                       reuse=1 if self.direction[0] < -.9 else 3)
        return solution[:self.n], dict(iterations=iterations, residual_max=float(max(abs(fun(solution)))))


def audited_peak(trim, seed, radius, direction, package):
    """Accept a stationary radius only with physical, lower-radius neighbors."""
    started = time.perf_counter()
    equations = RayEquations(trim, seed, radius, direction)
    y, stats = equations.fold()
    physical = y*equations.scale
    if not 0 < physical[-1] <= 40:
        raise RuntimeError('Stationary radius is outside the search interval')
    trim, candidate, row = solve_with_modes(trim, physical[:-1],
                                            *(physical[-1]*np.asarray(direction)), package)
    if not row['accepted'] or len(candidate) != len(seed):
        raise RuntimeError('Stationary point failed physical/event checks')
    if np.max(abs((candidate-physical[:-1])/equations.scale[:-1])) > 1e-5:
        raise RuntimeError('Event iteration changed stationary branch')
    equations.trim = trim
    checkpoint = trim.s.frozen_checkpoint()
    history = []
    offset = .00025
    for _ in range(6):
        neighbors = []
        for sign in (-1,1):
            trim.s.restore_frozen(checkpoint)
            neighbor, iterations = equations.section(y, y[equations.gauge]+sign*offset)
            p = neighbor*equations.scale
            _, checked, result = solve_with_modes(trim, p[:-1], *(p[-1]*np.asarray(direction)), package)
            unchanged = len(checked) == len(seed) and np.max(abs((checked-p[:-1])/equations.scale[:-1])) < 1e-5
            neighbors.append(dict(radius=float(p[-1]), accepted=bool(result['accepted'] and unchanged),
                                  iterations=iterations, mode_valid=result['mode_valid']))
        history.append(neighbors)
        if all(n['accepted'] and n['radius'] < physical[-1]-1e-7 for n in neighbors):
            trim.s.restore_frozen(checkpoint)
            equations.fun(y)
            row.update(radius=float(physical[-1]), boundary_kind='local_stationary_maximum',
                       boundary_verified=True, fold=stats, neighbor_checks=history,
                       boundary_wall_s=time.perf_counter()-started)
            return row
        offset *= 2 if all(n['accepted'] for n in neighbors) else .5
    raise RuntimeError('Stationary point lacks two physical lower-radius neighbors')
