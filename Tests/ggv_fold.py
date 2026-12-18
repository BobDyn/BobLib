"""Bordered fold equations with directional residuals instead of full-Jacobian residuals."""
from __future__ import annotations

import numpy as np
from benchmark_ggv_continuation import correct
from benchmark_python_ggv import GGVTrim
from scipy.linalg import lu_factor


class FoldEquations:
    """F(y)=0, J(y)v=0, v[gauge]=1, v[radius]=0 at a radial stationary point.

    Directional finite differences evaluate J*v cheaply. Full matrices are built
    only for Newton updates. Independent neighboring-root checks establish that
    a converged stationary point is a local maximum rather than a minimum.
    """

    def __init__(self, trim, center):
        self.trim = trim
        j = trim.ray_jacobian(center)
        tangent = np.linalg.svd(j,full_matrices=True)[2][-1]
        self.gauge = int(np.argmax(abs(tangent[:-1])))
        tangent /= tangent[self.gauge]
        self.weights = 1/np.maximum(np.linalg.norm(j,axis=1),1.)
        self.center = np.r_[center,tangent]
        self.size = len(center)

    def fun(self, unknown):
        y,v = unknown[:self.size],unknown[self.size:]
        h = 1e-3/max(1.,np.linalg.norm(v))
        f = self.trim.ray_residual(y)
        directional = (self.trim.ray_residual(y+h*v)-self.trim.ray_residual(y-h*v))/(2*h)
        return np.r_[f,directional*self.weights,v[self.gauge]-1.,v[-1]]

    def jac(self, unknown):
        y,v = unknown[:self.size],unknown[self.size:]
        h = 1e-3/max(1.,np.linalg.norm(v))
        j = self.trim.ray_jacobian(y).copy()
        hv = (self.trim.ray_jacobian(y+h*v).copy()-self.trim.ray_jacobian(y-h*v))/(2*h)
        n = self.size
        result = np.zeros((2*n,2*n))
        result[:n-1,:n] = j
        result[n-1:2*n-2,:n] = hv*self.weights[:,None]
        result[n-1:2*n-2,n:] = j*self.weights[:,None]
        result[-2,n+self.gauge] = 1.
        result[-1,-1] = 1.
        return result


class DirectTrim(GGVTrim):
    """Use the same two-neighbor maximum test with shared Newton factors."""

    def check_local_maximum(self, z, radius, allow_plateau=False):
        import time
        self.begin()
        center = np.r_[z/self.scale,radius/10]
        j = self.ray_jacobian(center).copy()
        _,singular,vh = np.linalg.svd(j,full_matrices=True)
        tangent = vh[-1]
        bordered = np.vstack([j,tangent])
        factor = lu_factor(bordered)
        weights = 1/np.maximum(np.linalg.norm(bordered,axis=1),1.)
        results = []
        for sign in (-1.,1.):
            offset = .04*sign

            def fun(y, offset=offset):
                return np.r_[self.ray_residual(y),np.dot(y-center,tangent)-offset]

            def jac(y):
                return np.vstack([self.ray_jacobian(y),tangent])

            try:
                y,_,stats = correct(fun,jac,center+offset*tangent,factor,row_weights=weights,maxiter=40)
                residual = fun(y)
                validity = self.describe(y[:52]*self.scale,residual[:52],True)
                results.append(dict(radius=float(y[52]*10),residual_max=float(max(abs(residual))),
                                    accepted=validity['accepted'],solver_success=True,newton=stats))
            except Exception as error:
                results.append(dict(accepted=False,error=str(error)))
        verified = all(r['accepted'] and r['residual_max'] < 1e-6
                       and (r['radius'] <= radius+1e-7 if allow_plateau else r['radius'] < radius-1e-7)
                       for r in results)
        self.ray_residual(center)
        return dict(verified=verified,neighbors=results,jacobian_smallest_singular=float(singular[-1]),
                    radial_tangent=float(tangent[-1]),wall_s=time.perf_counter()-self.started)
