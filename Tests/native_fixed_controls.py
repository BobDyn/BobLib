"""Re-evaluate a native quasi-steady operating point at fixed driver commands."""
from __future__ import annotations

import tool_paths  # noqa: F401

# isort: split
import numpy as np
from benchmark_python_ggv import path_accelerations
from native_ggv_boundary import correct
from native_trim import NativeTrim, solve_with_modes
from scipy.sparse import bmat, csc_matrix


def fixed_controls(system, package, x, dx, z, inputs):
    """Solve acceleration components at achieved speed, preserving command values.

    This is an independent quasi-steady closure check against a transient's
    terminal state, not a command controller or an integration step.
    """
    speed=float(np.linalg.norm(x[11:13]))
    trim=NativeTrim(system,package,speed)
    trim.reference=x.copy()
    system.residual(0,x,dx,z,inputs)
    rate=system.read(['yawVel'])['yawVel']
    controls=np.array([inputs[0]-inputs[1],inputs[2]])
    seed=np.r_[x,z,dx[trim.free],controls,rate,path_accelerations(x,dx)]
    def fun(p):
        trim.ax,trim.ay=p[-2:]
        return np.r_[trim.residual(p[:-2]),p[trim.size-3:trim.size-1]-controls]
    def jac(p):
        residual=fun(p)
        j=trim.jacobian(p[:-2],residual[:-2])
        columns=[]
        for index in (-2,-1):
            shifted=p.copy()
            shifted[index]+=1e-5
            columns.append((fun(shifted)[:-2]-residual[:-2])/1e-5)
        fixed=np.zeros((2,trim.size))
        fixed[0,-3]=fixed[1,-2]=1.
        return bmat([[j,csc_matrix(np.array(columns).T)],
                     [csc_matrix(fixed),csc_matrix((2,2))]],format='csc')
    solution,iterations=correct(fun,jac,seed,tolerance=1e-6)
    trim,point,row=solve_with_modes(trim,solution[:-2],*solution[-2:],package)
    row['fixed_control_iterations']=iterations
    row['controls_preserved']=bool(np.max(abs(point[-3:-1]-controls))<1e-6)
    row['accepted']=bool(row['accepted'] and row['controls_preserved'])
    return row
