"""Analytic fold checks for the direct radial-stationarity equations."""
from importlib import import_module

import pytest

np = pytest.importorskip('numpy')
pytest.importorskip('scipy')
pytest.importorskip('fmpy')
BoundaryEquations = import_module('benchmark_ggv_direct').BoundaryEquations
correct = import_module('benchmark_ggv_continuation').correct


class ParabolicRay:
    """51 pinned coordinates and r=1-u^2, with a known maximum at u=0."""
    scale = np.ones(52)
    speed = 1.

    def ray_constraints(self, y):
        return np.r_[y[:51], y[52]+y[51]**2-1], np.ones(10)

    def ray_jacobian(self, y):
        j = np.zeros((52,53))
        j[:51,:51] = np.eye(51)
        j[51,51:] = [2*y[51],1.]
        return j


@pytest.mark.parametrize('u', [-.4,.2])
def test_stationarity_gradient_and_peak(u):
    state = np.zeros(52)
    state[51] = u
    equations = BoundaryEquations(ParabolicRay(),dict(boundary_kind='local_stationary_maximum',
                                                    state=state.tolist(),radius=10*(1-u*u)))
    j = equations.jac(equations.center)
    expected = np.zeros(53)
    expected[51] = -2.
    np.testing.assert_allclose(j[-1],expected,atol=1e-10)
    result,_,_ = correct(equations.fun,equations.jac,equations.center)
    np.testing.assert_allclose(result,np.r_[np.zeros(52),1.],atol=1e-7)


@pytest.mark.parametrize('u', [-.4,.2])
def test_bordered_directional_fold(u):
    FoldEquations = import_module('ggv_fold').FoldEquations
    trim = ParabolicRay()
    trim.ray_residual = lambda y: trim.ray_constraints(y)[0]
    center = np.r_[np.zeros(51),u,1-u*u]
    equations = FoldEquations(trim,center)
    result,_,_ = correct(equations.fun,equations.jac,equations.center)
    np.testing.assert_allclose(result[:53],np.r_[np.zeros(52),1.],atol=1e-7)
    tangent = result[53:]
    np.testing.assert_allclose(trim.ray_jacobian(result[:53])@tangent,0.,atol=1e-7)


@pytest.mark.parametrize('curvature,plateau,expected', [(-1.,False,True),(1.,False,False),(0.,False,False),(0.,True,True)])
def test_shared_factor_verification_preserves_maximum_criterion(curvature, plateau, expected):
    import time
    DirectTrim = import_module('ggv_fold').DirectTrim
    GGVTrim = import_module('benchmark_python_ggv').GGVTrim
    trim = DirectTrim.__new__(DirectTrim)
    trim.scale = np.ones(52)
    trim.begin = lambda: setattr(trim,'started',time.perf_counter())
    trim.ray_residual = lambda y: np.r_[y[:51],y[52]-1-curvature*y[51]**2]
    trim.describe = lambda z,f,success: dict(accepted=bool(max(abs(f))<1e-6))

    def jac(y):
        j = np.zeros((52,53))
        j[:51,:51] = np.eye(51)
        j[51,51:] = [-2*curvature*y[51],1.]
        return j

    trim.ray_jacobian = jac
    z = np.zeros(52)
    original = GGVTrim.check_local_maximum(trim,z,10.,allow_plateau=plateau)
    shared = trim.check_local_maximum(z,10.,allow_plateau=plateau)
    assert original['verified'] == shared['verified'] == expected
