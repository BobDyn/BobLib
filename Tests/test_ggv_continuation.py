"""Numerical regression checks for the operating-point Newton corrector."""
from importlib import import_module

import pytest

np = pytest.importorskip('numpy')
lu_factor = pytest.importorskip('scipy.linalg').lu_factor
pytest.importorskip('fmpy')
correct = import_module('benchmark_ggv_continuation').correct


def test_nonlinear_correction():
    def fun(x):
        return np.array([x[0]**2+x[1]-5, x[0]+x[1]**2-5])

    def jac(x):
        return np.array([[2*x[0], 1.], [1., 2*x[1]]])

    x, _, stats = correct(fun, jac, np.array([1., 2.]))
    assert max(abs(fun(x))) < 1e-7
    assert stats['factorizations'] > 0


def test_stale_factor_with_wrong_direction_is_replaced():
    x, _, stats = correct(lambda x: x-3, lambda x: np.eye(1),
                          np.array([0.]), lu_factor(-np.eye(1)))
    np.testing.assert_allclose(x, [3.])
    assert stats['factorizations'] == 1


def test_iteration_limit_is_not_convergence():
    with pytest.raises(RuntimeError, match='iteration limit'):
        correct(lambda x: x*x+1, lambda x: np.diag(2*x), np.array([1.]), maxiter=1)


def test_scaled_merit_still_requires_unscaled_convergence():
    scales = np.array([1e8, 1.])
    def fun(x):
        return scales*(x*x-2.)

    def jac(x):
        return np.diag(scales*2*x)

    x, _, _ = correct(fun, jac, np.array([1., 1.]), maxiter=60)
    assert max(abs(fun(x))) < 1e-7


def test_converged_trial_overrides_scaled_merit_noise():
    """Roundoff in a small row must not reject a fully converged Newton trial."""
    def fun(x):
        return np.array([1e8*(x[0]-1.),x[1]+(1e-8 if x[0] == 1. else 0.)])

    x,_,_ = correct(fun,lambda x: np.diag([1e8,1.]),np.array([1.+2e-14,0.]))
    assert max(abs(fun(x))) < 1e-7
