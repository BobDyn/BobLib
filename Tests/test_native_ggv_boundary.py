"""Check the sparse fold solver against an independent analytic parabola."""
import native_ggv_boundary as boundary
import numpy as np
import pytest
from native_ggv_boundary import RayEquations
from scipy.sparse import csc_matrix


class Parabola:
    def residual(self, y):
        return np.array([y[1] - (2-y[0]**2), y[1]-self.ay])

    def jacobian(self, y, base):
        return csc_matrix([[2*y[0],1.],[0.,1.]])


def test_fold_and_neighbor_sections():
    equations = RayEquations(Parabola(), np.array([.3,1.91]), 1.91, [0,1])
    y, stats = equations.fold()
    physical = y*equations.scale
    np.testing.assert_allclose(physical,[0,2,2],atol=1e-6)
    assert stats['residual_max'] < 1e-7
    for offset in [-.02,.02]:
        neighbor,_ = equations.section(y,offset)
        np.testing.assert_allclose((neighbor*equations.scale)[-1],2-offset**2,atol=1e-7)


class Frozen:
    def frozen_checkpoint(self):
        return None

    def restore_frozen(self, checkpoint):
        pass


class Minimum(Parabola):
    def residual(self, y):
        return np.array([y[1] - (2+y[0]**2), y[1]-self.ay])

    def jacobian(self, y, base):
        return csc_matrix([[-2*y[0],1.],[0.,1.]])


def test_peak_audit_rejects_stationary_minimum(monkeypatch):
    def physical(trim,y,ax,ay,package):
        return trim,y.copy(),dict(accepted=True,mode_valid=True)
    monkeypatch.setattr(boundary,'solve_with_modes',physical)
    maximum = Parabola()
    maximum.s = Frozen()
    row = boundary.audited_peak(maximum,np.array([.3,1.91]),1.91,[0,1],None)
    assert row['boundary_verified']
    minimum = Minimum()
    minimum.s = Frozen()
    with pytest.raises(RuntimeError,match='two physical lower-radius neighbors'):
        boundary.audited_peak(minimum,np.array([.3,2.09]),2.09,[0,1],None)
