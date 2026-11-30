"""A clipped actuator needs a fixed-command bordered solve at its plateau."""
import benchmark_native_ggv as ggv
import numpy as np
import pytest
from scipy.optimize import root
from scipy.sparse import csc_matrix


class Frozen:
    def frozen_checkpoint(self):
        return None

    def restore_frozen(self, checkpoint):
        pass


class Saturated:
    size = 4
    s = Frozen()
    ax = 0.
    ay = 0.

    def residual(self, y):
        return np.array([y[0]-min(y[1],.8),y[0]-self.ax,y[2],y[3]])

    def jacobian(self, y, base):
        return csc_matrix([[1.,-float(y[1]<.8),0,0],[1.,0,0,0],
                           [0,0,1.,0],[0,0,0,1.]])


def physical(trim, seed, ax, ay, package):
    trim.ax,trim.ay=ax,ay
    y = seed.copy() if max(abs(trim.residual(seed))) < 1e-6 else root(trim.residual,seed).x
    residual=float(max(abs(trim.residual(y))))
    return trim,y,dict(accepted=residual<1e-6 and 0<=y[1]<=1+1e-7,
                              residual_max=residual,ax=ax,ay=ay)


def test_saturated_fixed_command_recovers_plateau_and_inward_root(monkeypatch):
    monkeypatch.setattr(ggv,'solve_with_modes',physical)
    trim=Saturated()
    assert np.linalg.matrix_rank(trim.jacobian(np.array([.8,1.,0,0]),None).toarray()) == 3
    result=ggv.active_bound(trim,np.array([.7,.7,0,0]),.7,np.array([1.,0.]),
                            1,1.,None,start_on_bound=True)
    assert result['radius'] == pytest.approx(.8,abs=1e-6)
    assert result['inward_verification']['accepted']
    assert result['inward_verification']['ax'] < result['ax']


def test_plateau_is_rejected_without_inward_physical_solution(monkeypatch):
    def reject_inward(trim,seed,ax,ay,package):
        trim,y,row=physical(trim,seed,ax,ay,package)
        if ax<.8-1e-6:
            row['accepted']=False
        return trim,y,row
    monkeypatch.setattr(ggv,'solve_with_modes',reject_inward)
    with pytest.raises(RuntimeError,match='inward verification'):
        ggv.active_bound(Saturated(),np.array([.7,.7,0,0]),.7,np.array([1.,0.]),
                         1,1.,None,start_on_bound=True)


@pytest.mark.parametrize('lateral',[-1.,1.])
def test_straight_seed_uses_requested_turn_direction_for_steering_limit(monkeypatch,lateral):
    def bound(trim,seed,radius,direction,index,target,package,**kwargs):
        if index == trim.size-3:
            raise RuntimeError('Pedal is not the active constraint')
        assert target == pytest.approx(lateral*np.deg2rad(120))
        return dict(radius=1.)
    monkeypatch.setattr(ggv,'active_bound',bound)
    seed=np.zeros(4)
    seed[-2]=.00045  # Alignment compensation at zero lateral acceleration.
    result=ggv.control_bounds(Saturated(),seed,0.,np.array([1.,lateral]),None)
    assert result['boundary_kind']=='handwheel_limit'
