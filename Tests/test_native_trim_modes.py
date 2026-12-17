"""A mode change must preserve the operating point's chosen coordinate references."""
import benchmark_native_operating_points as native
import numpy as np


class System:
    mode=0

    def mode_signature(self):
        return str(self.mode)

    def update_mode(self,t,x,dx,z,u):
        self.mode=1
        return x.copy()


class Trim:
    def __init__(self,system,package,speed):
        self.s=system
        self.speed=speed
        self.reference=np.zeros(49)
        self.free=np.array([],dtype=int)

    def solve(self,seed,ax,ay):
        return seed.copy(),dict(accepted=True,residual_max=0.)

    def residual(self,seed):
        return seed[:49]-self.reference

    def unpack(self,seed):
        return seed[:49],np.zeros(49),np.array([]),np.zeros(3),np.zeros(3)


def test_nonzero_coordinate_reference_survives_event_iteration(monkeypatch):
    monkeypatch.setattr(native,'NativeTrim',Trim)
    trim=Trim(System(),None,25.)
    trim.reference=np.arange(49,dtype=float)
    seed=np.r_[trim.reference,[1.,.1,0.]]
    final,point,row=native.solve_with_modes(trim,seed,1.,0.,None)
    np.testing.assert_array_equal(final.reference,trim.reference)
    np.testing.assert_array_equal(point,seed)
    assert row['accepted'] and row['post_event_residual_max']==0
