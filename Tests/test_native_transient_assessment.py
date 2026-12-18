"""An operating-limit exit must never become a sustained-operation pass."""
import json

import pytest
import validate_native_ggv as validation
from validate_native_ggv import assess_pair


def trace(*, rpm=True, loads=True, final=(1.,2.)):
    return dict(final_acceleration=list(final),initial_acceleration=[1.,2.],
                acceleration_consistent=True,load_bounds_respected=loads,
                rpm_bounds_respected=rpm,accepted=rpm and loads)


def test_two_converged_in_bounds_traces_pass():
    result=assess_pair(trace(),trace(final=(1.001,2.)),[1.,2.])
    assert result['accepted'] and result['reproduced']


def test_rpm_boundary_exit_is_reproduced_but_not_sustained():
    result=assess_pair(trace(rpm=False),trace(rpm=False),[1.,2.],rpm_boundary=True)
    assert result['reproduced'] and not result['accepted']
    assert result['classification']=='reproduced_rpm_boundary_exit'


def test_unexpected_constraint_exit_is_failure():
    result=assess_pair(trace(rpm=False),trace(rpm=False),[1.,2.])
    assert not result['accepted']
    assert result['classification']=='reproducibility_failed'


def test_timestep_disagreement_and_missing_trace_fail():
    assert not assess_pair(trace(),trace(final=(1.1,2.)),[1.,2.])['reproduced']
    assert not assess_pair(trace(),dict(accepted=False,error='event'),[1.,2.])['reproduced']
    assert not assess_pair(trace(loads=False),trace(loads=False),[1.,2.],rpm_boundary=True)['reproduced']


@pytest.mark.parametrize('locked',[False,True])
def test_restart_targets_native_mode_and_rejects_other_branch(tmp_path,monkeypatch,locked):
    (tmp_path/'system.json').write_text(json.dumps({'sha256':{}}))
    reference=dict(speed=5,angle=45,boundary=dict(ax=1.,ay=1.,locked=locked))
    def reconstruct(package,prior,speed,angle,*,expected_mode):
        assert expected_mode is locked
        return dict(status='active_control_bound',
                    boundary=dict(ax=1.,ay=1.,locked=not locked))
    monkeypatch.setattr(validation.recovery,'recover',reconstruct)
    # validate temporarily installs capture hooks; restore them after this test.
    for module in (validation.ggv,validation.boundary,validation.recovery):
        monkeypatch.setattr(module,'solve_with_modes',module.solve_with_modes)
    result=validation.validate(tmp_path,reference,{})
    assert not result['accepted']
    assert 'mapped differential mode' in result['error']
