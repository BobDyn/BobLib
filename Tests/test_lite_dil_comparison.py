"""Prevent incomplete or mismatched native replays from passing the screen."""
import json

import numpy as np
from summarize_lite_dil import LIMITS, compare


def trace(path, *, dynamic=False, count=3, failure=None, error=0, latency=.001):
    path.mkdir()
    (path/'report.json').write_text(json.dumps({
        'dynamic_inputs': dynamic, 'cycles': 1, 'parameters': {},
        'failure': failure, 'maximum_accumulated_lag_ms': 0,
    }))
    values = np.zeros((count, len(LIMITS)))
    values[:, list(LIMITS).index('handwheelTorque')] = error
    np.savez(path/'trajectory.npz', names=list(LIMITS), values=values,
             time=np.arange(1, count+1)/120, latency=np.full(count, latency))


def test_mismatched_commands_are_not_compared(tmp_path):
    ref, candidate = tmp_path/'ref', tmp_path/'candidate'
    trace(ref)
    trace(candidate, dynamic=True)
    result = compare(ref, candidate)
    assert result['accuracy_screen_passed'] is None
    assert 'dynamic_inputs' in result['comparison_unavailable']


def test_partial_trace_cannot_pass(tmp_path):
    ref, candidate = tmp_path/'ref', tmp_path/'candidate'
    trace(ref)
    trace(candidate, count=2, failure={'message': 'integration failed'})
    result = compare(ref, candidate)
    assert not result['accuracy_screen_passed']
    assert not result['recorded_deadline_screen_passed']
    assert not result['recorded_prediction_window_screen_passed']
    assert not any(result['recorded_buffer_screen_passed'].values())


def test_timing_and_accuracy_are_separate(tmp_path):
    ref, candidate = tmp_path/'ref', tmp_path/'candidate'
    trace(ref)
    trace(candidate, error=.11)
    result = compare(ref, candidate)
    assert not result['accuracy_screen_passed']
    assert result['recorded_deadline_screen_passed']
    assert not result['real_time_qualified']


def test_accurate_slow_replay_fails_deadline(tmp_path):
    ref, candidate = tmp_path/'ref', tmp_path/'candidate'
    trace(ref)
    trace(candidate, latency=.01)
    result = compare(ref, candidate)
    assert result['accuracy_screen_passed']
    assert not result['recorded_deadline_screen_passed']
    assert not result['real_time_qualified']
    assert result['recorded_buffer_screen_passed']['15']
    assert not result['recorded_buffer_screen_passed']['10']


def test_only_declared_approximation_parameter_may_differ(tmp_path):
    ref, candidate = tmp_path/'ref', tmp_path/'candidate'
    trace(ref)
    trace(candidate)
    for path, value in [(ref, 0), (candidate, .001)]:
        report = json.loads((path/'report.json').read_text())
        report['parameters'] = {'fastSlipDampingTime': value, 'initialVel': 0}
        (path/'report.json').write_text(json.dumps(report))
    assert compare(ref, candidate)['accuracy_screen_passed'] is None
    result = compare(ref, candidate, ['fastSlipDampingTime'])
    assert result['accuracy_screen_passed']
    assert result['approximation_parameter_changes']['fastSlipDampingTime'] == {
        'reference': 0, 'candidate': .001}
    report['parameters']['initialVel'] = 15
    (candidate/'report.json').write_text(json.dumps(report))
    assert compare(ref, candidate, ['fastSlipDampingTime'])['accuracy_screen_passed'] is None
