import pytest
from lite_buffer_metrics import buffer_metrics


def test_bursts_accumulate_and_idle_time_drains_backlog():
    result = buffer_metrics([.014, .014, .001, .001], dt=.01)
    assert result['maximum_state_lateness_ms'] == pytest.approx(8)
    assert result['minimum_observed_buffer_ms'] == pytest.approx(18)
    assert result['late_states_by_buffer_ms']['15'] == 1
    assert result['late_states_by_buffer_ms']['20'] == 0


def test_paced_measurements_include_scheduling_delay():
    result = buffer_metrics([.001, .001], completion_lateness=[.012, -.002])
    assert result['maximum_state_lateness_ms'] == 12
    assert result['minimum_observed_buffer_ms'] == pytest.approx(20+1/3)
    assert result['late_states_by_buffer_ms']['20'] == 1


def test_invalid_measurements_are_rejected():
    with pytest.raises(ValueError):
        buffer_metrics([float('nan')])
    with pytest.raises(ValueError):
        buffer_metrics([.001], completion_lateness=[])
