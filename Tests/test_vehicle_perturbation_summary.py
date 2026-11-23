"""Native phase bookkeeping must not promote an unfinished target to accepted."""

import csv

from investigate_vehicle_perturbations import LOCK, SIGNALS, summarize


def test_acceptance_on_phase_boundary_and_partial_final_row(tmp_path):
    path = tmp_path / "trace.csv"
    keys = [
        "time",
        "steadyStatePointIndex",
        "steadyStateCompletedPoints",
        "terminationStatus",
        LOCK,
        *SIGNALS,
    ]
    with path.open("w") as stream:
        writer = csv.DictWriter(stream, fieldnames=keys)
        writer.writeheader()
        for t, index, completed, locked in [
            (0, 1, 0, 1),
            (0.5, 1, 0, 0),
            (1, 2, 1, 0),
            (1.1, 2, 1, 1),
            (1.2, 2, 1, 0),
        ]:
            row = dict.fromkeys(keys, 0)
            row.update(time=t, steadyStatePointIndex=index, steadyStateCompletedPoints=completed)
            row[LOCK] = locked
            writer.writerow(row)
        stream.write("1.3,2,")
    result = summarize(path)
    first, second = result["phases"]
    assert first["accepted_time"] == 1
    assert first["lock_transitions"] == 1
    assert second["accepted_time"] is None
    assert second["tail_lock_transitions"] == 2
    assert result["final"]["time"] == 1.2
