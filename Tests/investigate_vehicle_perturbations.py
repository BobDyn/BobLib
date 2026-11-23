"""Summarize native continuation phases without treating a timeout as acceptance.

Run a native VehicleSim with event output and sequence/lock signals retained,
then pass its CSV here. Phase transitions use the native completed-point counter,
not a substitute settling criterion. The final half-second is diagnostic only.
"""

import argparse
import csv
import hashlib
import json
from collections import deque
from pathlib import Path

SIGNALS = (
    "accY",
    "velX",
    "yawVel",
    "driveline.differential.dw",
    "driveline.differential.T_lock",
    "driveline.differential.lossPower",
)
LOCK = "driveline.differential.locked"


def summarize(path):
    """Stream the trace; retain only a half-second tail for each phase."""
    phases = []
    tail = deque()
    phase = None
    previous = None
    last = None
    with path.open() as stream:
        for raw in csv.DictReader(stream):
            keys = (
                "time",
                "steadyStatePointIndex",
                "steadyStateCompletedPoints",
                "terminationStatus",
                LOCK,
                *SIGNALS,
            )
            try:
                row = {key: float(raw[key]) for key in keys}
            except (ValueError, TypeError):
                # A killed native process can leave an incomplete last row.
                continue
            index = int(row["steadyStatePointIndex"])
            if phase is None or index != phase["index"]:
                if phase is not None:
                    finish_phase(phase, tail, phases)
                phase = {
                    "index": index,
                    "start_time": row["time"],
                    "lock_transitions": 0,
                    "accepted_time": None,
                }
                tail.clear()
                previous = None
            if previous is not None:
                phase["lock_transitions"] += int(row[LOCK] != previous[LOCK])
            # Acceptance may coincide with switching to the next phase. Mark
            # both the archived phases and current phase from the native count.
            for item in [*phases, phase]:
                if (
                    item["index"] <= row["steadyStateCompletedPoints"]
                    and item["accepted_time"] is None
                ):
                    item["accepted_time"] = row["time"]
            tail.append(row)
            while tail and tail[0]["time"] < row["time"] - 0.5:
                tail.popleft()
            previous = last = row
    if phase is not None:
        finish_phase(phase, tail, phases)
    return {"trace": str(path), "sha256": file_hash(path), "final": last, "phases": phases}


def file_hash(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def finish_phase(phase, tail, phases):
    phase["last_time"] = tail[-1]["time"]
    phase["tail_duration"] = tail[-1]["time"] - tail[0]["time"]
    phase["tail_lock_transitions"] = sum(
        a[LOCK] != b[LOCK] for a, b in zip(tail, list(tail)[1:], strict=False)
    )
    phase["tail_ranges"] = {
        key: [min(r[key] for r in tail), max(r[key] for r in tail)] for key in SIGNALS
    }
    phases.append(phase)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    args.output.write_text(json.dumps(summarize(args.trace), indent=2) + "\n")
