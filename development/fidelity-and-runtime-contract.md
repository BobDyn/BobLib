# Fidelity and runtime contract

`Tests/lite_fidelity_contract.json` separates preservation requirements from
engineering error screens. Steering reaction torque is required. A filtered
signal comparison cannot waive a failed raw peak-error limit. No physical
reduction is accepted by this contract, and real-vehicle validation remains open.

Preserve geometry, mass and inertia, chassis and suspension motion, tire force
and relaxation, wheel load transfer, driveline reactions, brake stick/slip and
parameter propagation. Independent road disturbances, contact loss, split
friction, reversal and broader calibration coverage remain incomplete.

## Maintained checks

`lite_buffer_metrics.py` computes accumulated state lateness and the playback
buffer needed for interpolation. A burst can create backlog even when mean
compute time is below the communication period. Paced completion timestamps
include scheduler delay. Reconstructed service-time estimates do not.

`summarize_lite_dil.py` compares existing recorded traces without changing BobDIL
or its installed FMU. It rejects mismatched inputs, calibration, output inventory
and incomplete traces. Accuracy and observed deadline results remain separate.
`lite_bandwidth_metrics.py` reports raw error alongside offline filtered error.
`analyze_lite_dynamics.py` provides frozen-mode diagnostics from an extracted FMU.
Its linearizations along a trajectory are not equilibrium transfer functions.
For CS snapshots it uses OpenModelica-specific internal diagnostic functions and
discards the instance afterward. It does not resume CVODE after perturbing state.
Resume rejects a different FMU binary.

```sh
python -m pip install -r Tests/requirements-dev.txt
python -m pytest Tests/test_lite_buffer_metrics.py Tests/test_lite_bandwidth_metrics.py Tests/test_lite_dil_comparison.py
python Tests/summarize_lite_dil.py --help
python Tests/analyze_lite_dynamics.py /path/to/extracted-fmu /path/to/new-audit
```

## Historical experiment disposition

The strongest shared-geometry replay used a 120 Hz host loop and nominal 3840 Hz
internal integration. An 80 s matched workload recorded 51.945 s baseline compute
and 46.159 s candidate compute. Candidate p99 update time was 8.163 ms and its
maximum was 12.742 ms. The required observed interpolation buffer was 14.137 ms.
No states were late with a 15 ms buffer in that run. Sampled outputs were
bit-identical to that optimization's baseline.

The export set includeRotorEffects=false. Scalar rotor inertia was retained.
This agreement does not establish complete assembled-MBD or real-vehicle
fidelity. The 3840 Hz replay passed the existing raw steering-torque screen.
1920 Hz and 960 Hz failed during braking. Local fast-mode analysis is diagnostic,
not permission to remove physical modes.

The integration audit inspected the original Build/LiteOptimizationTrials build
and replay scripts. They depend on a previously generated patched FMU tree,
experimental ETD stepping, CPU-specific compiler flags and an external BobDIL
plugin. They do not provide a clean source-only reconstruction of the candidate.
Therefore the shared-geometry generated-code patch remains experimental rather
than becoming a default runtime optimization in this stack. Its source and
historical artifacts remain preserved in the development worktree. The
independent-coordinate native kernels and exact geometry caches have their own
component, derivative, calibration and concurrency checks in the mechanics PR.

The historical geometry binary SHA-256 was
`9e3aca9a3ef73e19a3d23c6d85a332075f01c8df87611b7e27709128f51d043f`.
The geometry header SHA-256 was
`b1e5f224716a29d4df5eeaf5c7c559c77f4dca47e2a2baa369e983eb381e405a`.
These identities identify prior evidence. They are not new integration builds.

Reduced driveline nonlinear systems, expanded coefficient caches, lower stepping
rates that fail steering torque, physical mode removal and new tabular or road
models remain outside this integration. No generated binary, FMU or large trace
is included in source commits.

## Reporting requirements

Record source and executable hashes, compiler and library versions, hardware,
solver and tolerances, host and internal rates, complete input history, calibration,
rotor policy and workload duration. Keep accuracy runs separate from latency
measurements. Verify the executable copied into an FMU after rebuilding. An
observed p99 or maximum from one workload is not a strict real-time guarantee.
