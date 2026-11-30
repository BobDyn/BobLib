# Native binary wrappers

This directory owns adapters around OpenModelica-generated native code. It is
separate from the Modelica physics in `BobLib/` and the export entry points in
`Tools/`. These wrappers are experimental and are not enabled by default in BobSim.

| Source | Responsibility |
|---|---|
| `cached_nls.c` | Hybrid solver interception, residual-checked Jacobian/LU reuse and profiling |
| `build_solver_cache.py` | Build the preload library, validate its runtime manifest and launch binaries |
| `dae_bridge.c` and `dae_system.py` | Native DAE residual/Jacobian bridge and Python interface |
| `dae_trial_bridge.c`, `dae_dependencies.py`, `dae_trials.py` | Optional dependency-limited residual trials |

`../export_dae_system.py` packages the DAE bridge and Python runtime into a generated
model package. The solver cache instead loads into an existing native executable.
Neither path uses an FMU. FMU tooling remains in the parent directory.

Keep generated libraries, manifests and simulation output under the ignored
repository `build/` directory or an external output directory. Do not check them
into this source directory. Benchmark drivers and tests live in `Tests/`; portable
historical review evidence remains in the original research checkout. Generated
reports are excluded from this source checkpoint.

Run from the repository root:

```sh
make native-solver-cache
make test-native-wrappers
```

The first builds `build/native/solver-cache/cached_nls.so`; pass `PROFILE=1` to
include profiling timers. The second exercises the solver fallback harness and
compiles small DAE fixtures. Dependency-trial helpers are preserved for research;
the current exporter does not enable those experimental paths. It requires Linux,
OpenModelica, a C compiler, LAPACK and the Python development dependencies.

See [research notes](../../docs/native-research.md) for the DAE/operating-point
validation history. Commands below also run from the repository root.

The measurements below are historical results, not fresh qualification of this
source port against the current vehicle model.

### Experimental transient nonlinear solver cache

`build_solver_cache.py` builds an opt-in accelerator for native ramp, step and
sine simulations using the dynamically linked OpenModelica 1.27 hybrid algebraic
solver on Linux. Run one simulation instance per worker process. This is a
runtime experiment, not a new model or a default BobSim execution policy.

The accelerator reuses an algebraic Jacobian and its LU factors for up to four
chord iterations in systems with fewer than ten unknowns, and eight iterations
in larger systems. Every candidate evaluates the generated nonlinear residual.
Acceptance requires a finite scaled residual below `1e-12` and a scaled
correction below `1e-11`; these are the cache's algebraic acceptance criteria,
not a claim of identical acceptance logic to the original hybrid solver.
Unsuccessful iterations fall back to that solver and rebuild the cache.
Initialization and discrete/event calls always use the original solver and
invalidate the factors. Failed speculative evaluations and singular matrices
also fall back. The Modelica equations, 0.85 sliding/static friction ratio,
DASSL integrator and `1e-6` integration tolerance remain unchanged.

Build against the installed runtime, then benchmark an existing VehicleSim build:

```bash
python Tools/native/build_solver_cache.py --output /tmp/boblib-solver-cache
python Tests/benchmark_response_solvers.py \
  --build-dir /path/to/native-build --executable vehicle \
  --solver-cache /tmp/boblib-solver-cache --output /tmp/cached-response \
  --cases ramp-15 step-15 sine-15-1
```

Omit `--solver-cache` for the uncached reference. Omit `--cases` for twelve
ramp/step/four-cycle-sine cases spanning 12.5–20 m/s and 0.5–1 Hz. Use
`--negative` for reversed step/sine steering and `--tolerance 1e-7` for a tighter
integration check. Reports retain executable/init-file hashes, commands, native
outcomes, finite-signal checks and solver statistics. A ramp stopping at its tire
load or sideslip guard is reported separately from its linearity limit; completion
at a guard does not imply a settled operating point. Native termination messages
are checked because `-noEventEmit` can omit the terminal event from the CSV.

The cache manifest hashes the library and installed runtime/headers; the launcher
rejects changed files. These checks do not certify an arbitrary executable's ABI:
the executable must be built against the same installed runtime. Scope is currently
one simulation instance and one solver-calling thread per process. Static runtimes,
other OpenModelica versions and production deployment are not validated. Do not
set `LD_PRELOAD` globally for the UI; apply it only to native simulation processes.
`Tests/test_cached_nls.py` exercises accepted roots, stale factors, nonfinite
corrections, singular matrices, event bypass and exception/restoration fallback.

The initial serial 15 m/s comparison measured ramp **72.94 → 23.37 s**, step
**25.52 → 8.18 s**, and four-cycle 1 Hz sine **152.97 → 41.60 s**. All three
retained their event counts and termination outcomes, with zero reported
convergence failures. On a common 100 Hz grid, maximum lateral-acceleration
change was `8.37e-5 m/s²`. Timing includes native process startup and CSV output,
but excludes compilation and analysis. Wider validation completed nineteen cases,
including reversed steering and tighter tolerances, without reported chatter or
convergence failures; the 12.5 m/s ramp reached its configured 75 N tire-load guard.
Those wider timings used two independent workers and are not serial speedup
comparisons. Four-cycle duration matters: the 15 m/s, 0.5 Hz sine took about 87 s.
The largest lateral-acceleration difference between `1e-6` and `1e-7` cached runs
was `0.000751 m/s²`. These checks establish local numerical agreement, not measured
vehicle fidelity or coverage of every vehicle architecture.

Raw traces and reports are under `~/.cache/mbd-response-robustness/`, with a
portable summary in `Tests/review_results/response_solver_cache.json`.

#### Profiling the accelerated solver

Build with `--profile` to enable monotonic elapsed timers and per-equation original
solver counters. Ordinary builds omit these timers. Reuse the benchmark command
above with that library, then summarize it against the uninstrumented CSVs:

```bash
python Tools/native/build_solver_cache.py --profile --output /tmp/boblib-profile-cache
python Tests/benchmark_response_solvers.py \
  --build-dir /path/to/native-build --executable vehicle \
  --solver-cache /tmp/boblib-profile-cache --output /tmp/profile-response \
  --cases ramp-15 sine-15-1
python Tests/summarize_response_profile.py \
  --run /tmp/profile-response --model-info /path/to/native-build/vehicle_info.json \
  --reference /tmp/cached-response --output /tmp/response-profile.json
```

The measured serial profile at 15 m/s is recorded in
`Tests/review_results/response_solver_profile.json`. Both output CSVs were
byte-identical to the uninstrumented accelerated runs, including event counts.

| Exclusive wall-time category | Ramp | Four-cycle 1 Hz sine |
|---|---:|---:|
| Cached iteration attempts | 3.70 s | 7.58 s |
| Rebuilding cached Jacobian and factors | 1.00 s | 1.16 s |
| Original continuous solver after cache miss | 3.30 s | 3.83 s |
| Original solver for initialization/discrete calls | 0.52 s | 1.75 s |
| Other original nonlinear systems | 4.11 s | 8.26 s |
| Solver dispatch and instrumentation remainder | 0.08 s | 0.16 s |
| Outside the hybrid solver | 9.98 s | 20.49 s |
| **Total process wall time** | **22.67 s** | **43.23 s** |

The last remainder includes generated model work outside hybrid solves, other
solver machinery, event processing, output, loading and process overhead; it is
not a direct measurement of equation evaluation. The instrumentation remainder
is not a controlled estimate of total profiling overhead. Native timers give a
second, overlapping view: sine event handling takes about 5.7 s, output about
0.7 s and integrator work excluding callbacks about 0.2 s. Do not add these to
the exclusive table.

For the sine, 731,449 residual evaluations inside the cache cost 8.05 s across
attempts and rebuilds. LU factorization costs only 0.038 s and back-substitution
0.459 s; these are already included above. The 2,714,403 other hybrid calls are
mostly scalar suspension-closure solves plus two-variable steering-velocity and
electrical solves. The per-equation report maps them to model variables. At the time of that profile,
cache policy excluded these small systems. Strict-tearing systems continue to
use the original solver.

DASSL reports 2,905 outer Jacobian evaluations and 163,150 ODE calls for the sine.
Its `internalNumerical` mode does not call the external Jacobian callback: a trial
timer there recorded zero calls and was removed. Consequently no outer-Jacobian
elapsed-time claim is supported by this profile. Reducing repeated full-model
work for those derivatives, specializing small closure solves with branch-safe
fallback, and reducing costly mechanical cache misses are candidates for the
next experiments. Faster LU alone has little headroom. None of those further
optimizations is implemented by this profiling change.

#### Caching small systems and reducing fallback solves

The second acceleration pass extends the same residual/correction-checked cache
to scalar and two-variable closure systems. Thirty-two cache slots accommodate
those systems alongside the initialization blocks; strict-tearing systems still
bypass it. Initialization and discrete calls retain the original solver and
invalidate their cache. Larger systems may take eight chord iterations before
falling back, while small systems keep the four-iteration limit. No equations,
friction parameters, integration tolerances or algebraic acceptance thresholds
were changed. Starting small solves from the previous root was also tried but
did not improve runtime; extrapolated starting guesses are retained.

Final serial 15 m/s measurements were **18.21 s ramp**, **6.83 s step** and
**35.26 s four-cycle 1 Hz sine**. The previous accelerator's fresh sine comparison
took **43.27 s**. Earlier candidate sine trials took 33.63 s with the identical
CSV; elapsed-time variability is not a numerical difference. The earlier
accelerator's stored ramp/step timings were 22.22/8.34 s. Compilation and analysis
are excluded. Wider checks use two workers, so their timings are validation
observations, not serial speedup comparisons.

Wheel-load comparisons require care at a step's prescribed steering-rate jumps.
With `-noEventEmit`, interpolation between adaptive CSV samples smears the load
jump differently at exactly 1.00 and 1.02 s, creating apparent 1–2 N discrepancies.
`Tests/compare_response_solvers.py` retains those full-grid errors in the report
but excludes those two protocol-defined instants from force acceptance when step
output suppresses events. Acceleration/state comparisons remain unfiltered.
Away from the jumps, step loads agree to much less than 1 N. A separate run with
event emission and a 0.5 ms output grid checks the jump-output interpretation;
that check passes, with maximum wheel-load difference **0.014 N** on a common
0.5 ms grid and no excluded samples. This is a sampling qualification, not a
relaxed integration or solver tolerance.

Reproduce comparisons against a baseline with matching case names:

```sh
python Tests/compare_response_solvers.py --reference /tmp/baseline-response \
  --candidate /tmp/cached-response --output /tmp/trajectory-comparison.json
```

The portable record is `Tests/review_results/response_solver_small_systems.json`;
raw experiment output is in `~/.cache/mbd-response-speedup-v2/`. All nineteen
speed/direction/tolerance cases completed with matching termination outcomes and
state-event counts and no reported convergence failures. The scalar,
two-variable and larger-system harness checks both algebraic branches, event
invalidation, singular/nonfinite factors, exceptions and strict-tearing bypass.
The accelerator remains opt-in. This validation covers one vehicle architecture,
not all possible configurations or measured real-world fidelity.

### Sinusoidal and step sweep

`Tests/sweep_native_response.py` runs independent native processes and generates
an offline interactive `index.html`, raw CSVs, per-case logs and a provenance
report. The first sweep holds 15 m/s: eight sine frequencies from 0.25 to 4 Hz at
2° steering command; three repeats at 5°; and ±2°, ±5°, ±10° steps with a 20 ms
rise. Each sine runs eight cycles. These are command angles, not road-wheel angles.

```sh
python Tests/sweep_native_response.py \
  --build-dir /path/to/native-build \
  --solver-cache /path/to/cache-build \
  --output /path/to/sweep --workers 4
```

The final three complete cycles are resampled uniformly and fitted to a
fundamental plus constant offset. Acceptance requires less than 2% amplitude
variation, 2° phase variation and cycle-mean variation below 2% of fundamental
amplitude. Fit residual RMS relative to fundamental RMS exposes nonlinear
content. Do not detrend each cycle linearly: periodic higher harmonics can project
onto that trend and bias the fundamental. Failed cases do not contribute a
frequency-response estimate; provisional estimates have cross markers.

The first measured sweep completed all 17 cases in 148.7 s including a serial
pilot, with zero reported convergence failures. All six steps settled and all
11 sine cases met the cycle checks. Native peak RSS sampled every 100 ms was
approximately 317 MiB per process. The 5°/0.5 Hz sine took 142.3 s and dominated
the batch; this is not a matched serial/parallel scaling benchmark. The larger
amplitude produced measurable gain changes and harmonic distortion, so these
curves describe finite-amplitude response rather than a universal linear transfer
function. `Tests/review_results/response_sweep.json` retains numerical results;
raw traces and the HTML are in `~/.cache/mbd-response-sweep-20261125/` on the
benchmark machine. This remains an experimental runner, not BobSim UI integration.

### Yaw-moment diagrams

The dedicated yaw-fixture export and `Tests/native_ymd.py` generate steering /
sideslip contours from the full native DAE. The first 15 m/s grid accepted all
117 points in 34.4 seconds on one worker, with explicit locked/sliding-mode
checks. See [the formulation, benchmark and local validation](../../docs/native-ymd.md)
for the torque sign convention, branch dependence, reproduction commands and
remaining validation limits.
