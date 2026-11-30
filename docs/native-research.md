# Native operating-point research

> Historical research record: measurements below used the research checkout and
> calibrations recorded at the time. Porting these tools onto the current export
> stack does not requalify those timings or vehicle results. Regenerate the
> artifacts before using them to assess the current model. Local cache paths and
> `Tests/review_results/` references are provenance, not bundled artifacts.

Experimental GGV, DAE and runtime validation notes. Commands run from the
repository root. See [native wrappers](../Tools/native/README.md) for ownership
and [export tools](../Tools/README.md) for build entry points.

### Experimental MBD GGV search

`Tests/benchmark_python_ggv.py` extends the audited vehicle operating-point
benchmark to both steering directions, acceleration and mechanical braking:

```sh
OPENBLAS_NUM_THREADS=1 python Tests/benchmark_python_ggv.py \
  --system /path/to/vehicle_system --output /tmp/mbd-ggv \
  --speeds 5 10 15 20 25 30 35 40
python Tests/plot_python_ggv.py /tmp/mbd-ggv/report.json /tmp/mbd-ggv
python Tests/validate_python_ggv.py \
  --system /path/to/vehicle_system --report /tmp/mbd-ggv/report.json \
  --output /tmp/mbd-ggv-transients --speeds 15 --angles 0 45 90 135 180 270 315
```

The new benchmark also requires SciPy; plotting requires Matplotlib. It consumes
an existing binary and runs serially. Its default grid contains 16 acceleration
directions at speeds 1, 2.5, 5, 10, 15, 20, 25, 30, 35, 40, 41 and 41.5 m/s.
`--resume-report /path/to/report.json` reuses verified rays only when the binary
hash and operating bounds match, retaining previous attempts and provenance.
The budget applies per numerical solve, not per complete ray. Equality and
inequality Jacobians share compiled evaluations to reduce runtime.
`ggv.csv`, `ggv.png` and `ggv.pdf` contain the sampled local
boundaries. Unresolved directions remain gaps; no ellipse, left/right reflection,
or interpolation across missing solutions supplies uncomputed points.

The speed coordinate is horizontal ground-speed magnitude. Longitudinal and
lateral acceleration are resolved along and perpendicular to horizontal travel,
not the pitched/rolled chassis axes. At a point with speed V, longitudinal
acceleration ax and world-vertical yaw rate r, the closure uses growth=ax/V,
world acceleration = cross({0,0,r}, velocity) + growth*velocity, and yaw-rate
derivative = growth*r. Wheel and differential spin rates also have derivatives
growth*spin. Thus the search retains wheel/driveline inertia and the yaw acceleration
of a constant-curvature, constant-sideslip maneuver. It does not incorrectly force
all derivatives to zero during acceleration or braking.

Suspension deflection, tire relaxation displacement, motor torque-actuator state
and battery polarization are equilibrated at each frozen operating condition;
SOC stays at its initialized value. Their actual evolution as speed/load changes
is checked with short transients, not assumed to vanish along an entire trajectory.
This is an instantaneous quasi-steady approximation using compiled MBD equations,
not an exact accelerating relative equilibrium or proof of timescale separation.
It retains the reference 0.85 sliding/static friction ratio and default calibration.

Each ray starts with continuation from a verified zero-acceleration point and then
maximizes its acceleration radius under the MBD constraints. The signed pedal
selects drive or braking without overlapping commands. The search includes
nonnegative normal loads, forward wheel rotation, the applicable differential
friction branch, pedal bounds, the configured `pVehicle.motor.rpm_max_peak` as an
explicit operating ceiling, and a configurable handwheel bound. The default
`--max-handwheel-deg 120` matches the existing native maneuver study limit in
`Drivers.Internal.Maneuver`; it is an operating policy, not a measured steering
stop. The RPM reference is likewise applied as a study constraint, since the
compiled torque law does not itself enforce a hard speed cutout. The result is
for the model's initial/peak operating state, not a continuous thermal rating.
`--continuation-radius` controls the initial continuation distance (default
6 m/s2; 12 m/s2 is useful for the higher-speed slices). Subsequent optimization
advances its numerical radius ceiling in 4 m/s2 stages to avoid large assembly
configuration jumps. These intermediate ceilings are never reported as physical
boundaries. A slowing vehicle can still need positive drive to offset tire scrub;
failed Newton solves retry both pedal signs, retaining assembly failures in the
report. Failed locked roots can seed a sliding solve when static capacity is
exceeded; only a subsequent fully converged physical point is accepted.

At zero differential slip, the solver can enumerate a fresh locked branch and
verify its static torque capacity. This avoids pretending that continuous states
alone restore the friction state machine's hidden history. All mode changes and
rejected attempts remain in the report; enumeration does not establish dynamic
reachability. Interior stationary candidates receive neighboring equilibrium
solves on both sides of the branch to check for a local maximum. At the compiled
controller's power-request ceiling, a plateau is permitted only when neighboring
feasible points do not produce higher acceleration. Active operating bounds
receive an outward tangent check. No global-optimum
or global-stability claim follows from this local test.

The short validation script initializes the appropriate friction branch and runs
CVODE with events and constant commands. It caps the horizon at 0.1 s and at an
expected 5% speed change (`--speed-fraction` can shorten that), records actual path-frame acceleration, normal loads,
RPM and mode changes, and reports failures explicitly. Its local-consistency flag
requires a completed run, small initial acceleration error, and endpoint error
below 5% of the target acceleration magnitude (with a 1 m/s2 floor). This numerical
check is not hardware validation, a cold-start settling test, or a durability test.
At a power-limited point, acceleration normally changes as speed changes; compare
different horizons before interpreting an endpoint threshold failure as drift.
`load_rpm_bounds_respected` separately checks the transient's normal loads and
motor speed. A constant-command transient starting on the imposed RPM ceiling
can cross it immediately; the compiled motor has no hard cutout. Such a trace
can be locally consistent while failing the operating-bound check. Following
the envelope requires changing commands as speed changes.

The acceleration search cap is a numerical budget boundary, never a grip limit.
The benchmark requires positive speeds; this tire formulation does not model
static parking contact. The map remains conditional on the sampled speeds,
architecture, calibration, operating bounds and local branch found.
The radial search assumes a feasible zero-acceleration origin at each speed and
does not cover disconnected branches or speeds at which only deceleration is
feasible. A complete physical envelope additionally needs competing-branch
searches, denser speed/direction sampling and wider transient validation.

### Native DAE export (experimental)

`export_dae_system.py` exports OpenModelica's native index-reduced DAE residual
code and a Python package, without FMI. Algebraic unknowns remain arguments to
`F(t, x, xdot, z, inputs)`; residual evaluation does not solve them internally.
The generated C sources, variable names, residual ordering, CSC sparsity and
column coloring remain available in the package. This is a compiler-transformed
DAE, not the original unreduced high-index Modelica equations.

```sh
python Tools/export_dae_system.py MyVehicle /path/to/native_vehicle \
  --source /path/to/MyVehicle.mo --jobs 2
OPENBLAS_NUM_THREADS=1 python Tests/benchmark_native_dae.py \
  /path/to/native_vehicle /path/to/new-benchmark
```

With the package's parent on `PYTHONPATH`:

```python
from native_vehicle import load

system = load()
print(system.state_names, system.algebraic_names, system.input_names)
point = system.solve_consistent()  # holds x and the initialized mode fixed
residual = system.residual(0, point['x'], point['xdot'], point['z'])
jacobian = system.jacobian(0, point['x'], point['xdot'], point['z'])
```

The consistency solve jointly adjusts derivatives and algebraic variables using
sparse LU and a damped Newton iteration. It does not impose steady state.
`jacobian(..., derivative_factor=1/h)` gives the backward-Euler Newton matrix;
`state_factor=0, derivative_factor=1` gives the consistency matrix. Derivatives
are numerical and use compiler coloring; they are not analytic derivatives.
Symbolic DAE differentiation currently fails for the reference vehicle's table
and tire function derivatives, whereas numerical sparsity generation succeeds.

The reference vehicle exposes 49 states, 2,571 algebraic unknowns, 2,620 residuals,
31,548 structural Jacobian entries and 113 colors. Two fresh-process checks
obtained byte-identical consistent points with maximum residual 1.14e-12 after
three corrections (about 0.63 seconds). Residual evaluations took approximately
1.6 ms and colored Jacobians 198 ms on the development machine. These measure
initial consistency, not a steady-state envelope or complete GGV runtime.

The interface freezes the active discrete mode and restores its variable,
pre-value and relation arrays before each residual trial. `update_mode(...)`
explicitly invokes native event iteration and returns any reset continuous
states. The caller must then re-solve and check admissibility. `read(names)`
reads continuous outputs evaluated with the residual, including aliases;
`mode_signature()` fingerprints the discrete integers, Booleans, relations and
their pre-values. This is not a general event-localizing time integrator.
Transient checkpoint import is not implemented. `frozen_checkpoint()` and
`restore_frozen()` copy the residual interface's frozen variable, pre-value and
relation arrays within the owning instance. Evaluate a residual after restoration
before reading outputs or mode signatures. These snapshots support rejected-trial
rollback, not time-integrator restart. A compiled latch regression verifies that
a rejected event can be rolled back and triggered again.
The existing FMI GGV runner remains separate.

Residual translation units now use `-O2 -ffp-contract=off`, overriding the
compiler-generated per-function optimization disable attribute. Initialization
and event runtime code retain their compiler defaults; fast-math is not enabled.

### Native quasi-steady operating-point pilot

```sh
OPENBLAS_NUM_THREADS=1 python Tests/benchmark_native_operating_points.py \
  /path/to/native_vehicle /path/to/new-drive-pilot
OPENBLAS_NUM_THREADS=1 python Tests/benchmark_native_operating_points.py \
  /path/to/native_vehicle /path/to/new-brake-pilot --braking
OPENBLAS_NUM_THREADS=1 python Tests/validate_native_operating_point.py \
  /path/to/native_vehicle /path/to/new-validation --ay 4 --step .001
```

The pilot carries the existing 49-state quasi-steady closure into a coupled DAE
Newton system. Cyclic/gauge derivatives are explicit unknowns, halfshaft twist
rates vanish, and wheel/body rates follow fixed-curvature acceleration targets.
It uses compiler sparsity for the algebraic block and compiler dependency data
for output constraints. Modified Newton reuses a factorization while contraction
remains adequate. Friction transitions invoke the native state machine between
solves, followed by another continuous solve and checks of torque capacity,
sliding friction, loads, wheel rotation, pedal, steering and RPM limits.

At 15 m/s, all ten requested drive, braking and cornering points passed these
checks, with point times of 0.52--2.28 seconds including mode stabilization but
excluding initialization/seed acquisition. The optimized and unoptimized builds
produced identical solution vectors. The three easy locked-mode FMU reference
solves were still faster (0.16--0.34 seconds); their state/control vectors agreed
with the native solves within 2.2e-11. These are interior operating points, not
boundary maxima, and do not establish a full-GGV speedup.

`--targets` accepts explicit `ax ay` pairs. A higher-load continuation at 15 m/s
accepted 8, 12 and 16 m/s2 lateral acceleration in 1.49, 1.51 and 1.90 seconds.
The jump to 20 m/s2 failed its Newton line search; that failure does not establish
the physical grip boundary. The chain stops at its first failed point because
event iteration may have changed the active mode. Higher-load points have only
the algebraic/physical checks, not the short transient checks reported below.

Cold guesses at zero motor power produce a singular first linearization in this
formulation. The pilot explicitly seeds positive or negative motor power and
solves DAE consistency before trimming. This is a numerical branch seed, not a
settling transient or evidence of reachability from rest.

The short validator uses backward Euler for 20 ms and stops on physical mode
changes, state resets or changed residual equations after native event iteration.
Inactive relation-guard refreshes are retained only when the discrete variable
values, state and converged equations remain unchanged. Drive, braking and sliding
cornering passed local checks; halving the cornering timestep from 2 ms to 1 ms
reduced the maximum acceleration discrepancy from 5.31e-5 to 2.77e-5 m/s2.
This short implicit transient check is not a stability proof, hardware validation
or a substitute for longer event-aware validation near envelope boundaries.

The native runtime permits one instance on one thread per process; independent
workers require separate processes, and process exit releases runtime resources.
The exported package requires NumPy, SciPy and the same local OpenModelica C
runtime used to build it. It is a local research artifact, not a portable wheel.
Native initialization can leave DAE-only algebraic variables inconsistent, so
use the explicit consistency solve before interpreting the initial point.

### Native radial envelope benchmark

```sh
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python Tests/benchmark_native_ggv.py \
  /path/to/native_vehicle /path/to/new-ggv-benchmark --workers 8 --budget 20
```

This research runner attempts 16 directions at 12 speeds with isolated native
workers. Speeds above 15 m/s now bootstrap at 15 m/s and continue the origin in
steps of at most 5 m/s; this avoids singular high-speed cold guesses. It includes initialization, consistency seeds, event iteration,
rejected trials and worker startup. The budget is checked between operating-point
solves; an in-progress solve can exceed it. Compilation is excluded. Each ray
retains its complete attempt history and best feasible point. Failed roots remain
unresolved and are never relabeled as grip limits.

Near pedal or steering limits, a sparse bordered system solves the acceleration
radius and operating point together with the active control constraint. Event,
physical and inward-feasibility checks follow. Converged infeasible roots can also
bracket an operating constraint. Neither method establishes a global maximum. For numerical endpoints away from
active controls, `native_ggv_boundary.py` solves the sparse stationary-radius
system: the DAE residual vanishes, its ray Jacobian has a normalized null tangent,
and that tangent has zero radial component. Directional differences form the
second-derivative action; dense Hessians are not constructed. Two nearby physical
roots must have smaller radii before a local peak is accepted. Neighbor offsets
adapt to avoid crossing a friction-mode boundary or accepting an unresolved flat
curve. A stationary minimum is explicitly rejected by regression coverage.
There is still no general competing-branch enumeration, continuation of complete
boundaries across velocity, or new transient validation in this runner. An incomplete report
is a measured search attempt, not the runtime of a successfully generated GGV.

The first 192-ray cold-start native run took **274.02 seconds with eight workers**
(including process startup and rejected work). It returned 24 local active-control
points, 106 origin failures, 48 budget exhaustions and 14 unresolved numerical
endpoints. Across recorded radial/origin attempts, 497 of 799 points were accepted;
the median accepted correction took 1.13 seconds. This did not generate a complete
GGV. The 24 control points have event, physical and inward-feasibility checks;
they have not received an independent outward-optimality or transient audit.

The subsequent runner tries both initial power signs and reduces initial lateral
steps with speed. At 20 m/s, a -1 m/s2 target needs positive throttle (about 0.0209),
so a braking-only seed was incorrect. An eight-ray follow-up established seven
origins (including both previously failed 20 m/s braking targets), but still only
two control boundaries; the remaining peaks need a better boundary formulation.

Native velocity continuation separately accepted zero-acceleration operating
points at 15, 20, 25, 30, 35, 40, 41 and 41.5 m/s. Cold origins at 30 m/s and above
had failed; carrying the preceding state resolved them. Reproduce with:

```sh
OPENBLAS_NUM_THREADS=1 python Tests/benchmark_native_operating_points.py \
  /path/to/native_vehicle /path/to/new-speed-chain --targets 0 0 \
  --continuation-speeds 20 25 30 35 40 41 41.5
```

This is an operating-point seed chain, not velocity continuation of envelope
maxima. That intermediate pass did not rerun the full grid; the regeneration below records the subsequent full sweep. Review
measurements and source hashes are in `Tests/review_results/native_ggv.json`.

A subsequent boundary-solver pass recovered all eight sampled axis directions
(drive, brake and both turns at 15 and 30 m/s), assembled across three development
runs. At 15 m/s the radii are 11.63847, 16.66811, 17.27236 and 17.40138 m/s2;
at 30 m/s they are 6.43619, 21.28039, 22.79793 and 23.62607 m/s2 respectively.
The six braking/lateral peaks pass two physical lower-radius neighbor checks.
The drive cases retain active-control and inward-feasibility checks.

A fresh eight-case intermediate run recovered six boundaries in 77.68 seconds
with four workers; subsequent targeted corrections recovered the two braking
cases. Selected final ray costs span 12.59--43.16 seconds including cold startup,
seeding and searches. These selected costs are not a fresh complete-grid timing.
The 15/30 m/s braking cases took 22.31/36.59 seconds; their peak solves and audits
accounted for 8.80/9.02 seconds. No sub-minute full-GGV claim is supported.

The braking correction normalizes the null tangent using its largest continuous
state component, avoiding an ill-conditioned fixed normalization coordinate.
Sparse Newton factors are reused only while convergence remains adequate;
braking fold corrections currently refresh each iteration. Augmented fold
convergence uses a 1e-6 tolerance; accepted physical roots retain the existing
1e-6 raw residual and unchanged friction/load/control checks. Source hashes,
per-case audits and the distinctions between runs are retained in
`Tests/review_results/native_ggv_boundaries.json`. Twenty-five focused tests pass,
including an analytic fold, minimum rejection and compiled event rollback.
No Modelica equations or calibration were changed. Longer transient validation,
combined directions, RPM-limited boundaries and shared boundary continuation
across velocity remain to be completed.

### Regenerated native GGV grid

A fresh 192-direction sweep of the updated native solver took **808.62 s** with
eight workers and resolved **123/192** local endpoints. A separate 69-case recovery
batch took **85.61 s** and recovered another 37 endpoints, for **160/192** total.
The sum of batch wall times is **894.22 s (14 min 54 s)**. Compilation, earlier seed
production and inspection time between batches are excluded. This was a shared
development machine; plot export and two short recovery probes overlapped the
fresh batch. It is not an isolated hardware-throughput measurement.

Recovery reads continuous solutions from the prior reference map only as initial
guesses. It does not load an FMU or copy old boundaries into the result: native
DAE consistency, operating-point, event and physical checks are repeated, followed
by a native control-bound or local-peak audit. A recovered local boundary inside
a known feasible point is rejected. The final set contains 89 two-neighbor-audited
peaks, 62 active-control endpoints and nine operating-bound brackets. All accepted
raw physical residuals are below 1e-6 (maximum 9.53e-7).

The map remains incomplete. Twenty-nine unresolved directions are at 1, 2.5 or
5 m/s; the others are 25 m/s at 67.5/292.5 degrees and 35 m/s at 247.5 degrees.
Unresolved numerical endpoints are not interpreted as grip limits, and the plot
leaves gaps open. No new transient or measured-vehicle validation was performed.

`Tests/review_results/native_ggv_regenerated.json` records timings, provenance,
per-direction audits and comparison with the previous reference map. The adjacent
PNG and CSV contain the regenerated results. The self-contained interactive HTML
and PDF are in `~/.cache/boblib-native-ggv-regenerated-recovered/plots/`; raw fresh
and recovery reports are retained in the corresponding cache directories.
`Tests/plot_native_ggv.py` regenerates these exports without mixing prior FMU
endpoints into the native data. `Tests/recover_native_ggv.py` records seed provenance
and each rejected recovery attempt separately.

### Velocity continuation benchmark

`Tests/benchmark_ggv_continuation.py` compares fresh independent rays against
warm-start and tangent-predictor/modified-Newton chains across velocity. Example:

```sh
OPENBLAS_NUM_THREADS=1 python Tests/benchmark_ggv_continuation.py \
  --system /path/to/export --seed-report /path/to/ggv/report.json \
  --output /path/to/new-benchmark --speeds 15 16 17 \
  --angles 0 45 90 135 180 225 270 315 --workers 2 --baseline
```

The first speed must have verified rays in the seed report, from the same FMU.
Those existing operating points bootstrap every method; their historical solve
cost is reported separately, not included in the new incremental wall times.
This experiment does not remeasure a transient bootstrap or a full surface.

The predictor solves `J dy/dV = -dF/dV`. The corrector reuses an LU factorization
until contraction deteriorates. Its line search scales residual rows by their
initial Jacobian norms; convergence still requires the original unscaled
residual below 1e-7. A transverse section closes the underdetermined ray equations
at interior peaks; active controls or the RPM ceiling close constrained sections.
SLSQP then refines the new boundary, followed by the existing physical, local
maximum/outward-tangent, and FMI event-mode checks. Thus this is a continuation
prototype with boundary optimization, not a direct Newton solve of all boundary
optimality equations. Derivatives are finite differences of the compiled MBD
residual, not exported analytic Jacobians.

Each angular chain owns a persistent FMU and replays friction history rather
than copying hidden discrete flags. Independent chains can run in separate
Python processes; threads only supervise process launch. Failed continuation
falls back to the original independent ray search, including its full cost and
any unresolved result. Reports retain per-point errors, Newton iterations,
factorization counts, compiled RHS costs, and final rays for transient validation.
Compilation and initial seed acquisition are excluded from incremental timings;
worker startup and fallback are included. These are locally verified branches,
not proof of a global envelope or hardware agreement.

### Adaptive native GGV angular sampling

`Tests/adaptive_native_ggv.py PACKAGE REPORT OUTPUT --speeds 2.5 --max-new 16`
refines an existing report in bounded batches. It ranks cyclic angular intervals
using a three-point curvature estimate (`curvature * chord_length² / 8`),
normalized shape evidence from the nearest available reference-speed slice,
changes in the limiting constraint, unresolved endpoints, and maximum angular
spacing. Selected intervals are bisected; priorities are recomputed after each
batch. `--error` is an estimated acceleration-plane chord error in m/s² (default
0.1), not a certified interpolation or physical-model error. `--min-angle`
(default 2°) and `--max-new` bound refinement. `--plan-only` writes the ranked
proposals without running the model.

Reference points only guide sampling. Each new direction currently runs the
existing independent native radial solver, including its physical/event/boundary
checks; the sampler does not yet warm-start from neighboring native endpoints.
Failed solves remain explicit gaps and are not treated as zero-radius boundaries.
Original rays and timings are retained, with incremental refinement timing and
selection reasons stored separately. A resolved sample set does not establish
angular convergence, a global envelope, or transient stability. Inspect
`angular_refinement_pending` to see remaining requested refinement.

The plot exporter supports unequal angle grids at each speed and
`--min-speed 2.5` to omit the 1 m/s slice without modifying the raw report.

The initial two-point 2.5 m/s pilot selected 168.75° and 191.25° around the
braking tip. Both native solves reached accepted active-control boundaries in
15.55 s batch wall time on two workers, excluding the existing base report and
compilation. Raw residual maxima were 1.01e-8 and 1.60e-8. The new acceleration
points are (-9.4195, 1.8737) and (-9.4266, -1.8751) m/s², approximately 0.832 m/s²
from the respective old chord segments. This demonstrates useful local
refinement, not completed angular convergence. The next ranked directions are
174.375° and 185.625°. Raw results and selection provenance are in
`~/.cache/boblib-native-ggv-angular-pilot/report.json`.

Polygon turns are also measured explicitly as the change in edge direction at
three consecutive resolved vertices. `--turn-angle` (default 60°) marks sharp
vertices and requests refinement on both adjacent intervals, independently of
the smooth-curvature chord estimate. Candidate records include the vertex angle,
turn angle, and turn per mean adjacent edge length. Missing endpoints break the
polygon; no turn is inferred across a gap. These are diagnostics of the sampled
polygon, not evidence that the underlying boundary has the same corner. A turn
that persists as its adjacent intervals shrink may represent an actual active
constraint transition; smooth rounding and unresolved branches remain possible.

The subsequent turn-guided pair (174.375°, 185.625° at 2.5 m/s) resolved two
verified local peaks in 46.07 s batch wall time with two workers; individual
worker times were 42.11 s and 46.07 s. The acceleration points were
(-14.0136, 1.3802) and (-14.0764, -1.3864) m/s², with raw residual maxima
2.90e-9 and 1.53e-7. The sampled turn at 180° decreased from 143.07° to 71.28°;
this reveals rounding but does not establish angular convergence. The two
incremental refinement batches total 61.62 s, excluding the base sweep and
compilation. Evidence: `~/.cache/boblib-native-ggv-angular-turns/report.json`.

### Native 25 m/s power-limited gaps

The unresolved 67.5° and 292.5° directions encountered a singular free-pedal
Jacobian near power saturation. The controller clips commanded torque against
its speed-dependent power limit, so increasing pedal ceases to provide an
independent direction for a fixed-acceleration Newton solve. The bordered
active-control solve now initializes at the fixed full command, with acceleration
radius free. Inward verification retains a seed below saturation. Positive-drive
radial searches test this fixed-command solve when an outward bracket forms,
rather than requiring pedal >0.95 before considering a control limit. Native
physical/event acceptance thresholds and the vehicle equations are unchanged.

A fresh two-worker run resolved both directions in 17.805 s including cold
initialization and continuation (excluding compilation). Radius values were
19.8477643 and 19.9495237 m/s²; raw residuals were 2.65e-8 and 1.04e-7, and
both passed inward physical checks. Recovery from prior continuous guesses also
resolved both in 4.826 s; this separate measurement excludes prior seed production.
All 16 originally requested directions at 25 m/s now have local boundaries;
angular convergence and global/transient validation are not implied.

Raw cold results: `~/.cache/native-25-cold-fixed/report.json`. Merged plot report:
`~/.cache/boblib-native-ggv-gap-repaired/report.json`, preserving earlier failures
and incremental timings. Eleven focused checks pass, including an analytic
saturated actuator whose free-command Jacobian is singular and a rejection case
where the inward point fails physical verification.

### Fresh regeneration starting at 5 m/s

A fresh 160-direction sweep using the saturation fix covered speeds
5, 10, 15, 20, 25, 30, 35, 40, 41, and 41.5 m/s at 22.5° angular spacing.
On eight workers, the cold sweep took 703.969 s and resolved 146/160 directions.
Native re-solves seeded from prior continuous solutions added nine endpoints
in 34.097 s: 155/160 total, with 738.066 s (12 min 18 s) combined solver wall
time. Compilation, prior seed generation, inspection between batches, and
plot export are excluded. This remains a shared-machine measurement.

The four unresolved 5 m/s directions are 22.5°, 45°, 315°, and 337.5°; the
remaining 35 m/s gap is 247.5°. All other speed slices have 16/16 local endpoints,
including the two repaired 25 m/s power-limited directions. No old endpoint is
copied into the regenerated map. This is a fixed-angle baseline, not an
angularly converged envelope; no adaptive extra points were run in this sweep.

Raw reports: `~/.cache/boblib-native-ggv-from5-fresh/report.json` and
`~/.cache/boblib-native-ggv-from5-recovered/report.json`. The latter directory
contains standalone HTML, PNG, PDF and CSV exports under `plots/`. The cold
solver source snapshot is in the former directory under `source/`.

### Closing the final five gaps and transient validation

The remaining four 5 m/s directions have native control-limited endpoints:
22.5°/337.5° reach full pedal, and 45°/315° reach the ±120° handwheel bound.
`control_bounds` tests control limits from the continuous branch, rolls back
failed trials, and retains inward physical verification. Seeded native recovery
resolved all four in 8.836 s on four workers. At that stage, cold low-speed radial
searches selected a different branch and failed; later native startup work is
described below. The 35 m/s, 247.5° cold search resolved with a larger budget in 81.649 s.
`~/.cache/native-ggv-closed/report.json` merges the five closures, preserves prior
failures and source paths, and has 160/160 sampled local endpoints.

A restart into sliding friction must reproduce its release history. Recovery now
replays earlier continuous points through native consistency solves and event
iteration, then checks that the differential mode matches the reference.
Without replay, the 15 m/s lateral case could settle on a different locked branch
whose boundary radius differed by 4.119 m/s². With replay, the 15 m/s lateral and
35 m/s braking/cornering boundaries match their mapped radii to numerical
precision. The two replay recoveries took 30.280 s on two workers. Continuous
state/control seeds are now retained in native trim rows for subsequent native
reuse; a seed alone does not encode discrete friction history.

When reconstructing an existing native map, its differential mode takes
precedence over the old continuous seed's mode. This matters at 5 m/s: the native
control-limited endpoints are locked, while the old seed file's interior points
describe a released branch. `recover(..., expected_mode=...)` targets the mapped
branch and verifies the resulting boundary mode. Without an explicit target,
recovery preserves the source mode. Validation rejects a mode mismatch even if
the acceleration radius happens to match.

`Tests/validate_native_ggv.py PACKAGE REPORT PRIOR OUTPUT` reconstructs native
boundaries in isolated processes, checks agreement with mapped radii, and runs
constant-command native backward-Euler transients at successively halved steps.
The horizon is at most 0.1 s and limits expected speed change to 5%. Initial
acceleration must match within 1e-4 m/s²; acceleration drift must remain within
5% of max(1, target magnitude), and final acceleration must agree across timestep
refinement within 0.5%. Raw residual acceptance remains 1e-6. Active events are
reported as failures of this fixed-mode check, not silently traversed. Cold
reconstruction is available when a warm reconstruction fails.

Numerical reproduction and remaining inside operating limits are separate fields.
A top-speed acceleration point can reproduce its instantaneous acceleration yet
cross the 6500 rpm limit under held commands. This is explicitly classified as
`reproduced_rpm_boundary_exit` and is never marked `accepted` for sustained
operation. None of these short seeded checks establishes cold-start reachability,
long-term stability, or agreement with measured vehicle data.

The consolidated check now numerically reproduces all 160 sampled endpoints:
153 remain within operating limits, and seven positive-acceleration directions
at 41.5 m/s are RPM-limit exits (0°, 22.5°, 45°, 67.5°, 292.5°, 315°, 337.5°).
The source traces, failed attempts, follow-up provenance and report hashes are in
`~/.cache/native-ggv-closed/transient_validation.json`. The initial 149-case batch
took 3021.003 s on eight workers; targeted reconstruction/refinement checks were
additional, sometimes overlapping batches. These validation costs are separate
from GGV generation. Two high-speed workers timed out at 360 s under shared load;
isolated cold retries with 80/160 steps passed in 297.133 and 273.057 s.

Coarse backward-Euler steps fail on some stiff cases. Acceptance requires two
successful successive refinements, up to 80/160 steps in the difficult cases.
A saved comparison trace is reused only after matching compiled-model hashes,
native continuous state, physical outputs, differential mode, horizon and step
sequence. Initial failures remain in the evidence; a finer successful step alone
does not establish timestep convergence.

Held commands can change available acceleration as speed changes. Optional
`--compare-evolving` compares the terminal transient acceleration to a new native
quasi-steady solve at the achieved speed, with pedal and steering fixed. Initial
target drift remains separately reported. In the 25 m/s straight-line case,
speed reaches 25.8714 m/s: transient acceleration is 8.47975 m/s² versus the
new fixed-command prediction of 8.46048 m/s² (0.23% difference). The initial
target was 8.94162 m/s². Coordinate references must survive friction-mode
iteration for this terminal-pose comparison; resetting them introduced an
artificial constraint residual. A regression now covers reference preservation.

### Sparse Jacobian runtime work

`System.algebraic_jacobian` evaluates only the compiler-declared algebraic block,
with a cached conflict-free coloring and vectorized CSC assembly. The vehicle
trim previously computed and discarded the state block before finite-differencing
its own kinematic closure. The requested submatrix needs 94 colors instead of
113. Full transient Jacobians retain the original compiler coloring. Native trim
also caches immutable compiler dependencies per native instance, while keeping
coordinate references, free derivatives and differential modes per solve.

`Tests/benchmark_native_jacobian.py` compares both implementations on identical
frozen native states, alternates measurement order, and checks matrix agreement.
Five-repetition medians were 0.2601 → 0.2119 s straight and 0.2630 → 0.2099 s
cornering: 18.5–20.2% less matrix-construction time. Both full matrices and the
algebraic blocks were bitwise identical in these checks. The compiled nonlinear
DAE fixture additionally checks both algebraic branches. This is a microbenchmark,
not a full-GGV timing. Raw results: `~/.cache/native-jacobian-comparison.json`.

Matched end-to-end boundary solves, two repetitions in reversed order, gave the
following median process wall times (including process startup):

| Case | Original | Sparse/runtime cache | Reduction |
| --- | ---: | ---: | ---: |
| Cold 25 m/s, 67.5° power boundary | 18.057 s | 15.751 s | 12.8% |
| Cold 41.5 m/s, 0° RPM bracket | 23.095 s | 20.438 s | 11.5% |
| Seeded 5 m/s, 45° steering boundary | 8.660 s | 8.007 s | 7.5% |
| Seeded 15 m/s, 90° sliding differential | 16.351 s | 14.674 s | 10.3% |

Each pair returned identical radius, differential mode and maximum residual.
Seeded cases exclude seed production; the steering case explicitly targets the
native map's locked branch. Raw reports and the earlier wrong-branch attempt are
preserved in `~/.cache/native-runtime-paired/`. These samples do not establish a
new full-map runtime or the one-minute target. A sliding-differential transient
with the optimized runtime also passed: reconstructed state and physical outputs
matched the earlier trace bit-for-bit, and 40/80-step final accelerations agreed
within 0.000919 m/s² (tolerance 0.08636 m/s²).

### Native startup for the low-speed drive gaps

For longitudinally dominated drive at speeds up to 5 m/s, the cold runner now
tries the bordered control-limit solve from its native straight-running root
before radial continuation. Failure restores the original frozen state and
continues with the existing radial search. Lateral-dominated rays retain their
radial branch selection. This avoids requiring an older continuous seed for the
four previously missing drive/turn endpoints without changing the equations or
friction calibration.

The straight-running trim has a small steering alignment offset (about
0.000445 rad). Its sign incorrectly selected positive full lock for a requested
right turn. Control-bound candidates now prefer the requested lateral direction,
while retaining the opposite candidate for countersteering roots. Both still
require native root, event, physical and inward verification. Regression tests
cover both turn directions from a nonzero straight-running steering offset.

A fresh seven-direction low-speed drive sweep now resolves 7/7 in 45.759 s on
two workers, including initialization. Individual directions take 7.83–16.95 s;
the four former gaps take 9.69, 12.84, 13.39 and 9.89 s. All seven differential
modes match the mapped branches and maximum radius difference is below 1e-9 m/s².
This is a seven-direction 5 m/s subset, not a full GGV. Raw report:
`~/.cache/native-low-cold-verified/report.json`.

All four former gaps also pass the short transient comparison from native cold
startup, matching the earlier physical states/outputs and refining 40 to 80
steps. The three-case results and initial right-turn failure are preserved in
`~/.cache/native-ggv-cold-low-transients/report.json`; the corrected right turn
passes in `~/.cache/native-ggv-cold-low-right-verified/report.json`. This establishes
local reproduction from the new native initialization path, not physical
reachability from rest. Consolidated portable summaries of all 160 cases,
source hashes and measured runtime comparisons are in
`Tests/review_results/native_ggv_validation.json`. Twenty-one focused tests,
including the compiled nonlinear DAE fixture, pass; Ruff and `git diff --check`
also pass. No vehicle physics or friction calibration changed in this work.

### Native runtime context reuse and optional LTO

The Python bridge now caches the initializing thread's stack bounds. Previously
`MMC_TRY_TOP` rediscovered those bounds on every residual evaluation when Python
called without an existing OpenModelica thread context. Each call still creates
its own exception and stack-overflow jump buffers, and restores the caller's TLS
on both success and failure. The existing one-instance, owning-thread restriction
remains necessary. This changes runtime overhead, not equations, tolerances,
friction calibration, event iteration, or physical acceptance criteria.

`export_dae_system.py --lto` additionally enables GCC link-time optimization for
the generated DAE and model functions. Floating-point contraction remains disabled;
fast-math and reassociation are not enabled. The option is explicit because the
native build is compiler-specific. The ordinary export also benefits from context
reuse without requiring LTO.

In the isolated vehicle build, context reuse plus LTO reduced residual time from
about 2.1–2.2 ms to 0.214 ms. LTO alone took 1.479 ms. The initial consistent
state/derivative/algebraic-vector hash was unchanged. Full Jacobian assembly took
27.65 ms. These are microbenchmarks, not complete GGV timings.

Matched complete boundary solves, with two repetitions in reversed order and
process startup included, gave the following median times against the preceding
sparse runtime:

| Case | Previous | Context reuse + LTO | Speedup |
|---|---:|---:|---:|
| Cold 25 m/s, 67.5° | 16.003 s | 4.075 s | 3.93× |
| Cold 41.5 m/s, 0° | 20.964 s | 4.778 s | 4.39× |
| Seeded 5 m/s, 45° | 8.209 s | 2.975 s | 2.76× |
| Seeded 15 m/s, 90°, sliding | 14.924 s | 3.823 s | 3.90× |

All paired radii, differential modes and residual maxima were identical. Seeded
cases exclude seed production. Raw paired results are in
`~/.cache/native-runtime-context-paired/`; the residual microbenchmark is in
`~/.cache/native-context-initial-benchmark/`. Regression coverage includes native
math-error recovery, subsequent successful evaluation, owning-thread enforcement,
event rollback, and both regular and LTO exports.

The full eight-worker, 160-direction batch with this build took **127.836 s**
(152 resolved), plus **4.528 s** to recover the remaining eight using the same
prior-seed source as the earlier pipeline: **132.363 s total**, or **6.26×**
faster than the previous 828.551 s staged result. This includes process startup
and native initialization; it excludes compilation, transient validation, and
prior seed production. The earlier total also excluded seed production. The
comparison includes the already-tested low-speed startup improvements, so the
paired cases above better isolate the context/LTO change alone.

All 160 differential modes agree with the closed map; the maximum boundary
radius difference is 5.374e-11 m/s². Four representative transient reruns cover
5 m/s steering, 15 m/s sliding, 25 m/s power limitation and the 41.5 m/s RPM
boundary. All four reproduce numerically: the first three stay within bounds,
while the fourth correctly remains an expected RPM-limit exit. This rerun does
not repeat the entire 160-case transient suite. The portable summary is
`Tests/review_results/native_runtime_context.json`; full maps are under
`~/.cache/native-ggv-context-{full,recovered}/` and transient traces under
`~/.cache/native-context-transients/`.

An additional **isolated, non-default experiment** used the exported equation
metadata and generated-C references to reevaluate only the dependency closure of
a finite-difference perturbation. It took 93.459 s for the fresh batch and 3.826 s
for recovery: **97.285 s**, or **8.52×** the previous staged pipeline's speed.
All 160 boundary modes matched, and the maximum radius difference remained
5.374e-11 m/s². Initial scalar perturbations (all 2,672 state, derivative,
algebraic and input coordinates), 600 grouped random perturbations at three
operating points, and complete trim Jacobians matched full evaluation bitwise.

This prototype is not wired into the exporter or used by default: recognizing
all generated-code layouts and side effects, and correctly restoring discrete
outputs at pending event edges, need further review. Its source and results are
preserved under `~/.cache/native-dependency-trial-experiment/`; the safe default
change above always evaluates the complete residual. Do not equate the
prototype's speed with a fully validated general DAE export capability.

### Dependency-limited trials and amortized initialization

The corrected dependency-trial exporter and batched native runner complete the
same 160-direction vehicle GGV in **61.223 s** on eight workers: **57.646 s** for
152 fresh boundaries plus **3.577 s** for eight recoveries. This is **13.53×**
faster than the original 828.551 s staged pipeline and **2.16×** faster than the
132.363 s context/LTO build above. These are measured runs, not a guarantee for
other vehicles or machines. Timing includes process startup and native
initialization, and excludes compilation, transient validation and prior seed
production, as did the comparison baseline.

Export with `--dependency-trials --lto` to enable the experimental path. Only
finite-difference trials evaluate a reduced equation set; baseline residuals,
convergence checks and native event handling retain full evaluation. Dependencies
come from compiler metadata and actual generated-C storage references. The
ordered dispatcher honors compiler evaluation guards, excludes discrete-only
calls, recognizes indexed `STATE(n)` annotations and restores conditional output
storage before each trial. Unsupported generated layouts, internal nonlinear or
linear solves, clocks, delays and dynamic state selection are rejected. External
functions must be deterministic for fixed inputs. This remains an opt-in research
facility: validate each new model/compiler layout against full evaluation before
using its results.

`benchmark_native_ggv_batches.py` amortizes initialization across independent rays
with the same immutable initialization configuration. Each process owns one native
instance on its initializing thread. Every ray restores the initial frozen arrays
and evaluates the full initial residual; it does not inherit the preceding ray's
operating point. These arrays are residual workspace, not a serialized integrator
checkpoint. For an exported package, the benchmark and recovery commands are:

```bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python Tests/benchmark_native_ggv_batches.py \
  /path/to/package /tmp/ggv-fast --workers 8
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python Tests/recover_native_ggv.py \
  /path/to/package /tmp/ggv-fast/report.json \
  Tests/review_results/python_ggv.json /tmp/ggv-fast-recovered --workers 8
```

All 160 differential modes match the previous closed map. Maximum boundary-radius
difference is 5.374e-11 m/s²; maximum absolute difference across the reported
physical outputs is 3.469e-7 (outputs have different units). The previous compact
map did not retain full state vectors, so this comparison does not assert full
state equality. Separately, complete trim Jacobians and 600 grouped random
perturbations at three locked/sliding operating points match full residuals,
outputs and discrete modes exactly. The compiled nonlinear fixture additionally
covers tuple/array outputs, indexed state references, discrete event thresholds,
stale trial baselines and native error recovery. Twenty-five focused tests pass;
Ruff and `git diff --check` pass. No Modelica physics, friction calibration,
solver tolerances or physical acceptance criteria changed.

Portable timings, per-case comparisons, dependency verification and source hashes
are recorded in `Tests/review_results/native_runtime_fast.json`. Raw final maps
are under `~/.cache/native-ggv-trials-v3-batched{,-recovered}/`, and the numerical
verification is `~/.cache/native-trials-v3-verification.json`.

The final corrected build also completed a fresh **160-case transient sweep** in
317.873 s, separate from map-generation time. All 160 reproduce numerically:
153 remain within operating bounds and seven reproduce the expected RPM-limit
exit at 41.5 m/s. Backward-Euler refinement checks use 20/40/80/160 steps with
native event handling and the evolving-mode comparison. These are local,
constant-command checks over horizons no longer than 0.1 s, not evidence of
long-term stability or physical reachability from rest. Raw traces and refinement
results are in `~/.cache/native-ggv-trials-v3-transients/report.json`.

### Trim Jacobian block assembly and invariant reuse

The next optimization reduces Python work without changing derivative formulas:
assemble the custom finite-difference columns into two sparse blocks rather than
constructing a sparse matrix per column, and reuse unpacked kinematic derivatives
for perturbations that cannot change them. State coordinates affecting orientation,
velocity or spin still recompute the kinematics, as does the yaw-rate column.
Free derivative and actuator columns update their corresponding vectors explicitly.
The existing vehicle state-layout check remains required. This optimization is
in the experimental native vehicle trim runner, not the generic exported DAE.

`Tests/benchmark_native_trim_jacobian.py` retains the original columnwise algorithm
as a numerical and timing reference. Twelve alternating-order repetitions at each
15 m/s operating point measured the following median Jacobian times:

| Lateral acceleration | Original | Block assembly | Blocks + invariant reuse |
|---|---:|---:|---:|
| 0 m/s², locked | 26.13 ms | 23.34 ms | 18.99 ms |
| 8 m/s², sliding | 28.25 ms | 23.62 ms | 20.19 ms |
| 16 m/s², sliding | 26.04 ms | 22.38 ms | 18.50 ms |

These are single-process microbenchmarks. Sparse indices, column pointers and
values match exactly across all three implementations at 18 root/off-root vectors,
including both sides of the signed-pedal switch. No finite-difference step,
friction calibration, event behavior or convergence tolerance changed.

The full eight-worker map took **49.853 s**, resolving 152 directions, followed by
**3.625 s** for the same eight seeded recoveries: **53.478 s total**, a **12.65%**
elapsed-time reduction from 61.223 s. All 160 boundary radii, retained states,
physical outputs, differential modes and result classifications match exactly.
Timing includes process startup and native initialization, but excludes compilation,
transient validation and prior seed production. Twenty-five focused regression
tests, Ruff and `git diff --check` pass. The full transient sweep was not repeated
for this change; the comparison map is the previously transient-validated build.

The portable record is `Tests/review_results/native_runtime_jacobian.json`; raw
runs are `~/.cache/native-ggv-jacobian-blocks{,-recovered}/`. Reproduce the Jacobian
comparison with:

```bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python Tests/benchmark_native_trim_jacobian.py \
  /path/to/package /tmp/trim-jacobian-comparison.json --repetitions 12
```

Further candidates, not implemented or benchmarked here, are native batching of
finite-difference trials to amortize Python/ctypes overhead, and generated sparse
derivatives with the trim closure's chain rule. Reusing Jacobians across roots
would require a separate convergence/branch study; these changes only reuse
quantities proven invariant within a single Jacobian construction.

