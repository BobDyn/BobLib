# Release-readiness scope

This stack prepares the Modelica library for review; it does not certify a release.
The foundation is the preserved pre-SS release candidate of 2026-10-20. Native/FMU export tooling and calibration tests are included. VehicleSimSS,
SS initialization hooks and GGV prototypes are excluded. The FMU exporter already merged in PR #30 is retained. Later GGV-related plant changes remain separate. The
existing dynamic maneuver controller and VehicleFMI Modelica boundary remain.

Layers separate package styling, calibration contracts, typed buses, mechanics,
brakes, suspension components, wheel compliance, aero, differential components,
drivers and electrical drive. The coupled vehicle API migration follows, then
fixture coverage, domain regression checks and CI/migration documentation. Two final tooling layers add configurable FMU export, then native export and
cross-runtime calibration verification. They each contain corresponding tests.

## Fresh isolated checks

- Six public entry points passed OpenModelica checkModel with balanced equations:
  VehicleSim, VehicleFMI, FourPostSim, KnCSteerable, KnCLocked and ManeuverFMI.
- 1,067 tests collected without dependencies on the excluded tooling.
- 613 focused import, routing, diagram, coverage, parameter-documentation,
  architecture and formatting-helper tests passed.
- The mounted-transmission regression passed with unique simulation output prefixes,
  fixing the previous filename/GUID collision.
- Full-tree Modelica formatting passed after an annotation-only MassRecord fix.

This is not a fresh full simulation-suite pass. The historical snapshot reported
1,302 passes and one fixture failure, including checks outside this stack; that
result cannot certify these extracted commits.

## Remaining before release

Run the full gate on final merged sources, justify baseline changes case by case,
complete OMEdit review of every model and relevant conditional variant, and validate
numerical behavior across supported architectures. Native/FMU artifact acceptance must use the final exact source identity; a single
architecture validation is not acceptance of the complete catalog.

The merged FMU-export PR #30 has been incorporated. Reconcile the unmerged
damper-table work against the new package and record paths; compatibility with
unmerged PRs is not established by these drafts.

## Vehicle behavior comparison for PR #48

A fresh comparison used pre-stack `a3932b3` (package styling only) and `0729995`
with OpenModelica 1.27.0-cmake, MSL 4.1.0 and VehicleInterfaces 2.0.2. Both use
the shipped bellcrank/stabilizer vehicle, its saved starting pose, 15 m/s initial
speed, DASSL, 1e-6 tolerance and local homotopy. The vehicle starting pose and
physical calibration were preserved. The compiler reported initialization without homotopy in all six runs.

| Measurement | Before | After |
|---|---:|---:|
| Default ramp QSS exit time (s) | 6.138183 | 6.096960 |
| Ramp final lateral acceleration (m/s²) | 16.914860 | 16.614094 |
| Ramp final yaw rate (rad/s) | 1.136999 | 1.116581 |
| Ramp minimum tire load throughout run (N) | 182.828490 | 183.542343 |
| Straight braking speed at 2 s, target 10 m/s (m/s) | 10.439863 | 10.438521 |
| Straight acceleration speed at 2 s, target 20 m/s (m/s) | 19.487432 | 19.488775 |

All runs ended normally with finite recorded signals and positive tire loads.
The new ramp reports `terminationStatus=1`; the two fixed-horizon straight runs
report 0. The new default ramp reaches about 1.8% lower lateral acceleration and
yaw rate. Straight-line final speeds differ by about 0.00134 m/s. These are
aggregate differences across the stack, including the clutch differential,
shaft inertia, reaction paths and controller split. They do not isolate the
contribution of each change, establish physical equivalence, or certify launch
from rest, wheel lock, every architecture or the full operating envelope.
The rear-inboard default describes the supplied reference configuration; callers
modeling outboard hardware must select `rearBrakePlacement=Outboard` explicitly.

Machine-readable results, source identities and the remaining signals are in
`Tests/review_results/vehicle_stack_comparison.json`. Reproduce with:

```sh
python Tests/compare_vehicle_stack.py --before /path/to/a3932b3-worktree \
  --after /path/to/0729995-worktree --output /tmp/boblib-comparison
```

The script retains compiler scripts/logs and CSV results. It compares the default
ramp and a wrapper with a literal speed target and delayed steering; the latter
allows a checked runtime target override for the acceleration/braking cases.
It rejects unknown or ignored overrides instead of silently comparing defaults.

Seven behavioral tests in `Tests/test_vehicle_termination.py` passed on a fresh
full-vehicle build: running, settled, tire limit, sideslip limit, both settling
timeouts and invalid monitor configuration. Envelope/timeout exits retain the
result and expose a distinct status; invalid configuration still fails.

The initialization snapshot for `VehicleSimAnimationOn` was subsequently updated
for the new `terminationStatus` output. A fresh before/after comparison against
`0b7ab76` verified the old snapshot, found exactly one added numeric variable
(`terminationStatus=0`), no removed variables, and no existing initialized value
outside the unchanged 1e-9 relative / 1e-8 absolute tolerances. Only that one
snapshot row changed (2,683 to 2,684 numeric/finite variables); no physical
initialization values or tolerances were adjusted.

## VehicleSim steering and settling follow-up

The steady-state driver's sampled PI demand now drives a continuous two-stage,
rate-limited handwheel state with continuous velocity. `steadyStateMaxHandwheelRate` defaults to 0.5 rad/s;
it is a test-actuator setting and must be matched to the intended experiment.
The state remains explicit for full-vehicle initialization, without controller
sample-time resets. Step-steer settling starts after the commanded transition,
checks speed and sampled speed/lateral/yaw/roll/sideslip rates, and holds for
`stepSteerHoldDuration` (default 0.5 s). Step and closed-loop holds also monitor
continuous signal excursions, including speed, so sample-aligned oscillations cannot pass solely
because their finite differences vanish. These protocol changes require renewed
vehicle correlation; fixture checks do not certify runtime or real-vehicle accuracy.

## Opt-in steady-state continuation

`enableSteadyStateSequence` enables a fixed-capacity list of up to 64 Ay targets.
The scalar `driver.targetAy` contract remains the default. Each accepted hold
emits `BOBLIB_STEADY_POINT` with its index, physical time and target, independently
of CSV event emission. The next smooth target transition starts from the prior
command, preserving the mechanical, steering and PI states. Settling timeout is
relative to each target's transition; tire-load and sideslip exits remain active.
A limit exit does not accept the unfinished point. BobSim supplies a zero-Ay
preconditioning point before the requested sweep. Independent starts, reverse
sweeps and full-vehicle runtime comparisons are required before making this mode
the default; continuation can expose history-dependent branches.

The VehicleSim settling diagnostics add one initialized numeric variable to
`VehicleSimAnimationOn` (2684 to 2685). Its initialization snapshot was regenerated
with OpenModelica 1.27.1 after inspecting the zero-valued `steadyStateSpeedRate` diagnostic. Removing
that output reproduces the previous variable-name hash. The
sum, absolute sum and maximum of initialized values are unchanged, and no
nonfinite values were introduced. Only this fixture's snapshot changed; no
comparison tolerances were relaxed.

Continuation initialization snapshots were regenerated for `VehicleSimAnimationOn`
(2692 numeric values) and `TestStandardDriver` (78). Comparing the full vehicle
CSV with the steering-only revision found no changed existing value outside
1e-9 relative / 1e-8 absolute tolerances and no removed outputs. The added sequence
and target inputs account for the new values. The driver adds a zero-valued
`steadyStatePreviousTarget` input; its aggregate initialized values are unchanged.
No baseline tolerances were changed.

## Reference-path observables

VehicleSim now additionally exposes horizontal speed, tangential and normal
acceleration, curvature and course rate at the chassis reference point. These
are calculated from inertial velocity and acceleration projected onto world x-y;
body-axis yaw rate and the legacy steer-excess output retain their existing
meaning. `pathMotionValid` is false below 0.1 m/s; zero placeholders must not be
interpreted as measured straight-line motion. The projection is not a banked-road
coordinate system. This addition measures the existing plant and does not alter
its force laws, controller targets, or termination settings.

The analytic fixture tests a rolled sensor frame, left/right turning, heading
rotation, vertical motion and an undefined horizontal tangent. It demonstrates
that body yaw divided by speed differs from path curvature even with a steady
rolled orientation. Full-vehicle numerical comparison and initialization snapshot
review remain required before merging this follow-up.

## Differential friction isolation

`Tests/investigate_differential_friction.py` provides two small Modelica rigs:
the production differential and compliant halfshafts with prescribed wheel
speeds, and the same assembly with wheel inertia and the shipped MF5.2
longitudinal force/relaxation model. The latter holds road speeds and normal
loads fixed; it excludes lateral motion, load transfer, rolling resistance,
steering and the vehicle controllers. These are diagnostic experiments, not
replacements for the MBD vehicle or acceptance criteria for its studies.

The reference retains the 0.85 sliding/static ratio. A test-only candidate
uses the MSL clutch's C1 monotone table interpolation, with sliding friction
starting at static capacity and decreasing to 0.85 by 0.4 rad/s. It retains
true static locking. Its transition width is uncalibrated. A unity-ratio
ablation remains diagnostic only. No production friction law, calibration,
settling threshold or baseline changed.

58 serial runs compared three curves, operating points and tolerances 1e-6
and 1e-7, plus separate wheel-inertia and tire-relaxation sensitivities.
Machine-readable results and individual fixture/CSV hashes are in
`Tests/review_results/differential_friction_study.json`. Native artifacts are
retained locally under `~/.cache/vehiclesim-friction-review/`.

- All 18 prescribed-wheel-speed cases reached stable sliding in the final
  half-second. Maximum mechanical-energy residual was below 3.1e-6 J.
- Adding tire dynamics reproduced repeated locking near breakaway without
  a vehicle controller. At a road-speed split equivalent to 0.45 rad/s,
  the reference had 14 lock-state transitions in the final half-second at
  both tolerances. Differential slip ranged approximately -0.814 to 0 rad/s.
- The continuous candidate also had 14 transitions and approximately -0.802
  to 0 rad/s slip at that point. It improved amplitude at 0.4 rad/s but did
  not solve the neighboring cases. It is not an accepted fix.
- Increasing wheel inertia fivefold or reducing longitudinal relaxation
  length fivefold changed the oscillation but did not remove it at 0.45
  rad/s. Neither sensitivity is a calibration recommendation.
- A local tire-force slope of approximately 38,605 N per unit slip, radius
  0.2045 m, combined wheel/shaft inertia 0.04 kg m2 and relaxation length
  0.5 m imply a simplified rigid-shaft longitudinal mode near 45.2 Hz with
  damping ratio 0.044 at 12.5 m/s. This is a plausible connection to the
  vehicle's previously observed approximately 42 Hz component, not a full
  vehicle eigenanalysis or experimental validation. The nonlinear rig's
  lock-cycle frequency need not equal this linear modal frequency.

The next formulation decision must address the friction curve and coupled
tire/inertia calibration. Replacing a friction jump with a continuous
velocity-weakening curve alone is insufficient. Averaging or accepting
periodic behavior cannot establish agreement with real hardware.

Reproduce the core comparisons in new output directories:

```sh
python Tests/investigate_differential_friction.py --rig shaft --output /tmp/friction-shaft
python Tests/investigate_differential_friction.py --rig tire --output /tmp/friction-tire
python Tests/investigate_differential_friction.py --rig tire --splits 0.4 0.45 0.5 --output /tmp/friction-breakaway
python Tests/investigate_differential_friction.py --rig tire --splits 0.45 --curves reference --inertia-scale 5 --output /tmp/friction-inertia
python Tests/investigate_differential_friction.py --rig tire --splits 0.45 --curves reference --relaxation-scale 0.2 --output /tmp/friction-relaxation
```

Four native regression cases verify mechanical energy closure, nonnegative
clutch dissipation within numerical tolerance, the unchanged high-slip torque
limit and true static holding under unequal loads. These and the two parameter
documentation tests passed; targeted Ruff checks passed. Full-vehicle
correlation and a physically justified replacement calibration remain open.


### Velocity-strengthening diagnostic

Six additional tire-coupled rig runs used a C1 sliding curve increasing from
0.85 at zero slip to 1 at 0.4 rad/s, while retaining peak=1/0.85 and therefore
the original static capacity and 15% breakaway drop. All six had zero lock
transitions in the final half-second at road-speed splits 0.4, 0.45 and 0.5
rad/s, at both 1e-6 and 1e-7 tolerances. Results are in
`Tests/review_results/differential_strengthening_study.json`.

The direction of the friction-speed gradient is motivated by wet-clutch
anti-shudder research ([Diemer et al., 2020](https://doi.org/10.4271/2020-01-0560));
the table values and transition speeds are diagnostic assumptions, not a fit
to that paper or the vehicle's hardware. No production friction default changed.

```sh
python Tests/investigate_differential_friction.py --rig tire --splits 0.4 0.45 0.5 --curves strengthening --output /tmp/friction-strengthening
```


Full-MBD diagnostics on the steering-only baseline (7eed2da) used the original
12.5 m/s, 2 m/s2 case, unchanged native settling settings, DASSL, and 1 ms
output with events. The first strengthening table passed the hold at 7.6 s
physical time in 41.7 s wall time, but finished on its unity-capacity plateau.
A fourfold wider table passed at 7.5 s in 43.9 s wall time at tolerance 1e-6;
its final sliding/static capacity ratio was 0.894832, on the rising curve.
The wider-table repeat at tolerance 1e-7 also passed at 7.5 s in 56.7 s wall
time. The first timing overlapped focused test activity; these are exploratory
local timings, not controlled performance benchmarks. The under-30-second
objective remains unmet. The existing 0.1 m/s2 Ay tolerance was not tightened
or relaxed for these comparisons.

`Tests/review_results/strengthening_vehicle*_probe.json` retain commands,
source patches, build scripts, overrides, binary and CSV hashes, and final
measurements. These diagnostics leave the production differential unchanged.
The native compiler recomputes all table speed coordinates from the diagnostic
frictionSpeedScale parameter; the final measured friction coefficient also
confirms operation below the plateau. No hardware correlation or all-case
acceptance is implied. Further simulation/build work was paused at the user's
request to free compute resources.

### Kinematic tire slip equilibrium correction

`KinematicSlip` now uses the same regularized longitudinal reference speed
and slip-angle expression as the constant-input equilibrium of `TransientSlip`.
The previous combined wheel/road-speed denominator understated longitudinal
slip near rolling, and an additional lateral blend broke equilibrium agreement.
The default full-MBD transient tire formulation is unchanged.

The new nine-operating-point regression covers forward, reverse, zero and
near-zero speed, and high slip. It failed against the old formulation and
passed after the correction. Nine focused tests passed in 16.19 seconds,
including differential rig and parameter documentation checks; targeted Ruff
and whitespace checks passed. The four-tire initialization comparison retained
all 2,821 numeric outputs within unchanged tolerances without updating a
baseline, and its 0.1-second smoke simulation completed. The comparison record
is `Tests/review_results/slip_equilibrium_initialization.json`. Full CI and
broader vehicle validation remain outstanding; no further compute was launched
after the requested pause.

### Resumed full-vehicle friction checks

The same uncalibrated scale-4 strengthening curve was run serially at the other
four previously timing-out operating points, without rebuilding or changing the
acceptance criteria. These are diagnostic results on the steering-only baseline,
not validation of the later path-observable or tire-equilibrium commits.

| Speed (m/s) | Target Ay (m/s2) | Wall time (s) | Outcome | Physical endpoint (s) |
|---|---|---|---|---|
| 15 | 2 | 55.7 | Accepted native hold | 6.9 |
| 17.5 | 2 | 120.0 | Wall timeout | 9.141, last complete row |
| 20 | 3 | 74.6 | Accepted native hold | 13.0 |
| 20 | 4 | 76.0 | Accepted native hold | 13.7 |

The three accepted runs had no solver convergence failures and no lock-state
transitions during their final half-second. The timed-out case had 18 transitions
in its last complete half-second, with differential slip spanning approximately
-0.632 to 0 rad/s. Its lateral acceleration stayed near target (1.991 to
2.001 m/s2), demonstrating why acceleration proximity alone is insufficient.
The log lacks completed solver statistics for the killed process; do not infer
zero convergence failures or an accepted endpoint from that partial result.

Together with the earlier 12.5 m/s case, this candidate accepts four of the five
previously difficult cases under the existing hold criterion. This is not a fresh
22-case validation. It neither meets the 30-second goal nor removes stick/slip
throughout the tested range, and no production friction change is justified yet.
The remaining case warrants examination of breakaway and coupled tire/shaft
dynamics, retaining the original 0.85 ratio as the reference.

The 15 m/s run overlapped focused driver tests, so timings are exploratory.
Initialization retained the original reference pose and its reference-velocity
mismatch warnings; a speed-consistent initialization review remains open.
Commands, overrides, CSV hashes, complete-row endpoint handling, tail diagnostics
and the reproduction script are recorded in
`Tests/review_results/strengthening_vehicle_remaining_cases.json`. Artifacts live
on disk under `~/.cache/vehiclesim-friction-review/remaining-strengthening-cases`.

Separately, the stale sampled-steering CI test was corrected to check the exact
continuous two-stage actuator response and continuity at controller updates.
All seven tests in that driver module passed, with Ruff and whitespace checks
passing. The correction is pushed to BobLib drafts #69 and #70; Python CI passes
and the longer Modelica jobs are pending as of this checkpoint. BobSim drafts
#165/#166 still fail baseline provenance and require reviewed regeneration of
the affected standard-workflow reports; their baseline hashes were not changed.

### Equation-level diagnosis: coexisting sliding and stick/slip behavior

The compiled full-MBD diagnostic has 51 selected continuous states and 39,446
compiler equation records (including initialization, parameter, alias and
Jacobian records; this is not a physical DOF count). Its drivetrain friction
block has 48 unknowns before tearing and three iteration variables: motor
reaction torque, clutch friction path parameter, and transmission friction path
parameter. The exact block, rear tire relaxation equations, source locations
and full state list are in `Tests/review_results/friction_compiler_equations.json`;
the readable counterpart is `friction_compiler_equations.txt`. The complete
compiler file remains at
`~/.cache/vehiclesim-friction-review/full-vehicle-scaled/StrengtheningVehicle_info.json`.
Its SHA256 is retained with the extraction.

The 17.5 m/s strengthening diagnostic releases at the static torque boundary
to within 3.5e-9 Nm in the last half-second. Each release changes torque from
about 28.25 to 24.01 Nm, exactly the retained 0.85 sliding/static ratio, while
capacity is unchanged across that event. Slip lasts 14.14 ms on average; locking
lasts 42.44 ms. The cycle frequency is 17.677 Hz. These finite dwells distinguish
the observed cycle from numerical zero-crossing chatter. This trace alone is
not a convergence study of the full vehicle.

An independent reduction isolates the antisymmetric shaft/wheel/tire mode.
Let q be left-minus-right shaft twist (shaft angle minus wheel angle), s the
shaft-speed difference, w the wheel-speed difference, and u the longitudinal
tire-deformation difference. With equal frozen loads and a linear tire-force
slope K, the equations are:

```text
q_dot       = s - w
Js * s_dot  = -k*q - d*(s-w) + 2*T
Jw * w_dot  =  k*q + d*(s-w) - R*K*u/sigma
u_dot       = R*w - deltaV - sqrt(V^2 + Vmin^2)*u/sigma
sliding: T  = -sign(s)*0.85*C
locked: s   = 0, T = (k*q - d*w)/2, |T| <= C
```

This reduction uses the existing isolation-rig calibration: Js=Jw=0.02 kg m2,
k=15000 Nm/rad, d=34.641 Nm s/rad, R=0.2045 m, sigma=0.5 m, V=12.5 m/s,
Vmin=0.5 m/s, deltaV=-R*0.45 rad/s and C=26.0375 Nm. K=38605 N per unit
slip is the previously measured local longitudinal slope at 721 N. Equal
loads, a frozen linear tire slope and omission of lateral/body/common-mode
dynamics are explicit approximations; this is not a full-vehicle linearization.

The sliding-mode eigenvalues are approximately -2923.41, -534.27, and
-15.72 +/- 277.99i per second: its local sliding equilibrium is stable.
Nevertheless, a start with equal shaft speeds and zero shaft twists produces
a 14.2122 Hz limit cycle, with peak differential slip magnitude 0.81123 rad/s.
The original nonlinear Modelica rig gives 14.8017 Hz and 0.81358 rad/s. Thus the
reduction agrees within about 4% in frequency and 0.3% in amplitude. Changing
the independent integrator tolerance from 1e-8 to 1e-10 changes frequency by
less than 5e-8 Hz. The reduced system instead returns to steady sliding when
started near its sliding equilibrium, with no lock events.

The nonlinear Modelica rig confirms the initial-condition dependence without
changing its differential law, damping, inertia, tire calibration, road speeds
or input torque. A diagnostic copy of Halfshaft permits initial twist instead
of forcing zero twist. The initial twists carry the equilibrium output torques;
wheel speeds are solved from zero initial wheel acceleration, with each shaft
perturbed by +/-1e-4 rad/s relative to its wheel. At both 1e-6 and 1e-7 tolerances
the rig returns to steady sliding near -0.110566 rad/s with no late lock events.
Maximum mechanical-energy residual is below 6.4e-10 J and maximum differential
power residual below 1.1e-12 W. The existing unloaded-start runs still oscillate.
The fixture and reproduction script are retained in
`Tests/review_results/friction_equation_analysis.json`.

This establishes coexisting steady sliding and persistent stick/slip behavior
in the reference isolation model. The finite breakaway drop and tire relaxation
are sufficient to explain the cycle without a vehicle controller or a full-MBD
algebraic solver. It does not establish that real hardware follows this cycle,
or that a loaded sliding state is reachable by a particular vehicle maneuver.
The full-vehicle strengthening case has a different operating point and curve;
its 17.677 Hz frequency is not the reduction's 14.2122 Hz validation target.

The next formulation work must explicitly define speed-consistent, loaded
initialization and approach history, and investigate attraction to the sliding
branch in the full vehicle. Forcing every run onto that branch would hide
hysteresis; averaging the limit cycle or changing the friction ratio would not
resolve physical fidelity. No production equations or calibration changed in
this investigation.

Reproduce the compiler extraction, trace diagnostics and four reduced checks
with NumPy/SciPy available:

```sh
python Tests/investigate_friction_equations.py \
  --info ~/.cache/vehiclesim-friction-review/full-vehicle-scaled/StrengtheningVehicle_info.json \
  --trace ~/.cache/vehiclesim-friction-review/remaining-strengthening-cases/v17.5-ay2/result.csv \
  --output ~/.cache/vehiclesim-friction-review/equation-analysis-repeat
```

The native loaded-initialization probe is separately recorded in the review JSON;
it is not run by this extraction command. Ruff and whitespace checks pass.

### Loaded halfshaft initialization support

Halfshaft now accepts initialTwist instead of unconditionally imposing zero
compliance angle. The default remains zero and the constitutive law is unchanged.
The loaded reference-rig fixture now uses the production class directly, with
consistent initial torques and wheel speeds plus small shaft-speed perturbations.
The new regression failed on the old model because the initialization parameter
was unavailable; it passes at 1e-6 and 1e-7 tolerances on the updated model.
Ten focused tests passed (eight differential/shaft behavior cases and two
parameter documentation checks). Ruff and whitespace checks also passed.

`Tests/review_results/loaded_halfshaft_initialization.json` preserves the fixtures
and conservation/settling results. Existing initialization baselines were not
regenerated. Full-vehicle loaded equilibrium remains unvalidated; the parameter
is a necessary capability, not an automatic equilibrium solver or a claimed
resolution of the full-vehicle stick/slip cases. A separate full-vehicle
approach-history comparison is being performed with the original friction law.

### Full-vehicle reference-friction approach-history validation

A fresh native build at a71e20e retains the production 0.85 sliding/static ratio
and uses the default transient tires. The new initialTwist parameters are
runtime-changeable in the generated XML, but remain zero in every full-vehicle
run below. Therefore the full-vehicle success is evidence for continuation,
not evidence that a loaded full-vehicle initialization has been solved.

All four cases use 15 m/s, matching the saved chassis pose reference speed,
DASSL, original native settling tolerances, and 1 ms output with events retained.
Runs were serial with no concurrent local build or test workload. Total native
wall times include every point in each sequence and exclude compilation.

| Requested Ay path (m/s2) | Solver tolerance | Wall time (s) | Outcome |
|---|---|---|---|
| 4 -> 2 | 1e-6 | 80.3 | Both accepted; 18 state events, zero convergence failures |
| 2 directly | 1e-6 | 120.0 budget | Timed out; no accepted point |
| 0 -> 4 -> 2 | 1e-7 | 113.9 | All accepted; 19 state events, zero convergence failures |
| 0 -> 2 | 1e-6 | 120.0 budget | Timed out after straight-line conditioning |

The matched-tolerance first pair isolates approach history. The conditioned
descending repeat additionally tightens tolerance and exercises BobSim's
conditioning sequence; it is not a strict tolerance-only convergence comparison.
Both descending runs have zero lock transitions in their last half-second.
The direct and conditioned-direct runs have 33 and 32 respectively. The
conditioned descending run accepts targets at 6.7, 12.5 and 16.8 s; its final
lateral acceleration is 2.03679 m/s2 and differential slip is -0.37125 rad/s.
The unchanged 0.1 m/s2 Ay criterion is still the acceptance definition.

This confirms a reachable steady sliding path in the full MBD with reference
friction. Straight-line conditioning alone does not avoid the oscillation.
Consequently the study must retain ordered approach history and distinguish
ascending from descending results. It must not silently retry a failed ascending
point with descending continuation and label the result history-independent.
BobSim's existing continuation implementation preserves target order and prepends
a straight hold; a [4, 2] request therefore produces [0, 4, 2]. No workflow
default or production friction calibration was changed.

Raw artifacts are retained under
`~/.cache/vehiclesim-friction-review/reference-approach-history` and
`reference-conditioned-history`; committed summaries include commands, overrides,
binary/CSV hashes and reproduction scripts in
`Tests/review_results/reference_vehicle_history.json` and
`Tests/review_results/reference_conditioned_vehicle_history.json`. Killed native
processes can lose buffered acceptance messages even when their CSV shows a
completed conditioning point; these remain failed studies.

The under-30-second goal remains unmet, and the other speeds/configurations are
not validated by this comparison. Full-vehicle loaded equilibrium, broader
approach-history sweeps and hardware correlation remain open. All four native
runs and the build have finished; no background simulation is left running.

### Perturbing the reference-friction sliding branch

At 15 m/s, the unchanged a71e20e native vehicle accepts the continuous path
4 -> 2 -> 2.2 -> 2 -> 1.8 -> 2 m/s2 in 137.95 wall seconds. All six points
pass the original native acceptance criteria. After the initial approach to 4,
there are no differential lock transitions anywhere in the remaining path,
not merely in the final averaging windows. The run reports 27 total state
events and no solver convergence failures.

A larger excursion changes the conclusion: 4 -> 2 -> 1 accepts at 7.8, 12.2,
and 15.7 simulated seconds. At 1 m/s2 the differential settles locked.
Returning toward 2 then produces 175 lock transitions before the 180-second
wall budget expires at 18.558 simulated seconds; 34 transitions occur in the
last half-second. Only three of four targets are accepted. This is a continuous
trajectory, with no restart or cold initialization at the return transition.
Thus initialization is not the sole cause: an ordinary finite change of demand
can re-enter the oscillatory regime. Small-perturbation stability does not imply
recovery from a locked state, or hardware fidelity.

`Tests/review_results/reference_vehicle_perturbations.json` records commands,
source scripts, binary and trace hashes, native acceptance times, and per-phase
lock transitions/ranges. `Tests/investigate_vehicle_perturbations.py` streams
CSV diagnostics without retaining the whole trace in RAM. Its regression checks
acceptance at a phase boundary and retains an unfinished final target as
unaccepted even when a killed process leaves a partial CSV row. No production
friction calibration or study default changed in these experiments.

### Loaded full-vehicle corner initialization

The chassis now permits separate initial hub-axis spin rates (FL, FR, RL, RR),
and PowerLimitedMotor permits a nonzero initial actuated torque. Defaults retain
straight free rolling and zero motor torque. These complement the halfshaft
initialTwist control without changing continuous equations or calibration.

A diagnostic fixture projects the original reference-friction trajectory at
11.95 s into normal Modelica initialization: body pose/velocity, suspension
angles/rates, frame twist, wheel and shaft speeds, shaft twist, motor torque,
and steering/speed-controller states are supplied together. Transient tires
retain their original quasistatic initial equations, so this is a near-steady
trajectory-seeded start, not an exact trim solve. The chassis/driver redeclarations
explicitly preserve the standard pose, calibration, normalization and sequence
bindings. All 979 pVehicle calibration entries agree with the reference binary.

At 15 m/s and requested Ay=2 m/s2, the initial Ay is 2.040602 versus 2.040998
in the seed; four normal loads and body speeds agree. The same newly built
binary gives:

| Initialization | DASSL tolerance | Wall seconds | Outcome |
|---|---|---|---|
| Loaded corner, including shaft twist | 1e-6 | 8.83 | Accepted at t=13.2; zero lock transitions, zero convergence failures |
| Same corner, only both shaft twists set to zero | 1e-6 | 90.02 budget | No accepted target; 36 lock transitions in the last half-second |
| Loaded corner, including shaft twist | 1e-7 | 9.33 | Accepted at t=13.2; zero lock transitions, zero convergence failures |

Each case starts at t=11.95 and evaluates only sequence index 2. A native
completed-index value of 2 does not mean two targets were evaluated in these
runs. The loaded cases evolve for 1.25 simulated seconds and pass unchanged
native settling checks. Their final Ay values differ by 0.0000212 m/s2.
The zero-twist control changes only the two initialTwist overrides; it isolates
the shaft-loading contribution with the rest of the initialized corner held
fixed. This is direct full-vehicle evidence for the halfshaft initialization
capability. It is not a claim that all cold runs are now fast.

Generating the full-state seed took 54.49 wall seconds, and compilation is also
excluded from the table. Default cold starts and BobSim workflow remain
unchanged. An independent trim solver, reusable initialized studies, wider speed
and architecture validation, and the locked-to-sliding oscillation identified
above remain open. Preserve approach history rather than silently substituting
a descending solution for a failed ascending study.

Reproduce the fixture with NumPy/SciPy available:

```sh
python Tests/prepare_loaded_vehicle.py \
  ~/.cache/vehiclesim-friction-review/reference-checkpoint-seed/result.mat \
  --output LoadedCornerVehicle.mo
```

`Tests/review_results/loaded_vehicle_initialization.json` includes the exact
fixture, build/run commands, seed-generation recipe, binary/trace hashes and
initial/final diagnostics. The generated fixture was compared byte-for-byte
with the compiled fixture. Raw results remain in
`~/.cache/vehiclesim-friction-review/corner-initialization-corrected-comparison`.
An earlier fixture that lost inherited bindings was stopped and explicitly
marked invalid; it is excluded from the comparison.

A native `-iif`/`-iim=none` checkpoint shortcut was also rejected: its selected
continuous states matched, but the initial acceleration did not and the run
terminated at the tire-load limit. See `rejected_vehicle_checkpoint.json`.
It must not be used to claim a speedup or promoted to a production restart path.

Twelve focused regression checks pass: eight friction/halfshaft cases, two
parameter-documentation checks, native loaded-motor torque/relaxation, and CSV
phase/timeout bookkeeping. Ruff and whitespace checks pass. Initialization
baselines were not regenerated. All native experiments have stopped.

### Differential pack mechanics audit

The equivalent cross-shaft clutch has the correct torque and power mapping for
identical side-gear/carrier packs with ideal symmetric differential gearing.
Carrier speed is (wL+wR)/2; pack slip speeds are +/- (wL-wR)/2. If each sliding
pack supplies magnitude C, their output increments are +/-C and their combined
loss is C*abs(wL-wR). Therefore equivalent capacity is C, not 2*C; the output
torque difference is 2*C. A measured pack friction curve must use half the
cross-shaft angular speed (and contact radius when converting to linear speed).
The current constant sliding coefficient is unaffected by that speed mapping.

Two native prescribed-sliding tests compare the production equivalent with
explicit packs in both slip directions, sweeping input torque from +34.5 to
-34.5 Nm through drive/coast selection. Output torque differences are below
2.9e-14 Nm and loss differences below 2.2e-14 W. This validates sliding
equivalence, not transition dynamics. An earlier dynamic two-pack fixture
failed due to redundant states/ideal sticking constraints; it is retained as a
rejected diagnostic and excluded from accepted results. Replacing the single
constraint with two independent ideal locks is not a justified improvement.

Six serial tire/shaft-rig runs used the same 0.45 rad/s road-speed split at
DASSL tolerances 1e-6 and 1e-7. The reference has 14 late lock transitions and
a 14.8017 Hz last-cycle frequency. Both hypothetical strengthening curves retain
the 0.85 breakaway ratio and settle without late lock transitions. Applying
the curve at physical pack speed gives approximately -0.10570 rad/s differential
slip and 22.4473 Nm transfer torque, versus -0.10047 rad/s and 22.7869 Nm when
interpreted at cross-shaft speed. The new pack-speed curve reaches unity at
0.4 rad/s pack slip, equivalent to 0.8 rad/s differential slip. These values
are sensitivity assumptions, not measurements or an accepted calibration.

The reference cycle at tolerance 1e-7 receives 0.1452077 J of net input-minus-
wheel work and dissipates 0.1452067 J. Stored mechanical energy changes by
9.44e-7 J, with a balance residual of -6.25e-8 J. Approximately 0.1441258 J is
clutch dissipation and 0.0010809 J is shaft damping (clutch work is trapezoidal
integration; damping is the difference from native integrated total loss).
This is the rotational assembly balance at the wheel ports, not a tire thermal
energy model. The oscillation is sustained by boundary work, with no detected
energy creation in this audit. Numerical energy consistency does not establish
that the frequency/amplitude matches actual hardware.

The default halfshaft damping is a critical-damping formula for one lumped
inertia, not measured axle damping. Prior wheel-inertia and tire-relaxation
sensitivities changed but did not remove this reference oscillation. The remaining
physical questions are the actual pack friction-speed curve, preload/ramp
calibration and coupled axle/tire properties. Bench breakaway measurements must
specify which members are held/driven and any ramp activation before they are
mapped to preloadTorque. Production physics and the 0.85 reference are unchanged.

Sources and fixture/trace hashes are recorded in
`Tests/review_results/differential_pack_audit.json`. The manufacturer guide and
public SAE abstracts support the mechanism; they do not supply this vehicle's
calibration. Modelica and Chrono are BSD-licensed open source, not public domain.
Reproduce the sensitivity in a fresh output directory:

```sh
python Tests/investigate_differential_friction.py --rig tire --splits 0.45 \
  --curves reference strengthening strengthening_pack_speed --output /tmp/pack-audit
python -m pytest Tests/test_differential_pack_mapping.py Tests/test_differential_friction_study.py Tests/test_parameter_documentation.py
```

### Pack friction versus shaft damping sensitivity

`Tests/investigate_pack_sensitivity.py` builds one native diagnostic rig and
runs a serial 4-by-3-by-2 matrix: hypothetical friction gains 0, 0.25, 0.5, 1;
halfshaft damping scales 0.25, 1, 4; and DASSL tolerances 1e-6, 1e-7. All runs
last three simulated seconds, with diagnostics over the final half-second.
The road-speed split remains 0.45 rad/s and the sliding/static ratio at
breakaway remains 0.85. Gain scales the rise of the existing hypothetical
pack-speed curve, giving a high-speed plateau of 0.85+0.15*gain. The plateau
is reached at 0.4 rad/s physical pack slip (0.8 rad/s differential slip).
This is a bounded sensitivity study, not a search for a production calibration.

At tolerance 1e-7, late peak differential-slip magnitudes are:

| Friction gain | Damping x0.25 | Damping x1 | Damping x4 |
|---|---|---|---|
| 0 (reference) | 0.844 rad/s, cycling | 0.814 rad/s, cycling | 0.776 rad/s, cycling |
| 0.25 | 0.694 rad/s, cycling | 0.671 rad/s, cycling | 0.647 rad/s, cycling |
| 0.5 | 0.589 rad/s, cycling | 0.571 rad/s, cycling | 0.556 rad/s, cycling |
| 1 | 0.105703 rad/s, steady sliding | 0.105703 rad/s, steady sliding | 0.105703 rad/s, steady sliding |

Both tolerances agree on cycling versus steady sliding for all twelve parameter
pairs. Reference cycle frequency changes from 14.62 to 15.46 Hz across the
damping range. Strengthening gain 0.5 reduces amplitude but raises cycle
frequency to 17.25-18.19 Hz. Event frequency alone is therefore not a useful
measure of physical improvement. Damping alone did not remove the reference
cycle within the tested sixteenfold range; a positive friction slope alone
was not sufficient at every tested gain. No universal threshold is inferred.

The maximum rotational-assembly energy residual across all cases is 7.74e-5 J;
maximum differential power residual is 3.12e-11 W. Tiny negative clutch powers
at events are below 2.9e-9 W in magnitude. Actual friction-table and damping
parameters are checked through trace probes after each runtime override.
Simulation wall times total 14.49 s for all 24 cases, excluding build and
postprocessing. These are component-rig costs, not full-MBD vehicle runtimes.

An initial campaign incorrectly supplied tolerance as a model parameter override;
OpenModelica warned that it was ignored. That campaign was stopped and excluded.
Accepted runs use the native `-tolerance` flag, and the runner rejects unknown
override warnings. Earlier full-vehicle loaded-start comparisons already used
the native flag and are unaffected. Failed probe/build attempts are also excluded.
Evidence, commands, actual parameter probes and exclusions are retained in
`Tests/review_results/pack_damping_sensitivity.json`.

The searched BobLib/BobSim sources contain no hardware-specific friction or
damping measurements; the user guide explicitly calls the defaults illustrative.
To distinguish plausible calibrations, the priority evidence is:

1. Differential identity, plate arrangement, drive/coast ramp specification,
   preload measurement procedure and lubricant/temperature conditions.
2. Transfer torque versus physical pack slip speed near zero, approached from
   both directions and from both locked and already-sliding histories, at
   several known input torques. Record breakaway separately from sliding torque.
3. Independent shaft/axle torsional stiffness and decay measurements, with tire
   loading and boundary conditions specified. Do not fit shaft damping to hide
   an unknown clutch characteristic or tire relaxation response.

The strongest curve remains diagnostic. No production calibration, acceptance
threshold or full-vehicle formulation changed. Reproduce in a fresh directory:

```sh
python Tests/investigate_pack_sensitivity.py --output /tmp/pack-damping-sensitivity
```

### General configurable plate-friction formulation

The intended product is a general differential formulation, not a preset for a
specific manufacturer. Hardware identification is not a prerequisite for this
implementation. The physical sensitivities above motivate separating static
capacity from the shape of sliding friction; they do not select a default curve.

`DifferentialRecord.slidingFrictionShape[:,2]` is appended after existing fields
to preserve their order. Its columns are absolute physical pack angular slip
(rad/s) and a positive multiplier of `slidingFrictionRatio`. The first row must
be [0,1], and subsequent speeds must strictly increase. Multipliers may weaken
or strengthen friction. Static capacity remains
`preloadTorque + lockingFraction*abs(T_in)/2`; sliding magnitude becomes
`capacity*slidingFrictionRatio*shape(abs(dw)/2)`.

The implementation maps pack speed to the equivalent cross-shaft clutch and
uses MSL shape-preserving C1 interpolation. A final flat table segment makes
extrapolation constant, preventing a weakening curve from extrapolating into
negative dissipation. The single-row default retains the original constant
0.85 law. True static locking and release remain MSL constraints/events; making
the sliding curve smooth does not erase the physical breakaway transition.
The additional curve applies to ClutchLSD; other architecture laws are unchanged.
Changing the number of table rows requires a model rebuild. This is a Modelica
record capability; no BobSim UI control was added in this change.

Forty focused checks pass across the validation runs: default architecture
torque/power behavior, static locking and breakaway, weakening/strengthening
curves in both slip directions, pack-speed and plateau mapping, invalid curve
guards, default friction/shaft regressions, equivalent-pack tests, parameter
documentation, and a full-vehicle checkModel pass for all four differential
architectures. A public-record curve reproduces the diagnostic steady-sliding
branch at approximately -0.105703 rad/s with energy/power checks. This example
remains unmeasured and is not promoted to the default. Lint and whitespace
checks pass. Initialization baselines and settling criteria are unchanged.

The formulation is general within a symmetric rate-dependent Coulomb plate LSD.
Temperature, wear, asymmetric pack properties and pressure-dependent friction
are not modeled. No new full-vehicle speedup is claimed, and the preserved
reference calibration can still exhibit the characterized limit cycle.

### Full-MBD benchmark of the general friction interface

A fresh native `GeneralCurveVehicle` was built from revision `3eb3314` using
the public `pVehicle.driveline.differential.slidingFrictionShape` record. The
same executable runs both flat reference and diagnostic strengthening curves.
Within each A/B pair only frictionGain differs. Both retain the 0.85 breakaway
ratio, original shaft/tire parameters and native settling criteria. All cases
cold-start; no loaded trim or imported checkpoint is used. Single corners use
one-target steady sequences. Runs are serial with explicit wall budgets.

| Case | Flat reference | Diagnostic pack-speed curve |
|---|---|---|
| 15 m/s, Ay=2 m/s2 | 60.02 s timeout; no accepted target | 36.20 s; accepted at simulated t=6.9 s |
| 17.5 m/s, Ay=2 m/s2 | 60.02 s timeout; no accepted target | 39.30 s; accepted at simulated t=7.7 s |
| 15 m/s, Ay sequence 4 -> 2 -> 1 -> 2 | 180.02 s timeout; 3/4 targets accepted | 112.53 s total; all 4 accepted by simulated t=19.2 s |

The candidate sequence accepts targets at t=7.8, 12.3, 15.8 and 19.2 s. Its
Ay=1 phase is locked; the return to Ay=2 releases and settles. Every accepted
candidate phase ends with zero lock transitions in the final half-second.
The reference sequence re-enters cycling on the final return, with 34 lock
transitions in its final half-second. Thus the candidate resolves this tested
finite-history failure, rather than merely initializing onto the sliding branch.
The two reference single-target runs have 29 and 12 final-half-second transitions.

Repeating the 15 m/s candidate with tolerance 1e-7 instead of 1e-6 takes 40.10 s
and accepts at the same simulated time, t=6.9 s. Final differences are
-1.10e-5 m/s2 in Ay, -1.00e-5 m/s in forward speed, -2.51e-7 rad/s in yaw rate,
-2.29e-6 rad/s in differential slip and -1.88e-4 Nm in transfer torque.
All completed candidate runs, including this repeat, report zero convergence
test failures. The single corners each have seven state events; the four-target
candidate sequence has fifteen. The native phase/timeout summary regression and
runner lint/whitespace checks pass.

One-time translation/compilation took 157.76 s and is excluded from the table.
These are full-MBD simulation process wall times, not BobSim UI/queue latency.
Neither cold single corner meets the requested 30-second target yet. The
15 m/s candidate still requires 52,111 ODE calls and 939 Jacobian evaluations;
its native statistics attribute 29.20 s to simulation callbacks and 5.90 s to
event handling. Removing the sustained lock cycle has not removed all solver cost.

`Tests/review_results/general_curve_vehicle_benchmark.json` retains the source
fixture, build script, binary/trace hashes, override audit, commands, native
acceptance histories and tolerance comparison. Raw artifacts are under
`~/.cache/vehiclesim-friction-review/general-curve-mbd*`. Timed-out stdout can
lose buffered point markers; acceptance is derived from native CSV counters,
not from absence or presence of console markers. Reproduce with the recorded
build and base override file using `Tests/benchmark_general_curve_vehicle.py`;
`--only-case candidate-v15-ay2 --tolerance 1e-7` selects the tighter repeat.

The shape is still an illustrative sensitivity, not a calibrated hardware curve
or a new default. These results do not cover every supported study, and do not
establish a universal sub-30-second runtime. Production physics/defaults were
not changed during this benchmark.

### Python-importable equation system export

`Tools/export_python_system.py` exports the backend DAE (equations, MathML,
adjacency and solving information), an FMI 2 Model Exchange binary, source and
variable metadata, and a standalone Python package/example. It accepts the
standard architecture choices or a custom Modelica class and source files.
The public Python API initializes consistent states, evaluates derivatives and
`xdot - f(t,x,u)` residuals, reads Real algebraic variables, exposes switching
surfaces, and simulates with FMPy/CVODE. This is a reduced-state residual API:
algebraic equations remain solved inside compiled BobLib. It does not yet supply
vehicle trim constraints, continuation, an arbitrary checkpoint importer, or a
fully implicit residual with independent algebraic unknowns.

Export probes found and guard three OpenModelica ME runtime defects: derivative
calls could leave algebraic outputs stale; continuous-time reads committed
pre-values; and event iteration could fail to report a state reset after internal
event iteration consumed its flag. Only generated runtime copies are patched,
with strict source-layout checks. The Python integrator also resets history at
input/time event boundaries even when no state value changes. Equation-form XML
is used because OMC 1.27.0's residual-form MathML was malformed in a minimal test.

Nine runtime/export tests passed using actual compiled models. They verify a
nonlinear algebraic constraint, analytic transients, calibration round trips,
a SciPy operating-point root solve, state/time/input events, integrity checks,
and execution without a compiler on PATH. The existing FMU exporter tests also
passed (183 tests); the existing CS exporter and its runtime are unchanged.

A full rotor-enabled, plate-differential vehicle package was built locally with
two workers in 353.98 seconds. Its XML contains 6,082 equations and 40,503 variables;
the exported ME model has 49 continuous states and 15 event indicators. At 5 m/s,
Python initialization took 0.266 s. Derivatives were finite and repeated residual
evaluation agreed to 6.43e-20. A 0.05 s transient completed in 0.642 s wall time,
ending at 4.99650 m/s. This is interface smoke validation, not an operating-point
speed claim or full vehicle physics regression. The candidate friction curve and
existing Modelica physics/defaults were not changed by this work.

A further full-vehicle baseline/throttle-step pair ran with PATH empty, each to
0.15 s, in 1.838 s combined wall time. At the endpoint the baseline longitudinal
acceleration was -0.06851 m/s2; a 0.2 pedal step at t=0.05 s gave 1.52137 m/s2.
The generated shared library links only libc/libm, with no installed Modelica
runtime dependency. The local package's Python adapter was refreshed after its
binary build to add the tested event-history reset; its separate runtime digest
and update reason are recorded without changing the compiled-model provenance.

### Direct full-MBD cornering operating-point feasibility

`Tests/benchmark_python_operating_points.py` solves relative equilibrium against
unchanged compiled MBD equations. The audited default plate-differential package
retains rotor effects, transient tire slip, suspension/shaft compliance and the
flat 0.85 sliding/static ratio. No friction strengthening or reduced-order vehicle
was used. It solves continuous states, pedal, steering and world-vertical yaw rate;
cyclic coordinates receive gauges, halfshaft twist rates vanish, and centripetal
acceleration/XYZ angle derivatives remain nonzero. SOC is fixed for the operating
point while polarization equilibrates. Three independent rotation-kinematics tests
pass against SciPy rotation composition; runner/tests pass lint and whitespace checks.

A serial sweep on the existing binary accepted 20 constant-speed cornering points:

| Speed | Accepted lateral acceleration targets (m/s2) | Wall time per accepted target |
|---|---|---|
| 10 m/s | 0, 0.5, 1, 2, 4, 8 | 1.20–5.68 s |
| 15 m/s | 0, 0.5, 1, 2, 4, 8, 12 | 1.26–10.67 s |
| 20 m/s | 0, 0.5, 1, 2, 4, 8, 12 | 0.58–10.52 s |

Times include the rejected locked solve plus sliding solve at each mode transition,
but exclude build, package loading and transient validation. Maximum accepted
residual was 2.32e-7 across the formulation's mixed-unit equations. Acceptance also
checks differential torque/slip consistency, positive tire loads and pedal bounds.
At 15 m/s and Ay=2, a locked root required 41.02 Nm against 26.12 Nm capacity and
was rejected; the sliding root used 22.15 Nm with -0.35410 rad/s cross-shaft slip.
The locked/sliding transition occurred at different sampled accelerations at each
speed. Solver-success flags alone did not determine acceptance.

The 10 m/s solve at Ay=12 and the 15/20 m/s solves at Ay=16 failed the residual
criterion within the iteration budget. These are unresolved continuation failures,
not measured grip limits. No complete envelope, braking/acceleration GGV, nonzero
moment YMD, other architecture or opposite-turn coverage is claimed.

The sweep took 189.08 s total, including rejected attempts and initial transient
checks, excluding the earlier one-time export/build. Six unperturbed one-second
CVODE checks (Ay=2 and 8 at each speed) completed, with final Ay error below
1.52e-4 m/s2. Initially four perturbed sliding-state injections were rejected by
an explicit mode guard: continuous states alone did not reconstruct friction
history. The corrected experiment first establishes the nominal discrete mode,
then adds 0.01 rad/s to rear-left wheel speed. All four corrected checks completed
one simulated second in 6.52–12.36 s wall, with final Ay error below 7.59e-4 m/s2;
no locked/sliding transitions were recorded. The two 20 m/s perturbation checks
in the initial sweep also completed. These finite local checks are not a global
stability proof and do not show that a cold transient reaches these roots. The
previously characterized cold-start oscillations have not been removed.

`Tests/review_results/python_operating_points.json` retains every attempt, state,
command, timing, residual, validation result and provenance notes. It includes the
initial runner source because the discrete-state injection sequence was corrected
after that sweep. Raw traces are in `~/.cache/boblib-envelope-probe/`. The public
runtime remains unchanged; this deliberately scoped benchmark uses internal FMI
calls and is not yet a general checkpoint or trim API. Next requirements are
adaptive continuation and physical boundary detection, acceleration/braking and
nonzero-yaw-moment formulations, and broader mode/stability validation.

### Experimental compiled-MBD GGV map

The next local stack layer adds `Tests/benchmark_python_ggv.py`, its kinematics
tests, a plot/CSV exporter and an event-aware transient validator. It uses the
same compiled 49-state vehicle, rotor effects, compliant suspension/shafts and
flat 0.85 reference plate friction. No Modelica equations or calibration changed.
The formulation retains accelerating wheel/driveline inertia and the yaw
acceleration of a constant-curvature maneuver; relaxation/actuator states are
equilibrated instantaneously at fixed SOC. This is quasi-steady, not an exact
accelerating equilibrium or a calibrated hardware prediction.

The recorded grid has 16 radial acceleration directions at each of 12 speeds:
1, 2.5, 5, 10, 15, 20, 25, 30, 35, 40, 41 and 41.5 m/s. **191/192 sampled
directions have verified local boundaries**, with maximum accepted mixed-unit
equation residual 1.93e-9. Both turn directions are solved independently.
Operating policies are a 120-degree handwheel bound and the configured 6500 rpm
peak-speed reference imposed as a ceiling. Neither is presented as a measured
hardware stop/cutout. The 80 kW controller request cap remains in the equations.

Representative axis intersections, in m/s2:

| Speed (m/s) | Drive | Brake | Positive lateral | Negative lateral magnitude |
|---|---:|---:|---:|---:|
| 1 | 12.258 | -14.994 | 0.309 | 0.310 |
| 5 | 12.219 | -15.183 | 7.581 | 7.587 |
| 15 | 11.638 | -16.668 | 17.272 | 17.401 |
| 25 | 8.942 | -19.398 | 24.116 | 24.662 |
| 35 | 4.324 | -23.579 | 20.879 | 22.107 |
| 41.5 | 1.015 | -27.127 | 11.630 | 12.568 |

Low-speed lateral boundaries are steering-limited; high-speed drive is first
power-limited and then RPM-limited. At 41.5 m/s, lateral axis intersections also
reach the RPM ceiling. Interior candidates receive neighboring branch solves;
active operating bounds receive an outward-tangent check. Power saturation can
produce a verified plateau rather than a strict peak. Staged optimization,
shared constraint Jacobians, pedal-branch retries and explicit differential-mode
enumeration resolved most numerical failures without changing vehicle physics.

Verified ray costs are 1.85–25.05 s, median 7.83 s and 95th percentile 17.06 s.
The selected ray costs sum to **1682.25 s (28.04 min)**. These are measurements
assembled across resumed runs, not a fresh end-to-end throughput measurement;
some diagnostics overlapped another single-thread process. Compilation is
excluded. Generation-history records separately retain previous rejected work
and stage overhead; the final resume itself took 197.58 s and reused most rays.

The unresolved direction is 30 m/s at 112.5 degrees (combined braking/turning).
A feasible point exists at Ax=-8.41904, Ay=20.32535 with residual 1.44e-10, but
the outer boundary did not converge. The final adaptive retry took 40.70 s;
a separate central-difference diagnostic took 72.62 s without certifying it.
This remains a gap, not a grip limit. The CSV includes the best feasible sample
separately, and the plot marks it without closing the boundary across the gap.

Fifty short event-aware transient checks covering 45 speed/direction pairs all
completed; 49 passed the endpoint consistency criterion. The 25 m/s full-power
case lost 5.18% acceleration over 0.1 s as speed rose 3.49%, exceeding the fixed
5% acceleration threshold. A shorter 0.06990 s check retained that threshold and
passed: speed rose 2.46%, acceleration fell 3.54%. Both results remain recorded.
These checks support local consistency, not cold-start reachability or stability
over a maneuver. At 41.5 m/s, constant-command drive traces crossed the imposed
RPM ceiling to about 6515.6 rpm; a lateral trace exceeded it by 0.002 rpm. The
separate load/RPM-bound flag records those failures. An envelope-following
controller must change commands with speed; the motor has no hard RPM cutout.

`Tests/review_results/python_ggv.json` retains boundary states, branch history,
checks, timings, provenance, historical runner sources and transient summaries.
The adjacent `python_ggv.csv` and `python_ggv.png` provide reviewable exports;
full raw reports, PDF and traces are in `~/.cache/boblib-ggv/review-map/` and
the sibling validation directories. Nine independent kinematics/pedal tests,
Python lint and whitespace checks pass. This remains an audited-configuration
benchmark, not a general trim API or BobSim UI integration. Competing branches,
denser sampling, the unresolved boundary, longer transients, architectures and
speeds without a feasible zero-acceleration origin remain outside the claim.

## Velocity continuation benchmark (2026-11-24)

`Tests/benchmark_ggv_continuation.py` implements velocity continuation over the
same compiled MBD operating-point equations. Eight verified 15 m/s rays seed
16 and 17 m/s slices: 16 newly solved boundaries. No physics/calibration changes.
The explicit tangent predictor solves `J dy/dV = -dF/dV`; damped modified Newton
reuses LU factors, followed by SLSQP boundary refinement and the existing local
verification. Row-scaled line-search merit resolves stiffness-related step
rejection, while convergence uses the unscaled residual tolerance of 1e-7.

Fresh incremental wall times on a Ryzen 9 7940HS with one BLAS thread per process:

| Method | Workers | Wall time | Speedup over serial independent rays | Verified |
|---|---:|---:|---:|---:|
| Independent rays | 1 | 117.859 s | 1.00x | 16/16 |
| Warm-start continuation | 1 | 67.123 s | 1.76x | 16/16 |
| Predictor/corrector | 1 | 71.590 s | 1.65x | 16/16 |
| Predictor/corrector | 2 | 41.637 s | 2.83x | 16/16 |

Worker startup and fallback are included. Compilation and the common seed slice
are excluded; its historical ray costs sum to 78.182 s, not remeasured here.
These are single measurements, not repeated-trial confidence intervals or a
fresh full-GGV runtime. The explicit predictor did not outperform simple warm
starts overall. No two-worker independent-ray or warm-start comparison was run.

All continuation variants recover the same sampled boundaries as the baseline;
maximum acceleration-radius difference is 1.30e-10 m/s2. Each variant falls back
on two lateral directions at 16 m/s after local boundary verification fails.
The baseline boundary switches from sliding at 15 m/s to locked at 16 m/s in
both directions. Smooth same-mode continuation alone does not handle that branch
change; the independent fallback searches it explicitly. These failures and
costs remain in the report.

For the 14 successful serial predictor continuations, prediction/correction
costs 2.700 s total, against 32.014 s total point time; compiled RHS evaluation
across correction, refinement and verification accounts for 28.724 s. Corrector
linear back-solves account for only 0.00413 s (excluding factorization/predictor).
Thus further work should target branch transitions and boundary optimality/
verification evaluations, not merely parallelize tiny dense linear solves.
Analytic/sparse compiler Jacobians and direct boundary optimality equations are
not implemented in this prototype; Jacobians remain finite differences.

All eight resulting 17 m/s points pass short event-aware CVODE checks and the
separate load/RPM-bound flag. These are local checks up to 0.1 s, not proof of
cold-start reachability, global stability or measured-vehicle agreement. This
experiment reuses a verified algebraic seed slice, rather than timing a single
transient bootstrap. Broad speed coverage, steering/RPM-bound transitions,
competing branches and adaptive velocity steps remain to be benchmarked.

`Tests/review_results/ggv_continuation.json` records states, checks, timings,
comparison metrics, binary/source/dependency hashes and transient summaries.
Full histories and source snapshot remain in
`~/.cache/boblib-continuation/benchmark/`; transient traces are in the sibling
`validation/` directory. Regression checks: 17 passed, five optional compiler
fixture tests skipped; Python lint and whitespace checks pass.
