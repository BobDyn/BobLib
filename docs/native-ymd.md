# Native DAE yaw-moment diagrams

> Historical research record: measurements below used the research checkout and
> calibrations recorded at the time. Porting these tools onto the current export
> stack does not requalify those timings or vehicle results. Regenerate the
> artifacts before using them to assess the current model. Local cache paths and
> `Tests/review_results/` references are provenance, not bundled artifacts.

The research runner generates a restrained-yaw diagram directly from exported
BobLib MBD residuals. It uses the same constant-curvature kinematics and sparse
Newton machinery as the GGV experiments. It is not wired into BobSim studies yet.

## Formulation

At a prescribed horizontal speed V, sideslip beta and steering command delta,
solve the complete index-reduced DAE, F(t, x, xdot, z, u) = 0. Body pose,
suspension, tire relaxation, shaft/wheel speeds, motor state and the signed pedal
remain coupled unknowns. The pedal balances resistance at zero path-longitudinal
acceleration. Path lateral acceleration is V times world yaw rate, rather than
the tilted body's accelerometer output.

The dedicated export adds one pure torque about world +Z at the public chassis
frame. It adds no force, inertia or tire approximation. Constant-curvature yaw
kinematics remain imposed; the holding torque is solved alongside them. The
reported yaw moment is **minus the holding torque**. Its zero contour is free
cornering. This avoids substituting a scalar yaw inertia for the MBD dynamics.
Sideslip is the model's reported sideslip; steering is **command angle**, not
road-wheel angle. Prescribed SOC, position and cyclic coordinates use the same
gauges as the GGV formulation.

The two contour families are fixed sideslip and fixed steering. For background
on this diagram convention and its distinction between in-trim and out-of-trim
points, see [An optimal control approach to the generation of yaw-moment
diagrams](https://www.tandfonline.com/doi/full/10.1080/00423114.2025.2471344).
The formulation and results here come from BobLib's own compiled equations.

## Differential modes

A frozen sliding-friction branch can yield a mathematically converged but
physically inadmissible root after its slip changes sign. Native event iteration
alone did not select a locked solution for every static operating-point search.

The runner therefore also tries an already accepted native locked-mode
checkpoint, with zero relative differential speed as an initial guess. It then
solves the full DAE and runs native event iteration. Acceptance still requires
zero locked slip and torque within static capacity, or correctly dissipative
sliding torque at the calibrated sliding/static ratio. No discrete state is
patched, no friction is smoothed, and the 0.85 ratio is unchanged.

Two points in this grid admit different locked/sliding solutions under different
continuation orders: (beta, delta) = (-1°, -10°) and (1°, 10°). Their moments differ
by up to 20.08 N·m and their lateral accelerations by less than 0.000873 m/s².
The selected map is consequently branch-dependent, not a uniqueness claim.
The report preserves the alternative results.

## First benchmark

One 15 m/s vehicle, beta -4° through +4° in 1° increments and steering command
-30° through +30° in 5° increments: **117/117 accepted points in 34.395 s**, one
worker and one BLAS thread. This includes initialization and recovery; it excludes
the one-time native export/build (132.1 s), plotting and validation. These are
single-run timings, not repeated-trial confidence bounds.

The first search accepted 80/117 in 40.3 s. Neighbor retries raised coverage to
89/117 but cost 137.3 s cumulatively. Explicit locked-mode recovery accepted the
remaining 28 points in another 5.1 s. Trying the locked branch earlier produced
the fresh 34.4 s result. Those intermediate runs are diagnostics, not additive
costs that a user needs to pay on every generation.

Checks at every accepted point: residual below 1e-6; native mode iteration
stabilizes without a state reset; differential admissibility; positive tire loads;
and pedal, steering, wheel direction and motor RPM bounds. The minimum sampled
tire load is approximately 95 N. The sampled range is approximately -21.32 to
+21.02 m/s²; these are **grid extrema, not an optimized operating envelope**.

## Validation and limits

- At 4 m/s², the zero-holding-torque YMD point matches the GGV formulation exactly
  in state, acceleration and required zero torque, using the dedicated export.
- Six selected points include sliding, locked, both turn directions and the two
  large-lateral-acceleration corners. Held-torque native backward-Euler checks
  run for 10 ms at 1 ms steps; all preserve the local operating point, positive
  loads and RPM bounds. Maximum acceleration departure is below 0.000301 m/s².
- Releasing the torque and solving native derivative consistency gives yaw
  acceleration with the predicted sign. Separate 1 ms and 0.5 ms backward-Euler
  release steps pass residual/event checks and turn in the predicted direction.
  Event iteration required a second continuous solve in one earlier sliding
  trial; such a pre-event result is not accepted by the final validator.
- Directional Jacobian checks at six points agree within 5e-7 relative error at
  the fine perturbations. Directions preserve fixed gauges: perturbing SOC at
  its clamp is not a feasible trim direction. One tire-related outer-point
  check needs 1e-7/1e-8 perturbations; the coarser 1e-6 perturbation does not resolve
  the same local derivative. The report retains the whole step-size sweep.

These are short **local DAE consistency tests**, not long event-localized
trajectories, cold-start reachability, global stability, a proof that all
branches were found, or comparison with a measured vehicle. The grid covers one
speed and one architecture/calibration. Different state layouts are rejected by
the existing trim-layout contract rather than silently interpreted as this car.

## Reproduce

Use a generated VehicleFMI wrapper with the audited 49-state layout:

```sh
python Tests/export_native_ymd.py /path/to/System.mo GeneratedVehicleClass /path/to/ymd_package
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python Tests/native_ymd.py /path/to/ymd_package /path/to/results
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python Tests/validate_native_ymd.py /path/to/ymd_package /path/to/validation --grid /path/to/results
cp /path/to/validation/report.json /path/to/results/validation.json
python Tests/plot_native_ymd.py /path/to/results
```

The report contains export hashes, per-point residuals, modes, commands and outputs.
NPZ files retain full states, derivatives, algebraics and native inputs. The HTML
provides interactive contours and a coverage plot; CSV contains the sampled map.
`Tests/recover_native_ymd.py` can independently retry locked branches on an older
incomplete grid. Research dependencies include NumPy, SciPy, FMPy (through legacy
GGV helper imports; no FMU is instantiated), and Plotly/Matplotlib for plotting.

Portable results: `Tests/review_results/native_ymd.json` and
`Tests/review_results/native_ymd_validation.json`. The wrapper source is embedded
in the former. Full local artifacts are under
`~/.cache/mbd-ymd-20261125/final/`; the compiled package is
`~/.cache/boblib_native_dae_ymd/`.

## Velocity sweeps and matrix reuse

Pass `--speed` to select a slice. `--jacobian-cache` enables residual-checked
chord steps, retaining a sparse LU factorization and row scaling from the nearest
accepted continuation point in the same discrete mode. Poor progress or a failed
stale-matrix line search triggers a fresh Jacobian. Every candidate still uses
the complete compiled DAE residual; tolerance, event iteration and physical
acceptance checks are unchanged. Matrix reuse is an opt-in research optimization.

At 15 m/s, the cached run accepted 117/117 points in 27.235 s versus the original
34.395 s (21% less time). It built 381 Jacobians, versus 510 in the baseline
profile. All selected differential modes matched; maximum differences were
3.57e-7 N·m in moment and 2.30e-9 m/s² in lateral acceleration. These are
single-run observations, not repeated timing statistics. The instrumented
baseline spent 29.45 of 37.95 s inside Jacobian construction, including native
residual evaluations; sparse factorization took another 3.54 s.

Run multiple independent native processes, each using one numerical thread:

```sh
python Tests/sweep_native_ymd.py /path/to/ymd_package /path/to/sweep \
  --speeds 10 15 20 25 --workers 2 --jacobian-cache
```

The batch runner records each slice's runtime, sampled peak resident memory and
coverage, and creates a speed-selector HTML page. Its total time includes process
startup and result writes, but excludes plotting and compilation. Each velocity
initializes and solves its own grid; no cross-speed interpolation is used.
Incomplete slices remain visible as incomplete results. The local validator
reads velocity from the selected grid report.

The measured 10/15/20/25 m/s batch accepted **468/468 points in 59.935 s**
with two workers. Per-slice solve times were 28.594, 27.078, 26.366 and 30.283 s,
respectively. Sampled peak resident memory was 642–678 MiB per worker. These
measurements use the same 117-point command grid at every speed, not an optimized
envelope. Portable timings and acceptance summaries are in
`Tests/review_results/native_ymd_sweep.json`.
