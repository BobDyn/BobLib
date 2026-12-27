# Changelog

## Unreleased

- Consolidate typed VI contracts, nested records and replaceable assemblies.
- Make brake reactions, halfshafts, mounts and wheel compliance explicit.
- Add single-axle KnC rigs and mirrored component fixtures.
- Standardize diagrams and validation gates.

See [development/migration.md](development/migration.md) for breaking class/record changes and
[development/release-readiness.md](development/release-readiness.md) for remaining validation.
Native/FMU export now includes editable independent calibration, dependency
validation and build provenance. SS/GGV analysis remains excluded.

### Performance

- The compact chassis evaluates each suspension corner once per pose. One
  evaluation now gives the pose and all first and second partial derivatives in
  the arm angle and the rack travel. Velocities, bias terms and Jacobian columns
  are combinations of these. Before, each direction and each new rate needed its
  own evaluation. A full set of corner kinematics takes a third of the time.
- A co-simulation FMU checks for events with only the equations that its event
  functions depend on. OpenModelica evaluates every equation of the model after
  each solver step. The event functions of a car need its drivetrain and rear
  wheels, which is 174 of the 929 equations of the Lite FMU. The checks give the
  same values. A 20 ms step of the Lite FMU takes about a third less time.

### Fixed

- `Tools/build_lite.py --direct-fmu` builds on Ubuntu, with the OpenModelica
  packages. Each stage compiles the bridge with GCC, the FMI headers come from
  FMPy, and MPI is linked only when SUNDIALS uses it.
- The LiteDirect clutch no longer locks at zero slip when the torque to hold it
  is above its static capacity. It slides on in the direction of that torque, as
  the MSL `Clutch` does. The driver also chooses the clutch state at zero slip
  anew at the start of each step. Before, a fast torque reversal could leave the
  differential locked at any load until the torque fell back under the capacity.
  A locked clutch holds up to 0.1% and 1e-6 N m above its static capacity, so
  that it does not chatter there and a clutch without capacity lets go inside
  the step in which the torque starts.

### Changed

These default vehicle behavior changes alter simulation results without any
change to user models.

- The road contact now uses the radial stiffness and damping of the tire from the
  vehicle record (`tire.wheel.vertical`). Before, `DoubleWishbone` and `Compact`
  used 100,000 N/m and 750 N s/m for every car and ignored the record. The shipped
  vehicles have 98,947 N/m and 115.844 N s/m.
- `make build-lite` builds the Lite FMU with the shared exporter. It used to run
  a separate conversion of the default vehicle to fitted axles, with its own
  model, compiler flags and comparison. `LITE_DIRECT_FMU=1` still builds
  LiteDirect for BobDIL, and `LITE_CONFIG` now needs it. For another calibration
  of the Lite FMU, extend `VehicleFMICompact`. A second build into the same folder
  replaces the FMU.
- `VehicleFMICompact` starts from its own calibration, as `VehicleFMI` does. It
  used the settled pose of the default vehicle, which is wrong for any other car.
  CI now exports it as the Lite FMU and compares it with `VehicleFMI`.
- The default differential is now `ClutchLSD`. It uses the MSL `Clutch`
  stick-slip friction model instead of the previous `tanh` lock-torque law.
- Each halfshaft now has a real rotor inertia of 0.02 kg·m². Before, this value
  only set the default halfshaft damping.
- `VehicleSim` now sets `rearBrakePlacement` to `Inboard`. Before, all four
  brakes acted at the wheel hubs.
- Electric vehicle experiments now set `world.driveTrainMechanics3D` to `true`
  as a `final` modifier.
- The closed-loop steady-state hold is now 1.0 s (previously 0.1 s), requiring
  sustained convergence rather than a brief passage through the tolerances.
  Set `steadyStateHoldDuration=0.1` explicitly for a legacy-duration comparison.
- The aero reference is now placed from the sprung center of mass, where the
  chassis frame sits. Before, the offset came from the start position, so it
  moved with the start pose and was off by the distance between the two (41 mm
  on lhre's Orion).
- A `DoubleWishbone` chassis with no solved start pose now starts with its
  sprung center of mass at the design position, lowered by the static deflection
  of its tires so that they carry the car. Before, it started at a center of
  mass that counted each unsprung corner mass once per axle instead of twice.
  The unused `pInitializationMass` and `pInitializationCG` are removed.
- Maneuver settling timeouts, tire-load limits and sideslip limits terminate
  normally and retain results. `terminationStatus` distinguishes those outcomes
  from accepted steady state; callers must inspect it rather than treating a
  zero process exit code as convergence. Invalid calibration still asserts.

The migration guide linked above covers the following changes to suspension
connections in existing models.

- Bellcrank2 and Bellcrank3 contain the push/pullrod (#91). Connect the
  wishbone rod pickup to the new `rodFrame` and set `rodMount`. Stabar contains
  both drop links: connect to `leftDroplinkFrame`/`rightDroplinkFrame` (were
  `leftArmFrame`/`rightArmFrame`) and set `leftDroplinkEnd`. The axle-level
  `leftPushrod`, `rightPushrod`, `leftDroplink` and `rightDroplink` components
  are removed.

### Fixed

- Inverter power tapers continuously within `voltageDeratingBand` of each DC
  voltage cutoff. The default band is 1 V. This resolves inconsistent operating
  points with resistive sources near the cutoff and changes power availability
  inside that band. Fixed-table efficiency interpolation exposes its derivative
  while preserving the table values and endpoint extrapolation.
- The maneuver load limiter uses latched stop-event values for its smooth
  steering-rate ramp, keeping load feedback outside the discrete event solve.
- A failed solve of a bellcrank pushrod loop or a stabilizer-bar drop-link loop
  can no longer move the linkage to its second assembly (#91). These loops are
  now solved in closed form, like the wishbone loop, on the branch chosen at
  initialization. The bellcranks now contain their push/pullrods and the
  stabilizer bar contains its drop links. The single-axle test rig's
  kinematics and loads are unchanged to 1e-12. That match does not cover
  full-vehicle runs: the solver now integrates different equations, so expect
  differences on the order of the solver tolerance. A push/pullrod pulled out of reach of its bellcrank now
  stops the run with a message that names the rod.
- Frame mass, CG, inertia and reference points, the aero mount offset and
  static toe and camber now take effect when overridden at run time. OMC used
  to fold them into the compiled model, so an override was accepted and did
  nothing. Default results are unchanged. Suspension hardpoints still need a
  rebuild.

### Performance

- FMUs from `Tests/modelica_fmu_export.py` solve faster. Torn linear systems
  of two or more unknowns reuse their last LU factors with refinement, and
  CVODE keeps its Jacobian for up to 500 steps instead of 51. Results change
  only within the solver's error. In lhre's Orion FMU, a 20 ms step takes
  43.3 ms of CPU on x86 instead of 140.9 ms.
- FMUs from `Tests/modelica_fmu_export.py` now use the input derivatives that
  an importer sets with `fmi2SetRealInputDerivatives` inside each CVODE call.
  Before, CVODE held each input at its value from the start of the call. An
  importer that sets no derivatives gets the same results as before. An
  importer that ramps its commands over each step can solve much faster. On
  lhre's 30 s slalom bench at 20 ms steps, the Orion FMU takes 15.5 ms of CPU
  per step with all three driver inputs ramped, and 34.2 ms with them held.
  An importer that ramps from the last command to the new one applies each
  command half a step later on average, so the ramp is its choice.
  A derivative lasts for one step. To ramp on, set it again before the next one.
- `Tests/modelica_fmu_export.py` and `Tools/export_fmu.py` now share one solver
  runtime, `Tools/fmu_runtime.py`. The catalog FMUs get the two changes above.
  The `VehicleFMI` export carries BobLib's C headers, so it rebuilds from its own
  sources on another machine, and clang no longer optimizes its metadata
  initializer, which took most of the build.
  Relations in the catalog FMUs now switch back only after they pass their
  threshold by the full tolerance, as in the `VehicleFMI` export. Before, the
  band was 10,000 times narrower.
- Every exported FMU starts CVODE again when a Real input jumps between
  communication steps. Before, only the catalog FMUs did. CVODE also starts
  again when an input triggers an event at the start of a step, or when an
  event lands within rounding of its end. In those two cases a `reinit` could
  get lost.
- An FMU that gets no tolerance from its importer now uses nominal values that
  depend on parameters. `fmi2Reset` clears the input derivatives.
- `fmi2SetupExperiment` rejects a requested tolerance that is not positive and
  finite in every exported FMU, not only in the catalog.
- Several instances of one FMU in a process no longer disturb each other. An
  error in a C function, such as a suspension corner that cannot close, now fails
  the step with `fmi2Error`. The instance then refuses further steps until
  `fmi2Reset`. Before, it ended the host process in Python, or with a second
  instance in any host. To free one instance no longer breaks the others, and
  each instance keeps its own event tolerance. This needs a build with POSIX
  threads, which both exporters make. Call the instances from one thread at a
  time, because they share OpenModelica's memory pool. For parallel runs, use
  processes.

## 0.2.0 - 2026-08-09

Minor release focused on physically consistent vehicle initialization, correct
left/right and reverse-operation behavior, and stronger pull-request validation.

### Added

- Added a vehicle-owned quasi-steady-state initialization record populated from
  gravity-enabled four-post suspension solutions. The standard `VehicleSim`
  entry point now starts from the coupled chassis pose and four lower-arm
  coordinates, and exposes all four suspension spring lengths.
- Added complete symmetric-axle mass-property combination so reported vehicle
  mass, center of gravity, and inertia include both axle sides.
- Added focused Modelica regressions for rotated contact frames, motor direction,
  tire force frames, wheel mirroring and units, aerodynamic force direction,
  reverse transient slip, and signed vector angles.

### Fixed

- Resolved ground-contact connector forces in each connector's local frame and
  tire shear loads in an orthonormal road frame.
- Preserved motor mechanical-power sign during reverse motoring and regeneration.
- Preserved mirrored right-wheel toe and inclination through concrete chassis
  redeclarations, and made the degree-valued alignment API explicit.
- Applied aerodynamic drag opposite the complete vehicle-relative airflow vector.
- Preserved reverse longitudinal-slip sign and aligned transient-slip initial
  states with the same low-speed regularization used by their dynamics.
- Made signed vector-angle magnitude invariant to input scale and reference-axis
  skew while defining neutral behavior for degenerate inputs.
- Removed the artificial suspension settling transient at the start of the
  standard vehicle simulation. The rebased reference run reduced initial total
  tire-load error from 136.178 N to 0.04396 N and first-two-second RMS error from
  52.535 N to 6.133 N.

### Validation

- Pull-request CI now executes all initialization baselines in addition to
  formatting and smoke translation, preventing stale flattened-model baselines
  from merging unnoticed.
- The full OpenModelica release gate passed for the `v0.2.0` release branch,
  covering translation, 34 initialization fixtures, physical baselines, and
  signal-level regressions.
- The standard ramp-steer `VehicleSim` initialized without homotopy, produced
  finite recorded outputs, retained positive tire loads, and terminated normally
  at the QSS plateau.

## 0.1.1 - 2026-07-05

Patch release for four-post solver robustness.

### Fixed

- Held the four-post heave input at zero through the roll phase so the standard
  four-post template keeps a consistent time horizon for combined heave and
  roll evaluation.

### Validation

- GitHub push CI and the manual full OpenModelica release gate passed during
  the 0.1.1 release check, including translation, initialization baselines,
  physical validation baselines, and signal-level regressions.

## 0.1.0 - 2026-06-21

Initial standalone BobLib release aligned with Modelica Standard Library 4.1.0
and VehicleInterfaces 2.0.2.

### Added

- Standalone `BobLib` package with public subsystem domains organized around
  VehicleInterfaces contracts.
- Standard runnable entry points:
  `BobLib.Experiments.Standards.VehicleSim`,
  `BobLib.Experiments.Standards.VehicleFMI`, and
  `BobLib.Experiments.Standards.FourPostSim`.
- Vehicle, FMI, and four-post template families for FSAE-style EV vehicle and
  double-wishbone suspension architecture comparisons.
- Publish/subscribe bus routing for driver intent, chassis measurements,
  battery and motor measurements, electric-drive commands, driveline commands,
  brake commands, and atmosphere-owned ambient signals.
- Standard EV stack with battery, inverter, motor, fixed-ratio transmission,
  rear final-drive differential, standard VCU, VCU-commanded mechanical brakes,
  CFD aero map, constant atmosphere, and detailed double-wishbone
  suspension/tire/contact models.
- `BobLib.UsersGuide` tutorial package covering template execution, vehicle
  construction, bus usage, lumped model authoring, core physics changes, and
  validation workflow.
- README guidance that makes `BobLib.UsersGuide` the authoritative
  version-specific documentation source, with BobDocs serving as a web mirror
  or extension.
- Third-party dependency notices for Modelica Standard Library 4.1.0 and
  VehicleInterfaces 2.0.2.
- Sibling `Tests/BobLibTest` Modelica test library and pytest-based checks for
  formatting, translation, initialization, physics validation, runtime, and
  regression behavior.

### Validation

- Release gate is `make test`, which runs Modelica formatting tests,
  translation checks, initialization baselines, physical validation baselines,
  regression simulations, and focused structural checks.
- The included vehicle and component models are regression-tested engineering
  baselines. They are not validated replicas of any specific vehicle.

### Known Limits

- Vehicle-specific records still require team measurement and validation before
  design decisions.
- BobSim remains the workflow layer for repeatable studies, plots, reports,
  envelope maps, and sensitivity sweeps.
