# Reusable native binaries and FMUs

Build a fixed vehicle architecture once, then set its independent calibration
before each new run. This includes suspension hardpoints, masses and inertias,
spring/damper curves, tire coefficients, aerodynamic maps, and electrical and
driveline calibration. Architecture selections and array capacities are fixed
at compilation. This is run-to-run calibration, not moving hardpoints during a run.

Requires OpenModelica 1.27.1, Modelica 4.1.0, VehicleInterfaces 2.0.2, Clang and
CMake. Install the Python test dependencies with `uv sync` (pinned in `uv.lock`).
Binaries target the build host; build separately for each operating system and
CPU architecture.

```sh
python3 Tools/export_fmu.py --front stabar --rear stabar --rear-brakes Inboard --output build/fmu --jobs 4
```

Use `--all` for all nine suspension pairs. `--front-brakes`, `--rear-brakes`,
`--differential` and `--rotor-effects` select additional compiled variants.
The default brake selection is outboard at both axles; the example explicitly
selects rear inboard brakes. `Tools/architectures.json` defines the architecture
and table-capacity contract. `--driver` exports the existing maneuver driver.
No VehicleSimSS or GGV analysis is included.

Each artifact directory contains its Modelica wrapper, build logs,
`build-timings.json` and `manifest.json`. FMUs also embed provenance in
`resources/boblib-build.json`. Source and artifact hashes identify the exact
build, including uncommitted source changes; a source change during a build
fails the export.

## Calibration contract

Only `manifest.json`'s `parameters` entries are editable. Set these before FMI
initialization and create a fresh instance for each configuration. `derived`
entries are read-only diagnostics: combined mass/inertia, geometry aliases and
derived damping must recalculate from their independent inputs. `structural`
entries describe fixed choices, not setters. Export fails when a numeric
calibration is silently frozen, a known dependency becomes editable, or a
VehicleDefn field disappears from compiler metadata.

In the default vehicle export, each wheel bearing axis has a three-point law.
The two signed loads derive from that axis's translation or rotation stiffness.
Changing stiffness before initialization recalculates both endpoints and the
associated damping. A native wrapper that explicitly binds measured bearing
tables provides its own independent table entries.

Spring and damper tables have 64 rows, with configurable active point counts.
Aero maps have 16 points per axis. Only the active rows/cells participate;
counts and ordered breakpoints are validated by the plant. Values in unused
capacity have no effect. Array dimensions cannot change without rebuilding.

## Runtime compatibility and validation

The exporter applies the guarded edits in `Tools/fmu_runtime.py` to the generated OpenModelica runtime
copies for metadata compilation, tiny integration intervals, input changes,
homotopy initialization, FMI tolerance and state-event localization. It does
not modify the installed compiler. Unknown compiler source patterns fail the
build. Review these workarounds when upgrading OpenModelica.

The exporter also shortens the event check. OpenModelica evaluates all equations
of the model after each solver step. The exporter reads the generated C and keeps
only the equations that the event functions depend on. If it finds C that it does
not know, it keeps all equations and prints the reason, because a missing equation
could hide an event. `make modelica-fmu` proves the result for `VehicleFMI` and the
Lite FMU: the FMU makes each skipped value invalid and compares every event check
with a check of all equations. The same tests hold the Lite FMU to a budget of
solver evaluations, so a change that slows it down fails on any machine.

```sh
BOBLIB_TEST_FMU_RUNTIME=1 python3 -m pytest Tests/test_fmu_events.py Tests/test_fmu_homotopy.py Tests/test_fmu_tolerance.py
```

FMI 2.0 Co-Simulation is the tested execution mode. Combined ME/CS export also
contains a Model Exchange interface, which is not certified here. Passing
metadata checks does not establish physical validity of arbitrary calibrations
or acceptance of all architecture combinations.

## Native export and cross-runtime verification

```sh
python3 Tools/build_native.py --front stabar --rear stabar --rear-brakes Inboard --output build/native
python3 Tools/verify_fmu.py build/fmu/BobLibVehicle_DWBCStabar_DWBCStabar_RearInboard/BobLibVehicle_DWBCStabar_DWBCStabar_RearInboard.fmu --native build/native/BobLibVehicle_DWBCStabar_DWBCStabar_RearInboard/BobLibVehicle_DWBCStabar_DWBCStabar_RearInboard --output build/verification
```

The native executable accepts `-overrideFile` before initialization. Keep the
runtime files listed in its manifest together. The supported verifier rejects
unknown/noneditable overrides and uses a fresh process for each configuration.
An arbitrary direct command-line override is not a replacement for that contract.

The standalone verifier requires FMPy and NumPy, but no compiler, BobLib sources,
or BobSim. It checks baseline, changed calibration and unused table capacity,
and optionally compares the same cases with a matching native artifact.
`Tests/test_calibration_dependencies.py` builds a separate record probe and checks
actual default/changed/default propagation in native and FMU runs, including
combined mass, all CG coordinates and all inertia entries. To compare a reused
full-vehicle artifact with separately translated calibration families, set
`BOBLIB_CALIBRATION_FMU` and `BOBLIB_CALIBRATION_NATIVE` and run
`Tests/test_calibration_rebuild.py`.

## Source organization

Native runtime adapters have a dedicated home in [native/](native/README.md).
Build/export commands remain here; model equations belong in `BobLib/`, and
verification fixtures belong in `Tests/`. Generated artifacts stay under `build/`
or an external output directory. See [development guidance](../development/README.md)
for checks and [release status](../development/release-readiness.md) for validation scope.
## Parallel vehicle mechanics

Both `build_native.py` and `export_fmu.py` accept `--implementation assembled|independent|compact`.
They use the same library vehicle boundary and keep assembled mechanics as the default.
See the [vehicle catalog](../development/vehicle-catalog.md) for reusable components,
parallel maneuver entry points and experimental limits.

## Compiled DAE interface

`python Tools/export_dae_system.py --help` lists options for compiling residual equations from a local Modelica model with OpenModelica. The package contains a Linux shared library, metadata and an interface for evaluating residuals and Jacobians. Builds depend on the compiler and runtime on the target machine. `python -m pytest Tests/test_dae_system.py` checks both algebraic branches of a small model and an implicit step.

## Driver-controlled Lite FMU

The Linux x86-64 build uses OpenModelica, the C toolchain, Clang, the OpenModelica solver libraries and the test environment in `uv.lock`. The tested local compiler was OpenModelica 1.27.0. Generated equation checks stop the build if the compiler layout differs.

```sh
make build-lite LITE_DIRECT_FMU=1 LITE_LOW_SPEED=1 LITE_OUTPUT_DIR=build/driving
```

The result is `build/driving/LiteDirect.fmu`. A sibling directory ending in `.native` keeps the translation, generated kernels and a two-second launch check. Each run uses new output paths. Omitting `LITE_LOW_SPEED` retains the reference slip transient. Without `LITE_DIRECT_FMU`, `make build-lite` builds the Lite FMU, see [which Lite FMU to use](lite/README.md#which-lite-fmu-to-use).

The experimental export uses the flat-road EV with bellcranks and stabilizer bars on both axles, outboard brakes, scalar rotor inertias and a clutch LSD. The source in `Tools/lite/runtime/PortVehicle.mo` fixes the translation layout used by the code generator. The FMU holds 49 states. A successful build verifies the layout and a launch on the build host. Accuracy and deadline margins depend on the vehicle, maneuver and machine.

`LITE_CONFIG=recipe.json` supplies a nested `pVehicle` record with Real parameters and complete numeric arrays. The direct path rejects unsupported initialization records, inactive fields and structural switches. The archive stores excluded fields and their reasons in `resources/boblib-build.json`. A change of architecture requires its own translation.

Commands are accelerator and brake fractions and positive-left handwheel radians. The initial speed is in m/s. BobDIL supplies first derivatives so that commands ramp from the last sample to the current sample over each 120 Hz interval. A host without derivatives holds the supplied inputs during the step.

## Driving validation

These commands use a fresh driver export from the preceding example. The reference builder recompiles the frozen Modelica sources before projection. The first comparison checks the solver against those continuous equations. The second builds the assembled multibody vehicle independently and checks the same inputs. Both comparisons use the default calibration. The tire switch in the second command must match the export.

```sh
python Tests/build_lite_references.py build/driving.native/model build/continuous
python Tests/check_lite_fmi_accuracy.py build/driving/LiteDirect.fmu build/driving/accuracy --references build/continuous --rate 120
python Tests/check_lite_fmi_mbd.py build/assembled build/driving --low-speed-relaxation
```

The four cases cover launch, braking, steering and combined launch and steering. The MBD comparison also checks parameter names, types and initial values. The separate parameter tests measure activity. Matching declarations alone establish only the record contract.

The Linux checks below use the native BobDIL plugin in `../BobDIL/build/native`. The `BOBDIL_PLUGIN` environment variable can select another build. Timing results include host scheduling effects. The spin and relaunch check targets the shorter low-speed relaxation option.

```sh
python Tests/check_lite_bobdil_fmu.py build/driving/LiteDirect.fmu build/paced --linear --worker-cpu
python Tests/check_lite_step_recovery.py build/driving/LiteDirect.fmu
python Tests/check_lite_spin_stop.py build/driving/LiteDirect.fmu --paced
```

## Docs check

`Tools/docs_check.py` fails when a Markdown doc names a path, a link or a
`make` target that does not exist. `make test-python` runs it through
`Tests/test_docs_check.py`, so the required Python Checks job catches doc
drift in the PR that causes it. Run it alone with:

```bash
python3 Tools/docs_check.py
```

It skips placeholders (`<name>`, `*`), paths that `.gitignore` covers, bare
folder names and paths inside a submodule. If a doc names a missing path on
purpose, add a glob for it to `.docs-check-ignore` at the repo root with a
comment that says why. A `doc: <glob>` line skips whole files. A `make <glob>` line allows a `make`
target that no makefile here defines. BobSim and
lhre run the same script. Keep the copies the same.

## Operating points

The compiled system interface provides residuals and Jacobians for solving steady operating points. The native GGV tools trace acceleration limits over speed and direction. The YMD fixture applies a world-vertical holding torque at the chassis and reports the opposite torque as yaw moment demand. Its four-input export is separate from the three-command driving FMU.

```sh
python Tools/export_native_ymd.py --help
python Tools/native/native_ymd.py --help
python Tests/adaptive_native_ggv.py --help
```

These tools are experimental. Full-vehicle validation depends on the selected wrapper, operating region and convergence checks. The small compiled fixtures exercise the numerical interfaces.
