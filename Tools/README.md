# Reusable native binaries, FMUs, and DAE exports

Build a fixed vehicle architecture once, then set its independent calibration
before each new run. This includes suspension hardpoints, masses and inertias,
spring/damper curves, tire coefficients, aerodynamic maps, and electrical and
driveline calibration. Architecture selections and array capacities are fixed
at compilation. This is run-to-run calibration, not moving hardpoints during a run.

Requires OpenModelica 1.27.1, Modelica 4.1.0, VehicleInterfaces 2.0.2, Clang and
CMake. Install the Python test dependencies from `Tests/requirements-dev.txt`.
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
derived damping must recalculate from their independent inputs. Default bearing
curve loads that depend on stiffness are also derived; explicit independent table
bindings remain setters when the compiler confirms parameter causality. `structural`
entries describe fixed choices, not setters. Export fails when a numeric
calibration is silently frozen, a known dependency becomes editable, or a
VehicleDefn field disappears from compiler metadata.

Spring and damper tables have 64 rows, with configurable active point counts.
Aero maps have 16 points per axis. Only the active rows/cells participate;
counts and ordered breakpoints are validated by the plant. Values in unused
capacity have no effect. Array dimensions cannot change without rebuilding.

## Runtime compatibility and validation

The exporter applies guarded workarounds to the generated OpenModelica runtime
copies for metadata compilation, tiny integration intervals, input changes,
homotopy initialization, FMI tolerance and state-event localization. It does
not modify the installed compiler. Unknown compiler source patterns fail the
build. Review these workarounds when upgrading OpenModelica.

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

## Native DAE interface

`Tools/export_dae_system.py` exports OpenModelica's **index-reduced** system
`F(t, x, xdot, z, u) = 0` as generated C equations, sparse Jacobian metadata,
a compiled bridge and a Python package. This is not an FMU or a dump of the
original symbolic equation graph. The bridge and Python runtime live together
under `Tools/native/`.

```sh
python3 Tools/export_dae_system.py MyVehicle build/vehicle_dae --source MyVehicle.mo --lto --jobs 2
```

With `build` on Python's import path:

```python
from vehicle_dae import load

system = load()
point = system.solve_consistent()  # fixes x; solves for xdot and algebraics
residual = system.residual(0, point['x'], point['xdot'], point['z'])
jacobian = system.jacobian(0, point['x'], point['xdot'], point['z'])
```

Initialization supplies a guess; use `solve_consistent` before interpreting its
derivatives and algebraic variables. Consistency is not steady state: the state
derivatives need not vanish. Operating-point constraints, event-mode validity,
transient reproduction and physical acceptance remain the study runner's job.
The bridge holds discrete modes fixed during residual/Jacobian trials; callers
perform event iteration explicitly. Use one instance per process, on its owning
thread. Input channels depend on the exported model wrapper; a maneuver-driver
wrapper does not become a controlled YMD experiment merely by exporting its DAE.

Current support is Linux with a matching OpenModelica C runtime. The package is
not a standalone cross-platform wheel and does not bundle shared dependencies.
BobSim's `common.model_bundles` pairs exports with executable wrappers, fingerprints
the bridge/compiler/runtime, validates relocation and consistency, and packages
them for the binary catalog. The standalone exporter above does not perform that
catalog validation. Runtime calibration parity with the executable must be
demonstrated before reusing its setter contract with the DAE.

`Tests/test_dae_system.py` compiles a small nonlinear DAE and checks both algebraic
branches, sparse Jacobians, an implicit step, explicit events, exception recovery,
and process/thread restrictions.

FMU CMake configuration uses the compiler’s installed `lib/omc` CVODE directory
when available, rather than assuming a distribution-specific multiarch layout.
It falls back to the generated discovery rules on other installation layouts.

### Experimental native solver corrections

`Tools/native/runtime_corrections.py` retains the source-locked Linux
OpenModelica `v1.27.0-cmake` IDA and CVODE investigations. It builds an isolated
shared library, rejects other compiler versions/source hashes, and records the
patch, compiler command, library dependencies and output hash. It does not install
anything, change solver defaults, or qualify an artifact for distribution.

```sh
python3 Tools/native/runtime_corrections.py ida --source /path/to/ida_solver.c --output build/ida-candidate
```

Supply the unmodified upstream solver source matching the hash in
`Tools/native/patches/manifest.json`. To test the resulting adapter, set
`LD_PRELOAD` to the manifest's absolute `library` path **only in the benchmark
child process**. Use the same OpenModelica installation for model compilation,
adapter compilation and execution. Keep the manifest with measurements; an
adapter is not a portable binary. Generated build products remain untracked.

The IDA candidate addresses cancellation in numerical DAE Jacobians, makes
`noSuppressAlg` agree with its documented meaning, bounds integration at known
sample events, and restores initial-consistency limits of 5 step attempts,
4 Jacobians and 10 Newton iterations. The existing line-search fallback remains.
Suppressing algebraic local error estimates still requires solving the algebraic
residuals. The unit floor in the finite-difference scaling is experimental and
requires calibration/units coverage before broader use. These changes apply to
the generated `--daeMode` executable, not the Python bridge's nonlinear solver.

The CVODE candidate replaces the installed runtime's tiny-step assertion with
linear advancement and permits interpolation between output points up to known
sample events. It follows the corresponding logic in upstream OpenModelica's
CVODE implementation; it is not a full runtime upgrade.

Source references: [OpenModelica IDA](https://github.com/OpenModelica/OpenModelica/blob/v1.27.0/OMCompiler/SimulationRuntime/c/simulation/solver/ida_solver.c),
[upstream CVODE](https://github.com/OpenModelica/OpenModelica/blob/master/OMCompiler/SimulationRuntime/c/simulation/solver/cvode_solver.c),
and [SUNDIALS initial-consistency controls](https://sundials.readthedocs.io/en/latest/ida/Usage/index.html).

## Operating-envelope and response research

[Native wrappers](native/README.md) document the opt-in solver cache and
GGV/YMD benchmark entry points. [Research notes](../docs/native-research.md)
and [YMD formulation](../docs/native-ymd.md) preserve historical validation and
its limits. These tools require fresh model-specific acceptance checks before
production use. `export_python_system.py` provides the earlier FMI-backed
Python interface for comparison; it is distinct from the native DAE export.
