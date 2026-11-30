# Reusable native binaries and FMUs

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
derived damping must recalculate from their independent inputs. `structural`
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

## Python equation systems

Export the vehicle plant as a Python package with structured equations and a
compiled FMI 2 Model Exchange model:

```sh
python Tools/export_python_system.py --output /tmp/vehicle_system --jobs 2
cd /tmp
python -m pip install -r vehicle_system/requirements.txt
python -m vehicle_system.example 0.1
```

The package runs on the build host's OS/CPU without OpenModelica, BobLib sources,
or BobSim. Copy the package together with its FMU and metadata. `_build/` contains
build diagnostics and may be removed before distribution. The exporter refuses
to overwrite an existing directory; failed builds retain diagnostics. It defaults
to the plate differential and enables rotor mechanics. Suspension, differential
and brake choices use the same CLI choices as the existing FMU exporter.

```python
from vehicle_system import load

system = load()
with system.initialize() as point:
    x = point.initial_state.copy()
    dx = point.rhs(point.initial_time, x)
    residual = point.residual(point.initial_time, x, dx)
    signals = point.read(["velX", "accY"])
    switches = point.event_indicators(point.initial_time, x)

# A separate, fresh simulation with input/state/time-event handling.
trajectory = system.simulate(0.1, outputs=["velX", "accY"])
```

`state_names` gives vector order; `state_nominals` supplies scaling after
initialization. `system.json` records units, variable roles, source hashes, compiler
version and runtime fixes. `equations.xml` contains the backend DAE equations,
MathML, adjacency and solving information. This export uses equation form:
OpenModelica 1.27.0's `dumpResiduals=true` emitted malformed XML in the reproducer.

The callable residual is **xdot - f(t,x,u)** after OpenModelica's state selection
and index reduction. Algebraic loops remain in the compiled MBD model; algebraic
variables are readable but are not additional independent Python unknowns. This
is not a raw, fully implicit F(x,xdot,z,u) evaluation API or a pure Python
translation of Modelica. FMI-settable initial values are accepted by name; unknown
and non-settable names fail. Inputs to `rhs` must be continuous Real inputs;
omitted inputs retain their previous values in that session.

Residual evaluation holds the initialized discrete mode fixed. It does not
advance integration history or perform event iteration. Event indicators and the
next scheduled event time are exposed for a future trim solver. A root alone does
not establish mode validity or dynamic stability. Vehicle trim must specify
relative-equilibrium derivatives (positions and wheel angles keep advancing),
freeze selected operating conditions such as charge, and choose independent
controls/constraints. Do not zero all state derivatives to trim a moving vehicle,
or integrate `rhs` across events without an event-aware driver. `simulate` delegates
that lifecycle to FMPy/CVODE and creates a fresh instance; it does not yet resume
an initialized residual session or accept arbitrary saved-state checkpoints.

The exporter patches only generated runtime copies, with source-layout guards:
ME derivative/indicator evaluation refreshes algebraic outputs, continuous-time
reads preserve discrete pre-values, and event iteration reports actual state
resets. The Python driver conservatively resets external integration history at
every event boundary, including input changes that do not change state values. These fixes supplement the
existing guarded homotopy and metadata-compilation fixes; the installed compiler
is untouched. Custom models with delay/spatial-distribution history or changing
state selection need separate validation before using residuals for trim.

Custom systems can use a qualified class and additional Modelica source files:

```sh
python Tools/export_python_system.py --model MyPackage.Plant --load /path/to/MyPackage/package.mo --output /tmp/my_plant
BOBLIB_TEST_PYTHON_SYSTEM=1 python -m pytest Tests/test_python_system.py
```

The runtime tests cover a nonlinear algebraic constraint, analytic transient
solutions, independent calibration across fresh instances, a Python nonlinear
operating-point solve, state-reset events, artifact integrity, and import/use with
no compiler on PATH. Full GGV/YMD trim constraints and continuation are separate
work; this package supplies the equation interface for that work.

The experimental `Tests/benchmark_python_operating_points.py` consumes an existing
full-vehicle Python bundle and measures constant-speed cornering trim with SciPy.
For example, using an environment containing the bundle requirements and SciPy:

```sh
python Tests/benchmark_python_operating_points.py \
  --system /path/to/vehicle_system --output /tmp/corner-trim-review \
  --speeds 10 15 20 --ay 0 .5 1 2 4 8 12 16 --budget 15
```

This is an architecture-specific feasibility benchmark, not the public steady-state
API or an envelope generator. It checks the audited 49-state ordering and reference
plate friction calibration. Position/phase gauges permit wheel spin and translation;
XYZ angle rates and centripetal acceleration describe relative equilibrium. SOC is
held at its initialized value and battery polarization is equilibrated. Halfshaft
twist rates vanish. Pedal, steering and yaw rate are solved with the vehicle states.

Acceptance requires a small equation residual, valid differential torque/slip,
positive wheel loads and a pedal within its limits. Solver success alone is
insufficient. A failed solve is not an envelope boundary. The benchmark attempts
the sliding branch when the locked solution exceeds static capacity; it does not
provide general mode enumeration or adaptive continuation. Its optional one-second
transients check local consistency and a small rear-wheel-speed perturbation, not
global stability or reachability from a cold start. The internal FMI state-injection
experiment establishes discrete friction history before applying a perturbation;
copying continuous states alone is not a valid checkpoint restore.

The output retains timings, rejected attempts, commands, full state vectors, binary
and runner hashes, and transient traces. Build time is separate. The experimental
GGV extension below adds acceleration/braking and boundary searches. Nonzero-yaw-
moment YMD constraints and other architectures remain separate work.

## Native runtime wrappers and research

Native solver interception, compiled DAE bridges and their Python adapters live
in [native/](native/README.md). Export entry points stay in this directory;
wrapper implementations and runtime-specific code belong in `native/`.

The [operating-point research notes](../docs/native-research.md) retain the GGV,
continuation and native DAE benchmark history. These are experimental results,
not a production envelope-generation contract.
