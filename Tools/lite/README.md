# Lite vehicle tooling

[Build selection](../build_lite.py) chooses the compact model or the
[direct FMU pipeline](../build_lite_direct.py). The direct pipeline stages
the [vehicle wrapper](runtime/PortVehicle.mo), generates solver code, then
[packages the archive](build_lite_direct_fmu.py). The [driver bindings](bobdil.py)
map the exported channels to the BobDIL plugin.

## Which Lite FMU to use

There are two compact vehicle FMUs. Use the first one unless you need BobDIL.

| | Lite FMU | LiteDirect |
| --- | --- | --- |
| Model | `VehicleFMICompact`, any catalog layout. Extend it to use a vehicle record of your own | One fixed layout, generated C matched to `VehicleFMI` |
| Inputs, outputs, units | The same as `VehicleFMI` | Its own list for BobDIL |
| Solver | CVODE with the shared runtime of `Tools/fmu_runtime.py` | A separate CVODE driver in an x86-64 worker process |
| Platforms | Every platform that can compile the exported sources, arm64 included | Linux x86-64 |
| Build | `make build-lite`, or `Tools/export_fmu.py --implementation compact` for another layout | `make build-lite LITE_DIRECT_FMU=1` |
| Check | `test_lite_fmu_reproduces_the_assembled_vehicle` in CI | [Driver check](../../Tests/check_lite_bobdil_fmu.py) |

The Lite FMU has the same bodies, tires, driveline and controls as the
assembled `VehicleFMI`. Only the formulation differs, so the two must agree to
solver error. `Tests/test_modelica_fmu_export.py` checks that on a launch, a
turn, a stop and a relaunch, for the shipped car and layout. The assembled vehicle
stays the reference. The test builds both with `Tests/modelica_fmu_export.py`.
`Tools/export_fmu.py` uses the same model and runtime with other compiler flags.

## Components

The mechanics under `BobLib.Chassis.Internal.Lite` assemble shared geometry and
body inertia. They expose mechanical ports for the surrounding Modelica plant.
They are internal components, not a replacement vehicle default.

`Tools/build_lite.py` builds the Lite FMU of the default layout with the shared
exporter. `--direct-fmu` builds LiteDirect instead. Its optional JSON recipe
accepts schema_version=1, vehicle, pVehicle and pInitialization. Calibration
stays in nested records. Unknown architecture fields, other vehicle names,
executable expressions and nonfinite values fail explicitly. The Lite FMU needs
no recipe: its `pVehicle` calibration values are FMU parameters, and a vehicle
record of your own selects another car. `make build-lite` checks that every
calibration value stays a parameter. `Tests/modelica_fmu_export.py` does not:
OpenModelica can turn a value into a `calculatedParameter` there, and a new
start value then has no effect. Change the vehicle record instead.

The fitted-actuation components live in
`BobLib.Chassis.Suspension.Components.FittedActuation`. Its coordinate range
is [-0.14, 0.18] rad, with 64 quintic segments. Leaving that envelope raises an
assertion. No extrapolated suspension geometry is qualified. The component
reference contains frozen assembled Bellcrank3 and Stabar implementations from
BobLib f35fa2f, before the closed-form replacement. These are isolated reference
fixtures and do not restore old components to the production library.

`Tools/export_fmu.py --implementation compact` exports the experimental compact mechanical-port
vehicle with driver inputs. It accepts direct, bellcrank or stabilizer actuation
per axle, four existing differential choices, front outboard/inboard brakes and
rear outboard/inboard/differential-input brakes. Rotor effects and rigid shafts
are explicit switches. Enumeration is not validation of every combination.
Unsupported names fail in the CLI. The vehicle starts from its own
calibration, at design suspension height on loaded tires. CI compares only the default layout
with the assembled vehicle.

`Tools/export_fmu.py` and `Tools/build_native.py` select assembled, independent
or compact mechanics through `--implementation`. Assembled remains the default.
The separate driver export remains available. See
[the vehicle catalog](../../development/vehicle-catalog.md). Shared calibration padding now has one implementation. Source
fingerprints include native helper headers and the compact Modelica wrappers.
The export manifest records wrapper hash, C optimization and CMake overrides.
The exporter copies `BobLib/Resources/Include` into the FMU sources and makes
the CMake include path relative. The export fails if that folder is missing or
if `CMakeLists.txt` still names an absolute BobLib include path after the edit.
Read the actual FMU modelDescription.xml and parameter manifest for editability.
Set eligible numeric calibration before initialization. Structural choices and
array sizes require a new build. Do not infer arbitrary runtime tunability.

## Reproduction

Use Modelica 4.1.0, VehicleInterfaces 2.0.2, OpenModelica, Clang, CMake and the
Python dependencies from `uv sync`. Use new artifact directories.

```sh
omc Tools/msl_setup.mos
python -m pytest Tests/test_build_lite.py Tests/test_fitted_actuation_prototype.py Tests/test_lite_geometry_cache.py Tests/test_lite_dynamics.py Tests/test_fmu_export.py
python Tools/export_fmu.py --implementation compact --output /path/to/new-fmu --jobs 2
```

Some OpenModelica installations place static SUNDIALS archives outside the
exported CMake search path. Supply explicit overrides when needed, for example
`--cmake-option=-DSUNDIALS_CVODE_LIBRARY=/path/to/libsundials_cvode.a` and
`--cmake-option=-DSUNDIALS_NVECSERIAL_LIBRARY=/path/to/libsundials_nvecserial.a`.
Paths are recorded in the artifact manifest, not embedded in repository source.

Generated sources, binaries, FMUs and traces belong outside source PRs.

The integration check `python Tests/check_compact_fmu.py artifact.fmu report.json`
verifies embedded header hashes and binary dependencies, reads actual FMI
variability, and interleaves two native CVODE instances with different driver
masses. The check covers 0.2 s of commands at 120 Hz and is not a fidelity or
latency qualification. `Tests/compare_lite_vehicle_ports.py /path/to/new-report`
compares the port vehicle to the assembled vehicle using gbode/esdirk4.
