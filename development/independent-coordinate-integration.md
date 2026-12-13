# Independent-coordinate chassis

`BobLib.Chassis.IndependentCoordinates` selects projected moving-corner mechanics
inside the existing double-wishbone assembly. `DoubleWishbone` remains the default.
The selected axle still owns its actuation, wheel compliance, tires and bearings.
The corner projects lower-arm, upper-arm and tie-rod inertia into the chassis and
rack coordinates. Upright mass remains in the wheel stack, avoiding double counting.
Mount, rack and output frame reactions remain part of the mechanical boundary.

`Chassis.Interfaces.DynamicBase` defines the shared VehicleInterfaces boundary and
experiment measurements without prescribing mechanical coordinates. The public
rotor-effects setting is unchanged. Its internal assembly binding is now named
`axleRotorEffects`. The AGENTS.md change documents this contract only.

The C headers under `BobLib/Resources/Include` ship with the Modelica source.
Geometry contexts own a copy of their initialization calibration. Exact caches use
all geometry and state inputs, with thread-local storage. Changing calibration
requires a new initialized context. This does not promise runtime FMI tuning.
Pose and time derivatives are analytical. The coordinate derivative of acceleration
bias used in solver Jacobians uses a centered numerical difference.
The tire basis normalization is expanded into scalar equations using the same
threshold and regularization as the MSL operation.

## Reproduction

Use OpenModelica with Modelica 4.1.0 and VehicleInterfaces 2.0.2, a C compiler,
and a Python environment installed from `Tests/requirements-dev.txt`.
Run from the checkout root. Build directories must be new and outside BobLib/.

```sh
omc msl_setup.mos
python -m pytest Tests/test_native_corner_cache.py Tests/test_assembled_moving_bodies.py Tests/test_projected_mechanics.py Tests/test_minimal_coordinate_corner.py Tests/test_moving_coordinate_corner.py
python Tests/build_coordinate_runtime.py /path/to/new-assembled --implementation assembled
python Tests/build_coordinate_runtime.py /path/to/new-independent
python Tests/compare_full_coordinate_vehicles.py /path/to/new-assembled /path/to/new-independent /path/to/comparison.json --reference-executable candidate
```

Each build copies the library and records its source hash, wrapper hash, compiler,
flags and executable hash. The comparison records commands, tolerances and output
errors for hold speed, acceleration, braking, steering and a terminating ramp.
Steering reaction torque and all four tire loads are required comparison outputs.
Timing includes process startup, initialization and CSV output, excluding compilation.
Accuracy tolerances are separate from performance measurements.

## Qualification boundary

The component checks cover geometry derivatives, body projection, mass assembly,
power balance, moving support reactions, calibration changes and concurrent instances.
Full-vehicle comparisons apply only to their recorded calibrations and maneuvers.
They do not establish road-disturbance coverage or real-vehicle validation.
No lower integration rate, physical mode removal or generated-code stepper is
selected by this change. The generated spatial-block projection experiment remains
outside the maintained kernel and this PR's correctness claims.

## Integration comparison on 2026-12-13

Five matched full-vehicle maneuvers passed the existing absolute error limits.
The greatest steering-torque difference was 8.68e-5 N m. Builds used OpenModelica
1.27.0-cmake, MSL 4.1.0, VehicleInterfaces 2.0.2, numeric Jacobians, -O3 and the
default adaptive solver at 1e-8 tolerance. This is a correctness run under desktop
load, not a controlled latency benchmark. No real-time claim follows from it.

| Maneuver | Assembled wall seconds | Independent wall seconds | Result |
|---|---:|---:|---|
| hold_speed | 31.88 | 8.14 | Passed |
| acceleration | 32.66 | 8.59 | Passed |
| braking | 28.43 | 8.24 | Passed |
| steering | 36.12 | 9.08 | Passed |
| standard_ramp | 84.96 | 23.07 | Passed |

Executable SHA-256 identities:

- reference: `f120e0ff01578cbbf07a9d1c014a30162ab5958a9c4e019bfe3323134e4d51c4`
- candidate: `7244276c3f9cbe2c0de5696319768441dc163fe828d39f186d8810c317aff24b`

## Initialization snapshot audit

The optional-coordinate adapter introduces internal frame aliases. Scalar tire
basis expressions also change which orientation derivatives OpenModelica emits.
Five existing initialization snapshots therefore change their variable inventory.
A clean parent-versus-candidate dump compared every shared numeric value before
updating only those five expectations. The largest difference was 1.14e-13.
The complete added/removed inventories, values and CSV hashes are retained in
`Tests/review_results/coordinate_initialization_alias_audit.json`. These changes
are compiler representation changes, not new physical reference states.

All five matched parent-versus-candidate assembled-vehicle maneuvers also passed,
using gbode/esdirk4 at 1e-8 tolerance. The default assembly remains independently
checked in addition to the new coordinate formulation.
