# Parallel vehicle implementations

Vehicle physics belongs in BobLib. Build tools select library models, supply
calibration and package artifacts. They do not own suspension components or a
second vehicle assembly.

| Formulation | Chassis | Maneuver entry | Commanded entry |
|---|---|---|---|
| Assembled MultiBody | `Chassis.DoubleWishbone` | `VehicleSim` | `VehicleFMI` |
| Projected corner dynamics | `Chassis.IndependentCoordinates` | `VehicleSimIndependent` | `VehicleFMIIndependent` |
| Coupled compact dynamics | `Chassis.Compact` | `VehicleSimCompact` | `VehicleFMICompact` |

Entry points are in `BobLib.Experiments.Standards`. All reuse the standard electric
vehicle plant and the appropriate maneuver or externally commanded driver
boundary. The original entry points and export default remain assembled.
`VehicleSim` and `VehicleFMI` expose a replaceable `ChassisModel` type. The
parallel entry points select that type while retaining instance configuration.
Redeclaring the chassis instance directly replaces its initialization modifiers
under Modelica semantics, so the catalog variants do not use that pattern.
The new maneuver variants inherit the original rear-inboard brake default.
The commanded variants and exporter retain the original outboard brake default.
Choose brake placement explicitly for matched comparisons.

Each chassis implements `Chassis.Interfaces.DynamicBase`. Existing records,
wheel-bearing reactions, steering reaction torque and controller measurements
remain part of the common contract. A formulation is independent of differential
or brake selection. Changing structural selections requires rebuilding.

## Reusable components

- Assembled direct, bellcrank and stabilizer axles remain under
  `Chassis.Suspension`.
- `Chassis.Suspension.Components.FittedActuation` contains direct, bellcrank and
  stabilizer alternatives with rotational coordinate ports, a shared partial
  force law and fitting functions. Both compact and fitted-axle implementations
  use this package. The duplicated tool-owned implementations are removed.
- `Chassis.Suspension.DoubleWishboneFittedStabar` combines the existing
  independent-coordinate axle with fitted bellcrank/stabilizer actuation. It
  can replace either axle in `IndependentCoordinates`.
- Coupled kinematics and mass assembly remain in `Chassis.Internal.Lite`.
  Moving-corner mechanics remain in `Chassis.Internal.MinimalCoordinates`.
  These implement chassis mechanics rather than selecting a complete vehicle.
- Drivetrain alternatives remain in `Drivelines`. No approximation is selected
  merely by loading the library.

The fitted geometry covers [-0.14, 0.18] rad using 64 quintic intervals and fails
outside that range. Runtime damper files are unsupported by fitted components
and fail explicitly when enabled. Embedded record curves remain supported.
`VehicleFMICompact` starts from its own calibration, as `VehicleFMI` does: at
design suspension height, on tires that carry the car. The maneuver entry uses
`pInitialization` like `VehicleSim`, so its pose must fit the calibration.
These components do not establish support for arbitrary vehicle architectures,
road disturbances or real-time operation.

## Common build interface

Both commands use the same wrapper generator and architecture catalog:

```sh
python Tools/build_native.py --implementation independent --output ../native-independent
python Tools/build_native.py --implementation compact --output ../native-compact
python Tools/export_fmu.py --implementation independent --output ../fmu-independent --jobs 1
python Tools/export_fmu.py --implementation compact --output ../fmu-compact --jobs 1
```

Use `--implementation assembled` for the original implementation. Both commands
accept `--front`, `--rear`, `--differential`, `--front-brakes`, `--rear-brakes`,
`--rotor-effects` and `--rigid-halfshafts`. Artifact names and manifests distinguish
implementations and shaft selections. These native builds have the same external
command boundary as the FMU. For self-driven maneuvers, simulate the corresponding
`VehicleSim` model in OpenModelica.

`Tools/export_compact_fmu.py` forwards to the common exporter for compatibility.
Its artifact names now follow `BobLibVehicle_..._Compact`, instead of `LiteDIL_...`.
`Tools/build_lite.py` remains a specialized offline fitting and validation workflow
for the shipped stabilizer vehicle. It now references the library's fitted axle
and contains no component equations. Frozen historical comparison mechanisms
live in `Tests/fixtures`, outside the production library.

Native and FMI metadata define which calibration values are editable before
initialization. Structural dimensions and architecture choices are not runtime
controls. The ordinary generated OpenModelica solver is used. Experimental
custom steppers and generated-code shared-geometry patches are not selected.

## Verification

```sh
python -m pytest Tests/test_vehicle_catalog.py Tests/test_fmu_export.py Tests/test_build_lite.py Tests/test_fitted_actuation_prototype.py
python Tests/modelica_test_library.py
python Tests/compare_lite_vehicle_ports.py ../catalog-port-comparison --jobs 1
python Tests/check_compact_fmu.py /path/to/vehicle.fmu ../catalog-fmu-check.json
```

Use Modelica 4.1.0 and VehicleInterfaces 2.0.2. Local OpenModelica installations
may require the SUNDIALS CMake paths documented in `Tools/lite/README.md`.
Historical performance results remain evidence for their recorded source and
binary identities. Moving the components into the catalog is not a new timing
qualification.
