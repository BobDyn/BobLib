# BobLib

Before starting work, pulling or pushing, run `python3 .github/scripts/bobdyn_migrate.py`
from the repository root. Repeat after switching branches. On failure, stop work, preserve
local changes and follow [checkout recovery](.github/checkout.md). Never merge
a superseded branch into a fresh checkout.

Use Modelica Standard Library 4.1.0 and VehicleInterfaces (VI) 2.0.2.
See [Development](development/README.md), [Migration](development/migration.md)
and [Release readiness](development/release-readiness.md) for current scope.

## Library boundaries

- Keep public domain roots aligned with VI adapters and experiment insertion
  points. Put reusable mechanisms in the owning domain and implementation
  helpers in nested packages. Remove unused forwarding layers after migration.
- For public adapters exposing a control bus, extend the BobLib VI-derived
  base with `Utilities.Interfaces.ControlBus`. Reuse VI physical contracts.
  Helpers need only the ports they use. Preserve upstream nonreplaceable
  members and their settings. Adapt ports locally with upstream attribution.
- Define typed buses in domain `Interfaces` packages. Give each signal one
  publisher. Omit unused buses and compile to check typed connections.
  Keep flat chassis mappings in `PartialChassis` and axle signals
  on `Suspension.Interfaces.AxleBus`. Publish signed `longitudinalVelocity`
  and speed magnitude `vehicleSpeed` separately.
- Constrain replaceable slots with `constrainedby` covering every member
  accessed by the parent. Bind shared requirements and calibration there.
  Put implementation-specific tuning on the default selection. Use
  `redeclare replaceable` when downstream replacement must remain possible.
- Share plant wiring in `Experiments.Standards.BaseClasses.PartialVehicle`.
  Maneuver policy and FMI inputs belong in their wrappers. Keep vehicle
  equations in BobLib and artifact selection and packaging in export tools.
  Test configuration combinations in `BobLibTest.Experiments.Standards.Configurations`.

## Chassis and load paths

- Vehicle formulations implement `Chassis.Interfaces.DynamicBase`. The
  geometry, body projection and force laws stay separate. The MultiBody
  adapter inherits `Chassis.BaseClasses.PartialChassisAssembly`.
  Show the protected front axle, body and rear axle in its diagram.
  Constrain `DoubleWishbone.FrameModel` by `Body.FrameBase`. Apply compliance
  modifiers only to the compliant selection.
- `PartialChassis` and `PartialFourPostRig` use `Suspension.Interfaces.AxleBase`.
  Keep axles usable at either end. Wishbone specializations own geometry,
  kinematics and tire initialization. Keep `PartialWheel` and wheel degrees
  of freedom together in `Suspension.Tires.Wheels`.
- Expose raw tire contact frames. Shared contact fixtures, actuators and
  frame mechanics belong in `Utilities.Mechanics.MultiBody`. Put record
  calculations and inertia transformations in `Utilities.Mechanics.Functions`.
- Mounts live in the owning subsystem. Preserve the reaction path between
  chassis attachment and housing or shaft. Select brake placement in the
  experiment. Keep `Brakes` separate from `Chassis`. Use `leftTorque` and
  `rightTorque` for outboard reactions or `leftInboard` and `rightInboard`
  for reactions at `axleFrame`. Distinguish halfshaft and geared differential
  input braking. Count each reaction once. Include carrier motion in dynamic
  power balance and use static reactions on the prescribed four-post rig.
- The inverter supplies voltage and publishes its signed allocation in watts
  on `electricMotorControlBus.availablePower`. The motor owns the current law.
  Preserve the shared return and independent electrical balances. Test both
  adapters individually and coupled.

## Parameters and packages

- Mirror domains in `Records.VehicleRecord`. Aggregate complete vehicles in
  `Records.VehicleDefn`. Name records by owner (`pChassis`, `pAxle`, `pTire`)
  and pass child records down. Separate calibration, architecture, connector
  switches and experiment settings. Preserve positional record field order
  and declaration order required by inherited consumers.
- Describe every parameter, including derived values and fixtures. Include
  frames, table columns, units and switch effects. Verify changes with
  `Tests/test_parameter_documentation.py`. Use `choices(checkBox = true)`
  on editable Booleans. Preserve defaults, Dialog and Evaluate annotations.
- Group direct imports near the header. Use `Modelica.Units.SI` as `SI`.
  Isolate necessary aliases under `// Import aliases` and document their
  exceptions in the import test.
- Root `package.order` starts with UsersGuide and Experiments, followed by
  alphabetical domains, Records, Utilities and Icons. Within packages order
  guides, Interfaces, functional groups, BaseClasses, partials, concrete
  classes and Internal. Match model and record progressions.

## Diagrams and icons

- Use native MSL role icons and VI domain graphics with attribution. Preserve
  the shared `bobdyn.png` byte for byte. Only packages get a black unfilled border. Internal
  packages extend `Modelica.Icons.InternalPackage` directly. Keep model labels
  to `%name` except the contact actuator's `Fx, Fy` axes.
- Align bounds to the major grid. Place `world` at bottom left at 20 by 20.
  Center external ports on the boundary. Preserve symbol and bus proportions
  with square bus extents in both Placement and iconTransformation.
  Update affected callers.
- Give each component a placement and each wire an orthogonal route. Merge
  routes to the same connector in open space. Keep distinct bus fields apart.
  Avoid overlaps with symbols, labels and inherited routes.
- Use conditional Placement and Line visibility for inactive components and
  wiring. Leave disabled mechanical connectors translucent. Respect protected
  VI flags. Physical pedal assemblies own pedal wiring.
- Inspect rendered OMEdit variants, inherited diagrams and fixtures alongside
  graphical instantiation and `checkModel`.

## Verification

Mirror classes in `Tests/BobLibTest` as `Test<ClassName>` and register them in
`Tests/model_coverage.json`. Use structural checks for partials and icons.
Classify concrete tests as component or integration. Review initialization
changes before refreshing baselines.

Run `make lint modelica-lint modelica-coverage test-python`. Update references
in the same PR as renamed paths and targets. For model changes run the
affected fixtures with `make modelica-components`. Use `make modelica-profile`
with a fresh `PROFILE_DIR` for fixture timings. These totals include shared
work. Cancel superseded CI by PR or branch and preserve release runs.
