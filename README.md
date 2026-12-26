# BobLib

Modelica multibody vehicle models for BobDyn. BobLib provides the physical
components, calibration records, and vehicle and suspension test rigs.
[BobSim](https://github.com/BobDyn/BobSim) provides study orchestration,
configuration, analysis, and reporting.

[Documentation](https://bobdyn.org/boblib/) · [Development](development/README.md) ·
[Migration guide](development/migration.md) · [Release status](development/release-readiness.md)

## Get started

Install OpenModelica, then install the Modelica dependencies:

```sh
make modelica-deps
```

Open `BobLib/package.mo` in your Modelica environment. Start with
`BobLib.UsersGuide`, the authoritative guide for this package version.
Current checks target Modelica Standard Library **4.1.0**, VehicleInterfaces
**2.0.2**, and OpenModelica **1.27.1** in CI.

## Vehicle model

[PartialVehicle](BobLib/Experiments/Standards/BaseClasses/PartialVehicle.mo)
connects the subsystems. The experiment selects the chassis and driver interface.

| Task | Source |
| --- | --- |
| Change the chassis formulation | [Full MBD](BobLib/Chassis/DoubleWishbone.mo), [Lite (Compact)](BobLib/Chassis/Compact.mo) and [shared interface](BobLib/Chassis/Interfaces/DynamicBase.mo) |
| Edit suspension, tire or wheel mechanics | [Axles](BobLib/Chassis/Suspension/), [MF52](BobLib/Chassis/Suspension/Tires/MF52/) and [wheels](BobLib/Chassis/Suspension/Tires/Wheels/) |
| Follow torque and reaction paths | [Motors](BobLib/ElectricDrives/), [drivelines](BobLib/Drivelines/) and [brakes](BobLib/Brakes/) |
| Change calibration | [Subsystem records](BobLib/Records/VehicleRecord/) and [complete vehicles](BobLib/Records/VehicleDefn/) |
| Select an experiment | [Maneuver](BobLib/Experiments/Standards/VehicleSim.mo), [driver input](BobLib/Experiments/Standards/VehicleFMI.mo), [four-post](BobLib/Experiments/Standards/FourPostSim.mo) and [KnC](BobLib/Experiments/Standards/KnCSteerable.mo) |

## Builds and verification

| Task | Source |
| --- | --- |
| Export a vehicle | [Native executable](Tools/build_native.py), [FMU](Tools/export_fmu.py) and [Lite build options](Tools/lite/README.md) |
| Evaluate equations or operating points | [DAE export](Tools/export_dae_system.py), [runtime adapters](Tools/native/README.md) and [native YMD](Tools/native/native_ymd.py) |
| Check a change | [Modelica fixtures](Tests/BobLibTest/), [test guide](Tests/README.md) and [development guide](development/README.md) |
| Locate a design note or compiler reproduction | [Development files](development/) and [migration notes](development/migration.md) |

Generated binaries and simulation outputs belong under the ignored `build/`
directory or an external output directory. Run `make help` for development
commands and [validation guidance](Tests/README.md) before changing physics.

BobLib is active engineering infrastructure. Results need vehicle-specific
validation. Experimental envelope benchmarks do not establish a production
workflow or measured vehicle fidelity.

Package version **0.2.0**. See [CHANGELOG.md](CHANGELOG.md) for release notes.
Licensed under [GPL-3.0](LICENSE). Dependencies and attribution are recorded in
[THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).
