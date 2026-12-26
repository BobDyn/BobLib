# Development and validation

Commands run from the repository root.

| Topic | Reference |
| --- | --- |
| Vehicle implementations | [Catalog](vehicle-catalog.md) and [fidelity and runtime](fidelity-and-runtime-contract.md) |
| Formulations | [Independent coordinates](independent-coordinate-integration.md) and [drivetrain approximations](drivetrain-approximations.md) |
| Validation | [Test guide](../Tests/README.md) and [inverter cutoff](inverter-cutoff-validation.md) |
| Builds | [Exports](../Tools/README.md) and [native runtime](../Tools/native/README.md) |
| Releases | [Migration](migration.md) and [readiness](release-readiness.md) |

## Development checks

`uv sync --locked` installs the versions in [uv.lock](../uv.lock). Dependency
changes belong in [pyproject.toml](../pyproject.toml) and a matching lockfile
generated with `uv lock`. The [test guide](../Tests/README.md) covers local
runs, Docker, parallel workers and test selection.

[CI](../.github/workflows/ci.yml) selects checks from the changed files and
Modelica dependencies. A pull request can cover only a subset of the models.
The [release workflow](../.github/workflows/release-gate.yml) records the
results of each validation stage. An FMU distribution also needs a check
of the exported vehicle. `make modelica-fmu-export` builds VehicleFMI and
`make modelica-fmu` runs the FMU checks. Both exporters use the
[OpenModelica runtime corrections](../Tools/fmu_runtime.py).

## Vehicle validation

BobSim runs the reference studies. An initial comparison holds the baseline
vehicle fixed, then varies mass, center of gravity, wheelbase, track, tire
radius, aero and powertrain limits in small groups.

Vehicle-specific validation compares measured corner weights and inertias,
suspension kinematics, damper curves, tire data, aero maps and drivetrain
limits before evaluating controller behavior and track telemetry.
