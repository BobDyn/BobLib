# BobLib

Modelica multibody vehicle models for BobDyn. BobLib provides the physical
components, calibration records, and vehicle and suspension test rigs.
[BobSim](https://github.com/BobDyn/BobSim) provides study orchestration,
configuration, analysis, and reporting.

[Documentation](https://bobdyn.org/boblib/) · [Development](docs/development.md) ·
[Migration guide](docs/migration.md) · [Release status](docs/release-readiness.md)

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

Open [package.mo](BobLib/package.mo) in a Modelica editor.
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
| Check a change | [Modelica fixtures](Tests/BobLibTest/), [Python tests](Tests/) and [development guide](docs/development.md) |
| Locate a design note or compiler reproduction | [Development files](development/) and [migration notes](docs/migration.md) |

Generated binaries and simulation outputs belong under the ignored `build/`
directory or an external output directory. Run `make help` for development
commands and [validation guidance](docs/development.md) before changing physics.

BobLib is active engineering infrastructure. Results need vehicle-specific
validation; experimental envelope benchmarks do not establish a production
workflow or measured vehicle fidelity.

Package version **0.2.0**. See [CHANGELOG.md](CHANGELOG.md) for release notes.
Licensed under [GPL-3.0](LICENSE); dependencies and attribution are recorded in
[THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).

## Local Health Checks

Run the full local gate before trusting a branch:

```sh
make ci
```

`make clean` removes `build/`, `.pytest_cache`, `.ruff_cache` and `__pycache__`
folders. It skips virtual environments.

The OpenModelica suites (`make test`, `make test-additional`,
`make modelica-components`) run in parallel with pytest-xdist, one worker per
physical core by default. Each case compiles in its own temporary directory, so workers do not
share build files. Set `PYTEST_WORKERS=4` to pick the count (`logical` uses every
CPU thread, which is what CI does), or `PYTEST_WORKERS=0` to run serially, for
example when benchmarking runtime budgets. A module whose module-scoped fixture
builds something expensive marks itself `pytest.mark.xdist_group(...)` so one
worker builds it once. CI also splits the component job across four runners with
`--boblib-shard N/4`, planned by recorded test time (below). A file with an
`xdist_group` always stays on one shard, even if it sets `BOBLIB_SHARD_BY_TEST`.

No OpenModelica or Python installed? You need only Docker and make. `make docker-test`
runs targets in the CI image, `openmodelica/openmodelica:v1.27.1-ompython`:

```sh
make docker-test                                   # make test in the container
make docker-test DOCKER_TARGET=test-additional     # what the CI component job runs
make docker-test DOCKER_TARGET=modelica-fmu-export # VehicleFMI FMU in build/
```

The container runs as your user and sees only the checkout. Variables on the
command line, such as `PYTEST_WORKERS=4`, go to the make in the container. The
Modelica libraries and the Python tools install into `build/docker-home` on the
first run, so `make clean` makes the next run download them again. Older
checkouts used a `boblib-openmodelica` volume. Remove it with
`docker volume rm boblib-openmodelica`.

The CI workflow runs on pull requests and on pushes to `main` and version tags.
Feature branches are validated through their pull request; open it as a draft if
you want signal before the branch is ready for review. Running on both events
for the same branch produced two runs per commit writing to the same commit SHA,
which made required status checks resolve unpredictably.

On a pull request, the `Changes` job writes a dependency plan without translating
or compiling Modelica. Changes to a model, record, function or fixture select its
transitive users using the **union of merge-base and checkout dependencies**.
Deleted references still select their old consumers. Package changes select the
package's descendants. Every changed Python test module runs in full, including
translation, physics and regression suites outside the normal component list.
Docs-only changes skip the Modelica jobs. Shared helpers, compiler/library inputs,
unknown files, unavailable history or unsupported Modelica syntax select the full
gate. Pushes, tags and manual runs retain the full gate.

The graph in `Tests/modelica_impact.py` is a conservative source analysis, not a
resolved compiler graph. It follows qualified references, inheritance, imports,
replaceable defaults/constraints, redeclarations and conditional branches. Short
names retain every matching class and package references retain all descendants;
this may select more tests than a compiler-resolved graph. It does not narrow to a
single instantiated architecture. Python tests are filtered only when their model
dependencies are explicitly known: the parametrized component, translation,
initialization and baseline families have adapters in `Tests/impact_selection.py`.
Other tests stay selected unless they declare a complete contract with
`@pytest.mark.modelica_models("BobLib.Some.Model", ...)`. An empty marker declares
no local Modelica dependency. Include all models used by fixtures and generated
sources; an unknown model name retains the test conservatively. Changes to test
helpers always run the full gate. New test families without contracts still run.

Selection happens **before sharding**, so the existing xdist groups stay together.
A valid plan with no selected tests passes; collection errors and test failures
still fail. A plan from different Modelica source content is rejected. Each run
uploads `modelica-impact-plan` (changed files, affected classes and dependency
chains) and per-job selection reports (test IDs and keep/drop reasons).

To inspect a proposed change locally, use the merge base of your branch and its
base branch. The working tree supplies the current sources:

```sh
git diff --name-only --no-renames BASE...HEAD > /tmp/changed.txt
python3 Tests/ci_changes.py --base "$(git merge-base BASE HEAD)" \
  --plan /tmp/impact-plan.json < /tmp/changed.txt
python3 -m pytest --collect-only Tests --boblib-impact-plan /tmp/impact-plan.json \
  --boblib-impact-report /tmp/test-selection.json
```

Dependency selection reduces redundant work; it is not a substitute for the full
release gate or evidence that the physical results are unchanged. Full-run timing
and differential coverage should be checked as new dependency contracts are added.

The full component contract suite runs as four parallel shards,
`OpenModelica Component Contracts (1/4)` to `(4/4)`. Require the single
`OpenModelica Component Contracts` check instead of the shards: it waits for
all of them, always reports, and fails if `Python Checks`, `Changes` or any shard fails or
is cancelled. A skipped matrix job reports only its unexpanded name, so a
ruleset that names the shards would leave a PR that skips them waiting forever.

The component job runs in four shards. `Tests/shard_plan.py` deals the heaviest
test files out first, each to the shard with the least work, from the times in
`Tests/shard_durations.json`, so the shards finish together instead of waiting
on one 40-minute shard. A new test file counts as a median file until the
durations are refreshed. After a big change to the slow tests, download the
`boblib-component-contracts-*` JUnit artifacts from a run and refresh with
`python3 Tests/shard_plan.py path/to/*.xml`, which also prints the new split.

The [vehicle implementation catalog](development/vehicle-catalog.md) describes the
parallel assembled, independent-coordinate and experimental compact models, their
shared interfaces and native/FMU build selections.

### Native steering benchmark

The benchmark runs an existing VehicleSim executable in a fresh process per
maneuver. Each run records the binary and initialization hashes, input overrides,
termination reason, state events, elapsed wall time and signal traces. The
following example compares the default nonlinear solver with the hybrid solver
at 15 m/s. Each output directory must be new.

```sh
vehicle=/path/to/BuildBobLib/VehicleSim
for solver in default hybrid
do
  python Tests/benchmark_response_solvers.py --build-dir "$vehicle" \
    --executable BobLib.Experiments.Standards.VehicleSim --nls "$solver" \
    --cases ramp-15 step-15 sine-15-1 --output "Build/$solver"
done
python Tests/compare_response_solvers.py Build/default Build/hybrid
```

The comparison requires identical binary and initialization hashes, solver
tolerance and execution settings. Only the nonlinear solver may differ.
A state event can shorten the last interval. The comparison uses post-event
values at shared times and reports the end-time difference separately. Ramp samples
are 2.5 ms apart and transient samples are 1 ms apart. The report includes the
absolute numerical tolerances in SI units, including 0.05 N·m for handwheel
torque. A speedup requires matching inputs and termination reasons, end times
within 10 ms and agreement on every monitored signal. Wall time includes startup
and CSV output. Repeated runs with alternating solver order help distinguish
timing variation from a consistent gain.
