# BobLib

Modelica multibody vehicle models for BobDyn. BobLib provides the physical
components, calibration records, and vehicle and suspension test rigs.
[BobSim](https://github.com/BobDyn/BobSim) provides study orchestration,
configuration, analysis, and reporting.

[Documentation](https://bobdyn.com/boblib) · [Development](docs/development.md) ·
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

## Entry points

| Model | Purpose |
|---|---|
| `BobLib.Experiments.Standards.VehicleSim` | Full-vehicle maneuver simulations |
| `BobLib.Experiments.Standards.VehicleFMI` | Driver-input FMI boundary |
| `BobLib.Experiments.Standards.FourPostSim` | Four-post suspension studies |
| `BobLib.Experiments.Standards.KnCSteerable` / `KnCLocked` | Axle kinematics and compliance |

See [export tools](Tools/README.md) for reusable native binaries, FMUs, and cross-runtime
verification. The ownership and layout for native runtime adapters are documented
in [Tools/native/](Tools/native/README.md).

## Repository map

| Directory | Purpose |
|---|---|
| [BobLib/](BobLib/) | Modelica package and its UsersGuide |
| [Tools/](Tools/README.md) | Export/build entry points and native wrappers |
| [Tests/](Tests/) | BobLibTest fixtures, regression tests, and benchmarks |
| [docs/](docs/README.md) | Development, migration, and release notes |
| [development/](development/) | Compiler reproductions and visual design drafts |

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

No OpenModelica installed? Run the same targets in the CI image with Docker:

```sh
make docker-test                              # make test in the container
make docker-test DOCKER_TARGET=test-additional   # what the CI component job runs
```

The Modelica libraries install into a `boblib-openmodelica` Docker volume on the
first run and are reused after that.

The CI workflow runs on pull requests and on pushes to `main` and version tags.
Feature branches are validated through their pull request; open it as a draft if
you want signal before the branch is ready for review. Running on both events
for the same branch produced two runs per commit writing to the same commit SHA,
which made required status checks resolve unpredictably.

The component contract tests run as four parallel shards,
`OpenModelica Component Contracts (1/4)` to `(4/4)`. Require the single
`OpenModelica Component Contracts` check instead of the shards: it waits for
all of them, always reports, and fails if `Python Checks` or any shard fails or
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
