# BobLib

BobLib is the low-level Modelica vehicle modeling layer for BobDyn. It contains
the physical vehicle models, records, standard simulation entry points, and
regression fixtures used to develop detailed vehicle dynamics components.

The full workflow layer is BobSim. Use BobSim when you want repeatable study
execution, signal extraction, metrics, plots, reports, envelope maps, and
sensitivity sweeps. Use BobLib when you are developing or inspecting the
underlying Modelica models.

The authoritative documentation for this package version lives inside the
Modelica package at:

`BobLib.UsersGuide`

The UsersGuide is part of the versioned, tested package and should be treated
as the source of truth for current BobLib architecture, usage, extension, and
validation guidance. BobDocs may mirror or expand this material for web
reading, but when version-specific details differ, the in-package UsersGuide
wins.

The web documentation lives at:

https://bobdyn.com/boblib

Organization changes and removed class paths are documented in [MIGRATION.md](MIGRATION.md).
Current validation scope is recorded in [RELEASE_READINESS.md](RELEASE_READINESS.md).

## Release

Current package version: `0.2.0`, dated `2026-08-09`.

Release notes are maintained in `CHANGELOG.md` and in the `BobLib` package
revision annotation. The in-library tutorial lives at
`BobLib.UsersGuide`.

## License and Third-Party Notices

BobLib is licensed under GPL-3.0; see `LICENSE`.

BobLib depends on Modelica Standard Library 4.1.0 and VehicleInterfaces 2.0.2
through the package `uses(...)` annotation. The dependency notices are recorded
in `THIRD_PARTY_NOTICES.md`. If a release bundle vendors either dependency, the
corresponding full dependency license text should be distributed with that
bundle as well.

## Status

BobLib is active engineering infrastructure, not a finished general-purpose
vehicle standard library. It is suitable for Modelica-capable users who can run
OpenModelica checks, manage vehicle records carefully, and validate model
outputs against measured data.

The repository is useful as:

- a reference implementation for detailed FSAE-style vehicle modeling
- a development layer for BobDyn vehicle components
- a regression-tested Modelica package for advanced simulation teams

It is not yet:

- a plug-and-play workflow for a new team to model its car in one afternoon
- a substitute for vehicle-specific validation
- a safety-certified design or controls tool

## Supported Stack

Current checks target:

- Modelica Standard Library 4.1.0
- VehicleInterfaces 2.0.2 for `BobLib`
- OpenModelica via the CI container `openmodelica/openmodelica:v1.27.1-ompython`
- Python with `pytest` and `ruff`, plus `fmpy` for the existing FMU checks

Install Modelica dependencies with:

```sh
make modelica-deps
```

## Primary Entrypoints

- `BobLib.Experiments.Standards.VehicleFMI`: driver-input FMI/DIL/SIL vehicle boundary
- `BobLib.Experiments.Standards.VehicleSim`: full-vehicle maneuver benchmark
- `BobLib.Experiments.Standards.FourPostSim`: four-post benchmark
- `BobLib.Experiments.Standards.KnCSteerable` and `KnCLocked`: single-axle kinematics/compliance rigs

`BobLib` is the forward-looking standalone package. It builds
BobLib physics inside the public subsystem contracts from VehicleInterfaces
while keeping regression tests in the `BobLibTest` Modelica package under
the repository `Tests/` directory.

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

GitHub CI intentionally uses a lighter default gate for pushes and pull
requests: Python lint/tests, Modelica formatting, smoke translation,
initialization baselines, and mirrored fixture simulations/profiles.
Version tags use that same gate and also start the separate `Release Gate`
workflow. The full OpenModelica gate is a release activity: run it locally with
`make test`/`make ci`, or on a runner through that workflow (Actions -> Release
Gate -> Run workflow).

The release workflow separates lint, formatting, coverage, translation,
initialization, physics, signal regressions, and component/contract tests into
named steps and retains their individual test reports. Inspect skipped tests:
a passing default gate alone does not certify an FMU distribution or provide
rendered diagram sign-off. Use [Tools/README.md](Tools/README.md) to build reusable native binaries and FMUs
with editable independent calibration. SS/GGV analysis remains excluded.
The FMU export/test support already merged in #30 is retained: use
`make modelica-fmu-export` to export VehicleFMI and `make modelica-fmu`
to run its checks. See Tests/modelica_fmu_export.py for runtime limitations.

Python tooling versions are pinned in `Tests/requirements-dev.txt` and the ruff
rule selection is pinned in `ruff.toml`, so a new ruff or pytest release cannot
turn CI red without a deliberate bump.

For narrower checks:

```sh
make test-python
make modelica-lint
make modelica-smoke
make test-pytest
make modelica-translation
make modelica-initialization
make modelica-physics
make modelica-regression
make modelica-fmu
```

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

Modelica translation, initialization, and signal regressions are collected as
individual pytest cases. A failing model should appear directly in the pytest
node id, for example `Tests/test_modelica_translation.py::test_modelica_model_translates[BobLib.Experiments.Standards.VehicleSim]`.
Physical validation baselines also run through pytest and compare small
simulation outputs against checked-in signal baselines. Runtime budgets are
checked with a hardware-tolerant scale factor; override it with
`BOBLIB_RUNTIME_SCALE` or `--boblib-runtime-scale` for strict benchmarking.

## Adoption Guidance

For an FSAE or student engineering team, start by treating BobLib as a reference
and BobSim as the workflow entry point. A practical adoption path is:

1. Run the included baseline without modifying records.
2. Replace a small parameter set first: mass, CG, wheelbase, track, tire radius,
   simple aero, and basic powertrain limits.
3. Compare against simple known cases before trusting lap-time, damper,
   powertrain, tire, or aero conclusions.
4. Validate against your measured corner weights, inertias, suspension
   kinematics, damper curves, tire data, aero maps, drivetrain limits,
   controller behavior, and track-test signals.
5. Keep `make ci` passing as you adapt the model.

BobLib can support advanced vehicle dynamics and controls teams, but deep
customization assumes a modeling lead who is comfortable with Modelica package
debugging, OpenModelica diagnostics, and Python regression tooling.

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
