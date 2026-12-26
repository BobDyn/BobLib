---
name: initialization-baseline-refresh
description: Review and refresh Tests/modelica_initialization_baseline.csv after an intentional model change. Use when an initialization baseline test fails, or when a pull request changes that file.
---

# Initialization baseline

Each row stores variable counts, a hash of the names, two sums and a maximum.
The test stops at the first mismatch, so a changed count hides changed values.
Compare the variables with the parent commit before you update a row. Never
refresh a row only to make a failing test pass.

1. Merge the base branch, because CI tests the merged result. List the failing
   fixtures with `make modelica-initialization` or from the OpenModelica Smoke job.
   Sums can cancel, so also compare a passing fixture when its values matter.
2. Check out the parent. `BASE` is the base branch of the pull request.

   ```sh
   git worktree add --detach build/init-parent "$(git merge-base BASE HEAD)"
   make compare-initialization PARENT=build/init-parent \
     MODELS="BobLibTest.Brakes.Internal.BrakeReactionSmoke" > build/init-report.txt
   ```

   Without OpenModelica, use `make docker-test DOCKER_TARGET=compare-initialization`
   with the same variables. If the parent does not match its own row, compare your
   OpenModelica version with CI. If they agree, the row on the base branch is stale
   and needs its own commit first.
3. Group the reported variables by cause and explain each group from the diff.

   | Report | Evidence |
   | --- | --- |
   | Added or removed | The declaration, connection, alias or new parameter that causes it. Pair renamed variables and compare their values |
   | Changed | The expected value of the variable that the change acts on, and a test of that behavior |
   | New nonfinite value, or a fixture that does not use the changed model | None. Treat it as a regression |

4. Repeat the comparison with `WRITE=1`. It replaces only the named rows.
   `modelica_initialization_checks.py --update-baseline` rewrites the whole file
   and, with `--model`, drops every other row. A new fixture needs a behavior test
   and an entry under `initialization_baselines` in `Tests/model_coverage.json`.
5. Run `make modelica-initialization test-python`. In the commit message, name each
   fixture, its shared, changed, added and removed counts and the cause.
6. If the file conflicts with the base branch later, take the version from the base
   branch. Move the parent with `git -C build/init-parent checkout --detach BASE`
   and repeat steps 2 to 4 for each fixture that your branch refreshes.
