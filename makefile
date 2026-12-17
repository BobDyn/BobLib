PYTHON ?= python3
PYTEST ?= $(PYTHON) -m pytest
PYTEST_FLAGS ?=
# The OpenModelica suites spend their time in one omc process per case, so they
# run across PYTEST_WORKERS pytest-xdist workers: auto = one per physical core,
# logical = one per CPU thread, a number caps it, 0 runs serially.
# loadgroup keeps modules marked xdist_group on one worker so their module
# fixtures build once.
PYTEST_WORKERS ?= auto
PYTEST_PARALLEL = -n $(PYTEST_WORKERS) --dist loadgroup
PACKAGE_ROOT ?= BobLib
MODELICA_INIT_TIMEOUT_S ?= 600
MODELICA_LINT_PATHS ?= BobLib Tests/BobLibTest
MODELICA_FMU_OUTPUT_DIR ?= build
MODELICA_FMU_TIMEOUT_S ?= 900

PYTHON_TESTS := \
	Tests/test_modelica_linter.py \
	Tests/test_modelica_fmu_source_edits.py \
	Tests/test_fmu_export.py \
	Tests/test_native_artifact.py \
	Tests/test_modelica_fmu_export_timeout.py \
	Tests/test_modelica_test_library.py \
	Tests/test_shard_plan.py \
	Tests/test_docs_check.py

MODELICA_REGRESSION_TESTS := \
	Tests/test_modelica_regression.py \
	Tests/test_boblib_modelica.py

MODELICA_TRANSLATION_TESTS := \
	Tests/test_modelica_translation.py

MODELICA_INITIALIZATION_TESTS := \
	Tests/test_modelica_initialization.py

MODELICA_PHYSICS_TESTS := \
	Tests/test_modelica_physics_validation.py

MODELICA_FMU_TESTS := Tests/test_modelica_fmu_export.py

MODELICA_SMOKE_FLAGS ?= --no-test-fixtures --no-equation-counts

ALL_TESTS := Tests

# Keep the release steps disjoint while including newly added test modules.
ADDITIONAL_TESTS := $(filter-out \
	$(MODELICA_TRANSLATION_TESTS) $(MODELICA_INITIALIZATION_TESTS) \
	$(MODELICA_PHYSICS_TESTS) $(MODELICA_REGRESSION_TESTS) $(MODELICA_FMU_TESTS), \
	$(wildcard Tests/test_*.py))

.PHONY: help clean docker docker-test lint modelica-lint modelica-format test test-python test-pytest test-additional test-modelica modelica-deps modelica-smoke modelica-translation modelica-initialization modelica-physics modelica-regression modelica-fmu modelica-fmu-export ci check

help:
	@printf '%s\n' \
		'BobLib development targets:' \
		'  make lint                 Run Python lint checks' \
		'  make modelica-lint        Check Modelica formatting without rewriting files' \
		'  make modelica-format      Rewrite Modelica formatting in MODELICA_LINT_PATHS' \
		'  make test                 Run the full local pytest gate in parallel' \
		'      PYTEST_WORKERS=4 sets the worker count (default auto, 0 = serial)' \
		'  make docker               Run make test inside the CI OpenModelica image' \
		'      DOCKER_TARGET="lint test-python" runs other targets there instead' \
		'  make docker-test          Same as make docker' \
		'  make test-python          Run pure Python pytest checks only' \
		'  make test-pytest          Run every pytest-collected check in one invocation' \
		'  make test-additional      Run component, contract and Python tests' \
		'  make modelica-deps        Install OpenModelica library dependencies' \
		'  make modelica-smoke       Translate default standards/regression models only' \
		'  make modelica-translation Translate standards and all BobLibTest fixtures via pytest' \
		'  make modelica-initialization Initialize calibrated fixtures and compare baselines' \
		'      MODELICA_INIT_TIMEOUT_S=600 controls the per-model OMC timeout' \
		'  make modelica-coverage    Check every model has a mirrored fixture' \
		'  make modelica-profile     Run mirrored fixtures and collect package timings' \
		'  make modelica-physics     Simulate physical validation baselines with scaled runtime budgets' \
		'  make modelica-regression  Simulate signal-level regressions and smoke-check BobLib/BobLibTest' \
		'  make modelica-fmu         Export and drive the FMUs' \
		'  make modelica-fmu-export  Export VehicleFMI as an FMU' \
		'  make test-modelica        Run all Modelica checks' \
		'  make ci                   Run the full local CI suite' \
		'  make clean                Remove build outputs and Python caches'

lint:
	$(PYTHON) -m ruff check Tests Tools

modelica-lint:
	$(PYTHON) Tests/modelica_linter.py check $(MODELICA_LINT_PATHS)

modelica-format:
	$(PYTHON) Tests/modelica_linter.py format $(MODELICA_LINT_PATHS)

test: test-pytest

test-python:
	$(PYTEST) $(PYTEST_FLAGS) $(PYTHON_TESTS)

modelica-deps:
	omc msl_setup.mos

modelica-smoke: modelica-deps
	$(PYTHON) Tests/modelica_translation_checks.py --package-root $(PACKAGE_ROOT) $(MODELICA_SMOKE_FLAGS)

test-pytest: modelica-deps
	$(PYTEST) $(PYTEST_PARALLEL) $(PYTEST_FLAGS) $(ALL_TESTS) --boblib-package-root $(PACKAGE_ROOT) --boblib-initialization-timeout-s $(MODELICA_INIT_TIMEOUT_S) --boblib-fmu-timeout-s $(MODELICA_FMU_TIMEOUT_S)

test-additional: modelica-deps
	$(PYTEST) $(PYTEST_PARALLEL) $(PYTEST_FLAGS) $(ADDITIONAL_TESTS) --boblib-package-root $(PACKAGE_ROOT) --boblib-initialization-timeout-s $(MODELICA_INIT_TIMEOUT_S)

modelica-translation: modelica-deps
	$(PYTEST) $(PYTEST_FLAGS) $(MODELICA_TRANSLATION_TESTS) --boblib-package-root $(PACKAGE_ROOT)

modelica-initialization: modelica-deps
	$(PYTEST) $(PYTEST_FLAGS) $(MODELICA_INITIALIZATION_TESTS) --boblib-package-root $(PACKAGE_ROOT) --boblib-initialization-timeout-s $(MODELICA_INIT_TIMEOUT_S)

modelica-physics: modelica-deps
	$(PYTEST) $(PYTEST_FLAGS) $(MODELICA_PHYSICS_TESTS) --boblib-package-root $(PACKAGE_ROOT)

modelica-regression: modelica-deps
	$(PYTEST) $(PYTEST_FLAGS) $(MODELICA_REGRESSION_TESTS)

modelica-fmu: modelica-deps
	$(PYTEST) $(PYTEST_FLAGS) $(MODELICA_FMU_TESTS) --boblib-package-root $(PACKAGE_ROOT) --boblib-fmu-timeout-s $(MODELICA_FMU_TIMEOUT_S)

modelica-fmu-export: modelica-deps
	$(PYTHON) Tests/modelica_fmu_export.py --package-root $(PACKAGE_ROOT) --output-dir $(MODELICA_FMU_OUTPUT_DIR) --timeout-s $(MODELICA_FMU_TIMEOUT_S)

test-modelica: modelica-fmu modelica-translation modelica-initialization modelica-physics modelica-regression modelica-components

ci: lint modelica-lint modelica-coverage test

# For machines without OpenModelica or Python: run any target in the image CI
# uses. The container runs as your user, so build/ and the caches belong to you.
# Its HOME is a named volume that keeps the Modelica libraries and the pinned
# Python tools, so only the first run downloads them. Variables set on the make
# command line pass through to the make in the container.
OM_IMAGE ?= openmodelica/openmodelica:v1.27.1-ompython
DOCKER_TARGET ?= test
DOCKER_VOLUME ?= boblib-docker-home
DOCKER_FLAGS ?=
DOCKER_HOME := /home/boblib
DOCKER_USER := $(shell id -u):$(shell id -g)
docker:
	docker run --rm --user 0 -v $(DOCKER_VOLUME):$(DOCKER_HOME) $(OM_IMAGE) sh -c '\
		test "$$(stat -c %u:%g $(DOCKER_HOME))" = "$(DOCKER_USER)" || chown -R $(DOCKER_USER) $(DOCKER_HOME)'
	docker run --rm --init $(DOCKER_FLAGS) --user $(DOCKER_USER) -e HOME=$(DOCKER_HOME) \
		-v $(DOCKER_VOLUME):$(DOCKER_HOME) -v "$(CURDIR)":/work -w /work \
		-e PYTHONDONTWRITEBYTECODE=1 $(OM_IMAGE) sh -c '\
		set -e; export PATH="$$HOME/.local/bin:$$PATH"; \
		stamp="$$HOME/.boblib-python-tools"; \
		want="$(OM_IMAGE) $$(sha256sum Tests/requirements-dev.txt)"; \
		if [ "$$(cat "$$stamp" 2>/dev/null)" != "$$want" ]; then \
			python3 -m pip install -q --user --no-warn-script-location -r Tests/requirements-dev.txt; \
			echo "$$want" > "$$stamp"; \
		fi; \
		make $(DOCKER_TARGET) $(MAKEOVERRIDES)'

docker-test: docker

check: ci

# Remove what the targets and tests write in the checkout. git clean -X deletes
# only ignored files, so tracked files and new unignored work stay. The find
# skips .git and virtual environments.
clean:
	git clean -fdX -- build .pytest_cache .ruff_cache
	find . \( -name .git -o -name '*venv' \) -prune -o \
		-type d -name __pycache__ -prune -exec git clean -fdX -- {} +

# PROFILE_DIR must be new; override it to preserve successive measurements.
PROFILE_DIR ?= /tmp/boblib-profile
.PHONY: modelica-coverage modelica-profile
modelica-coverage:
	$(PYTHON) Tests/modelica_test_library.py

modelica-profile:
	$(PYTHON) Tests/modelica_test_library.py --output $(PROFILE_DIR)

.PHONY: modelica-components
modelica-components: modelica-deps
	$(PYTEST) $(PYTEST_PARALLEL) $(PYTEST_FLAGS) Tests/test_modelica_components.py
