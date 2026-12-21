"""Guard the OMC 1.27.1 runtime source edits: the nonlinear initial-guess
correction, the linear solver's factor reuse, CVODE's Jacobian age and the
input derivatives inside CVODE."""
from pathlib import Path

import pytest

import modelica_fmu_export as fmu_export

HOMOTOPY = "simulation/solver/nonlinearSolverHomotopy.c"
EARLY_SUCCESS = (
    "        success = NLS_SOLVED;\n"
    "        /* take the solution */\n"
    "        vecCopy(homotopyData->n, homotopyData->x, nlsData->nlsx);\n"
    "        /* reset continous flag */"
)


def original_sources(root: Path) -> None:
    for edit in fmu_export.source_edits("Probe"):
        path = root / edit.path
        path.parent.mkdir(parents=True, exist_ok=True)
        with path.open("a") as stream:
            stream.write(edit.old)


def test_accepted_initial_guess_is_returned(tmp_path: Path) -> None:
    original_sources(tmp_path)
    path = tmp_path / HOMOTOPY
    path.write_text(EARLY_SUCCESS)
    fmu_export.apply_source_edits(tmp_path, "Probe")
    assert path.read_text() == EARLY_SUCCESS.replace("homotopyData->x,", "homotopyData->x0,")


def test_models_without_nonlinear_solver_still_export(tmp_path: Path) -> None:
    original_sources(tmp_path)
    fmu_export.apply_source_edits(tmp_path, "Probe")
    assert not (tmp_path / HOMOTOPY).exists()


def test_unknown_nonlinear_runtime_is_rejected(tmp_path: Path) -> None:
    original_sources(tmp_path)
    (tmp_path / HOMOTOPY).write_text("changed upstream runtime")
    with pytest.raises(RuntimeError, match="no longer matches"):
        fmu_export.apply_source_edits(tmp_path, "Probe")


def _original_linear_solver(root: Path) -> None:
    for edit in fmu_export.linear_solver_edits():
        path = root / edit.path
        path.parent.mkdir(parents=True, exist_ok=True)
        with path.open("a") as stream:
            stream.write(edit.old)


def test_linear_solver_reuses_factors(tmp_path: Path) -> None:
    original_sources(tmp_path)
    _original_linear_solver(tmp_path)
    fmu_export.apply_source_edits(tmp_path, "Probe")
    solver = (tmp_path / fmu_export.LAPACK).read_text()
    assert "static int boblibRefineLapack(" in solver
    assert f"k < {fmu_export.LINEAR_REFINE_PASSES};" in solver
    assert f"step <= {fmu_export.LINEAR_REFINE_TOLERANCE!r} * size" in solver
    assert "boblibRefineLapack(solverData, systemData, &resUserData, sysNumber)" in solver
    assert "double *boblibLast;" in (tmp_path / fmu_export.LAPACK_H).read_text()


def test_models_without_linear_systems_still_export(tmp_path: Path) -> None:
    original_sources(tmp_path)
    fmu_export.apply_source_edits(tmp_path, "Probe")
    assert not (tmp_path / fmu_export.LAPACK).exists()


def test_unknown_linear_runtime_is_rejected(tmp_path: Path) -> None:
    original_sources(tmp_path)
    _original_linear_solver(tmp_path)
    (tmp_path / fmu_export.LAPACK).write_text("changed upstream runtime")
    with pytest.raises(RuntimeError, match="no longer matches"):
        fmu_export.apply_source_edits(tmp_path, "Probe")


def test_cvode_keeps_its_jacobian(tmp_path: Path) -> None:
    original_sources(tmp_path)
    fmu_export.apply_source_edits(tmp_path, "Probe")
    cvode = (tmp_path / "simulation/solver/cvode_solver.c").read_text()
    steps = fmu_export.CVODE_JACOBIAN_STEPS
    assert steps > 51
    assert f"CVodeSetJacEvalFrequency(cvodeData->cvode_mem, {steps});" in cvode


def test_cvode_applies_input_derivatives(tmp_path: Path) -> None:
    original_sources(tmp_path)
    fmu_export.apply_source_edits(tmp_path, "Probe")
    cvode = (tmp_path / "simulation/solver/cvode_solver.c").read_text()
    # Both the right-hand side and the root function set the inputs.
    assert cvode.count(fmu_export.INPUT_RAMP_HOOK) == 2
    interface = (tmp_path / "fmi-export/fmu2_model_interface.c").read_text()
    assert interface.index("static void boblibStartInputs(") < interface.index(
        "fmi2Status fmi2DoStep("
    )
    assert "  boblibStartInputs(comp, realInputDerivatives, t);\n" in interface
    assert "doStep_cleanup:\n#if defined(WITH_SUNDIALS) && NUMBER_OF_REAL_INPUTS > 0\n" in interface
    assert "void (*boblibSetInputs)(void *instance, double time);" in (
        tmp_path / "simulation/solver/cvode_solver.h"
    ).read_text()
    assert "fmi2ValueReference* boblib_input_vr;" in (
        tmp_path / "fmi-export/fmu2_model_interface.h"
    ).read_text()
