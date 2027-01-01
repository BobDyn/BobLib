"""Guard the OMC 1.27.1 runtime source edits: the nonlinear initial-guess
correction, the linear solver's factor reuse, CVODE's Jacobian age, the
input derivatives inside CVODE and the equations of the event check."""
import re
from pathlib import Path

import pytest

import modelica_fmu_export

runtime = modelica_fmu_export.fmu_runtime

HOMOTOPY = "simulation/solver/nonlinearSolverHomotopy.c"
EARLY_SUCCESS = (
    "        success = NLS_SOLVED;\n"
    "        /* take the solution */\n"
    "        vecCopy(homotopyData->n, homotopyData->x, nlsData->nlsx);\n"
    "        /* reset continous flag */"
)


def original_sources(root: Path) -> None:
    for edit in runtime.source_edits(root):
        path = root / edit.path
        path.parent.mkdir(parents=True, exist_ok=True)
        text = path.read_text() if path.exists() else ""
        if edit.old not in text:
            path.write_text(text + edit.old)


def apply(root: Path) -> None:
    runtime.apply_edits(root, runtime.source_edits(root))


def test_accepted_initial_guess_is_returned(tmp_path: Path) -> None:
    original_sources(tmp_path)
    path = tmp_path / HOMOTOPY
    path.write_text(EARLY_SUCCESS)
    apply(tmp_path)
    assert path.read_text() == EARLY_SUCCESS.replace("homotopyData->x,", "homotopyData->x0,")


def test_models_without_nonlinear_solver_still_export(tmp_path: Path) -> None:
    original_sources(tmp_path)
    apply(tmp_path)
    assert not (tmp_path / HOMOTOPY).exists()


def test_unknown_nonlinear_runtime_is_rejected(tmp_path: Path) -> None:
    original_sources(tmp_path)
    (tmp_path / HOMOTOPY).write_text("changed upstream runtime")
    with pytest.raises(RuntimeError, match="no longer matches"):
        apply(tmp_path)


def _original_linear_solver(root: Path) -> None:
    for edit in runtime.linear_solver_edits():
        path = root / edit.path
        path.parent.mkdir(parents=True, exist_ok=True)
        with path.open("a") as stream:
            stream.write(edit.old)


def test_linear_solver_reuses_factors(tmp_path: Path) -> None:
    original_sources(tmp_path)
    _original_linear_solver(tmp_path)
    apply(tmp_path)
    solver = (tmp_path / runtime.LAPACK).read_text()
    assert "static int boblibRefineLapack(" in solver
    assert f"k < {runtime.LINEAR_REFINE_PASSES};" in solver
    assert f"step <= {runtime.LINEAR_REFINE_TOLERANCE!r} * size" in solver
    assert "boblibRefineLapack(solverData, systemData, &resUserData, sysNumber)" in solver
    assert "double *boblibLast;" in (tmp_path / runtime.LAPACK_H).read_text()


def test_models_without_linear_systems_still_export(tmp_path: Path) -> None:
    original_sources(tmp_path)
    apply(tmp_path)
    assert not (tmp_path / runtime.LAPACK).exists()


def test_unknown_linear_runtime_is_rejected(tmp_path: Path) -> None:
    original_sources(tmp_path)
    _original_linear_solver(tmp_path)
    (tmp_path / runtime.LAPACK).write_text("changed upstream runtime")
    with pytest.raises(RuntimeError, match="no longer matches"):
        apply(tmp_path)


def test_cvode_keeps_its_jacobian(tmp_path: Path) -> None:
    original_sources(tmp_path)
    apply(tmp_path)
    cvode = (tmp_path / "simulation/solver/cvode_solver.c").read_text()
    steps = runtime.CVODE_JACOBIAN_STEPS
    assert steps > 51
    assert f"CVodeSetJacEvalFrequency(cvodeData->cvode_mem, {steps});" in cvode


def test_cvode_applies_input_derivatives(tmp_path: Path) -> None:
    original_sources(tmp_path)
    apply(tmp_path)
    cvode = (tmp_path / "simulation/solver/cvode_solver.c").read_text()
    # Both the right-hand side and the root function set the inputs.
    assert cvode.count(runtime.INPUT_RAMP_HOOK) == 2
    interface = (tmp_path / "fmi-export/fmu2_model_interface.c").read_text()
    assert interface.index("static void boblibStartInputs(") < interface.index(
        "fmi2Status fmi2DoStep("
    )
    assert "  boblibStartInputs(comp, realInputDerivatives, t, communicationStepSize);\n" in interface
    assert "doStep_cleanup:\n#if defined(WITH_SUNDIALS) && NUMBER_OF_REAL_INPUTS > 0\n" in interface
    assert "void (*boblibSetInputs)(void *instance, double time);" in (
        tmp_path / "simulation/solver/cvode_solver.h"
    ).read_text()
    assert "fmi2ValueReference* boblib_input_vr;" in (
        tmp_path / "fmi-export/fmu2_model_interface.h"
    ).read_text()


def variable(index: int, kind: str = "real", time: int = 0) -> str:
    return f"(data->localData[{time}]->{kind}Vars[data->simulationInfo->{kind}VarsIndex[{index}]] /* v{index} */)"


def assign(index: int, *used: int) -> str:
    return f"  {variable(index)} = {' + '.join(variable(u) for u in used) or '1.0'};\n"


# v0 is a state. The event function uses v3, which comes from v0 through v1.
CAR = {1: assign(1, 0), 2: assign(2, 0, 1), 3: assign(3, 1), 4: assign(4, 2, 3)}


def write_model(
    root: Path, equations: dict[int, str], event: str = f"  gout[0] = {variable(3)};\n", more: str = ""
) -> Path:
    """Write the C files of a model the way OpenModelica does."""
    code = "".join(
        f"void Car_eqFunction_{k}(DATA *data, threadData_t *threadData)\n{{\n{body}}}\n\n"
        for k, body in equations.items()
    )
    table = ",\n".join(f"    Car_eqFunction_{k}" for k in equations)
    (root / "Car.c").write_text(code + more)
    path = root / "Car_05evt.c"
    path.write_text(
        "int Car_function_ZeroCrossingsEquations(DATA *data, threadData_t *threadData)\n{\n"
        "  data->simulationInfo->callStatistics.functionZeroCrossingsEquations++;\n\n"
        f"  static void (*const eqFunctions[{len(equations)}])(DATA*, threadData_t*) = {{\n{table}\n  }};\n"
        f"  \n  for (int id = 0; id < {len(equations)}; id++) {{\n    eqFunctions[id](data, threadData);\n  }}\n"
        "  \n  return 0;\n}\n\n"
        "int Car_function_ZeroCrossings(DATA *data, threadData_t *threadData, double *gout)\n{\n"
        f"{event}  return 0;\n}}\n"
    )
    return path


def event_equations(path: Path) -> list[int]:
    text = path.read_text()
    start = text.index("static void boblibNeededEquations(")
    return [int(k) for k in re.findall(r"Car_eqFunction_(\d+)\(", text[start : text.index("\n}\n", start)])]


def test_the_event_check_keeps_only_what_the_events_need(tmp_path: Path) -> None:
    path = write_model(tmp_path, CAR)
    assert runtime.event_check_equations(tmp_path, "Car") == (2, 4)
    assert event_equations(path) == [1, 3]
    assert "used[] = {0, 1, 3, -1};" in path.read_text()
    assert "results[] = {1, 3, -1};" in path.read_text()
    assert "callStatistics.functionZeroCrossingsEquations++;" in path.read_text()


@pytest.mark.parametrize(
    "assignment",
    [
        f"  {variable(3)}={variable(1)};\n",
        f"  {variable(3)}\n    =\n  {variable(1)};\n",
        f"  {variable(3)} /* = */ = {variable(1)};\n",
        f"  {variable(3)} += {variable(1)};\n",
        f"  ({variable(3)}) = {variable(1)};\n",
        f"  tmp1 = {variable(3)} = {variable(1)};\n",
        f"  tmp1 = 1.0; {variable(3)} = {variable(1)};\n",
        f"  if ({variable(1)} == 0.0) {variable(3)} = {variable(1)};\n",
        f"  if (tmp1) {{ {variable(3)} = {variable(1)}; }}\n",
    ],
)
def test_the_event_check_finds_an_assignment_in_any_layout(tmp_path: Path, assignment: str) -> None:
    path = write_model(tmp_path, {**CAR, 3: assignment})
    assert runtime.event_check_equations(tmp_path, "Car") == (2, 4)
    assert event_equations(path) == [1, 3]


def test_a_comparison_is_not_an_assignment(tmp_path: Path) -> None:
    compares = f"  {variable(9)} = {variable(3)} == {variable(0)} || {variable(3)}<={variable(0)};\n"
    path = write_model(tmp_path, {**CAR, 9: compares})
    assert runtime.event_check_equations(tmp_path, "Car") == (2, 5)
    assert event_equations(path) == [1, 3]


SOLVE = "solve_nonlinear_system(data, threadData, 7)"
RESIDUAL = "  nonLinearSystemData[7].residualFunc = residualFunc1;\n"


def write_system(root: Path, old: str = "", new: str = "") -> Path:
    """Write a model in which v1 is the unknown of a nonlinear system.

    Its residual calls equation 2, which needs v5 from equation 5.
    """
    equations = {
        5: assign(5, 0),
        4: assign(4, 0),
        1: f"  retValue = {SOLVE};\n"
        f"  {variable(1)} = data->simulationInfo->nonlinearSystemData[7].nlsx[0];\n",
        3: assign(3, 1),
    }
    more = (
        f"void Car_eqFunction_2(DATA *data, threadData_t *threadData)\n{{\n{assign(2, 5, 1)}}}\n\n"
        "void residualFunc1(RESIDUAL_USERDATA* userData, const double* xloc, double* res, const int* iflag)\n{\n"
        "  DATA *data = userData->data;\n"
        f"  {variable(1)} = xloc[0];\n"
        "  Car_eqFunction_2(data, threadData);\n"
        f"  res[0] = {variable(2)};\n}}\n\n"
        "void Car_initialNonLinearSystem(int nNonLinearSystems, NONLINEAR_SYSTEM_DATA* nonLinearSystemData)\n{\n"
        "  nonLinearSystemData[7].size = 1;\n"
        f"{RESIDUAL}"
        "  nonLinearSystemData[7].strictTearingFunctionCall = NULL;\n"
        "  nonLinearSystemData[7].initializeStaticNLSData = initializeStaticDataNLS1;\n"
        "  nonLinearSystemData[7].eqn_simcode_indices = malloc(1 * sizeof(int));\n"
        "  memcpy(nonLinearSystemData[7].eqn_simcode_indices, tmp_eqn_indices_7, 1 * sizeof(int));\n}\n"
    )
    path = write_model(root, equations, more=more)
    if old:
        code = (root / "Car.c").read_text()
        assert code.count(old) == 1
        (root / "Car.c").write_text(code.replace(old, new))
    return path


@pytest.mark.parametrize(
    "residual",
    [
        RESIDUAL,
        "nonLinearSystemData[7].residualFunc=residualFunc1;",
        "  nonLinearSystemData[7].residualFunc =\n    residualFunc1;\n",
        "  nonLinearSystemData[ 7 ] . residualFunc = /* f */ residualFunc1 ;\n",
        "  nonLinearSystemData[7].residualFunc = &residualFunc1;\n",
    ],
)
def test_the_event_check_follows_a_system_into_its_functions(tmp_path: Path, residual: str) -> None:
    path = write_system(tmp_path, RESIDUAL, residual)
    assert runtime.event_check_equations(tmp_path, "Car") == (3, 4)
    assert event_equations(path) == [5, 1, 3]


@pytest.mark.parametrize(
    ("old", "new", "reason"),
    [
        (RESIDUAL, "  nonLinearSystemData[7].residualFunc = (residual_t) residualFunc1;\n", "sets up a system"),
        (RESIDUAL, "  nonLinearSystemData[7].residualFunc = residuals[1];\n", "sets up a system"),
        (RESIDUAL, "  nonLinearSystemData[k].residualFunc = residualFunc1;\n", "sets up a system"),
        (RESIDUAL, "  nonLinearSystemData->residualFunc = residualFunc1;\n", "sets up a system"),
        (RESIDUAL, "  nonLinearSystemData[7].residualFunc = NULL;\n", "solves an unknown system"),
        (RESIDUAL, "", "solves an unknown system"),
        (RESIDUAL, RESIDUAL.replace("7", "8"), "solves an unknown system"),
        (SOLVE, "solve_nonlinear_system(data, threadData, id)", "solves an unknown system"),
        (SOLVE, "solve_nonlinear_system(data, threadData, 7 + id)", "solves an unknown system"),
        (SOLVE, "solve_nonlinear_system(data, other, 7)", "solves an unknown system"),
        ("  Car_eqFunction_2(data, threadData);\n", "  runtime_residual(userData);\n", "gives the model to"),
    ],
)
def test_a_system_that_is_not_clear_keeps_every_equation(
    tmp_path: Path, capsys: pytest.CaptureFixture[str], old: str, new: str, reason: str
) -> None:
    path = write_system(tmp_path, old, new)
    before = path.read_text()
    assert runtime.event_check_equations(tmp_path, "Car") == (4, 4)
    assert path.read_text() == before
    assert reason in capsys.readouterr().out


@pytest.mark.parametrize(("matrix", "kept"), [("setLinearMatrixA1", 3), ("NULL", 4)])
def test_a_linear_system_needs_its_matrix_and_its_right_hand_side(tmp_path: Path, matrix: str, kept: int) -> None:
    # v1 is the unknown. Its right-hand side needs v5 from equation 5.
    equations = {
        5: assign(5, 0),
        4: assign(4, 0),
        1: f"  solve_linear_system(data, threadData, 2, &aux_x[0]);\n  {variable(1)} = aux_x[0];\n",
        3: assign(3, 1),
    }
    signature = "(DATA* data, threadData_t* threadData, LINEAR_SYSTEM_DATA* linearSystemData)\n{\n"
    more = (
        f"void setLinearMatrixA1{signature}"
        "  linearSystemData->setAElement(0, 0, 1.0, 0, linearSystemData, threadData);\n}\n\n"
        f"void setLinearVectorb1{signature}"
        f"  linearSystemData->setBElement(0, {variable(5)}, linearSystemData, threadData);\n}}\n\n"
        "void Car_initialLinearSystem(int nLinearSystems, LINEAR_SYSTEM_DATA* linearSystemData)\n{\n"
        "  linearSystemData[2].method = 0;   /* No symbolic Jacobian available */\n"
        f"  linearSystemData[2].setA = {matrix};  //setLinearMatrixA1;\n"
        "  linearSystemData[2].setb = setLinearVectorb1;\n}\n"
    )
    path = write_model(tmp_path, equations, more=more)
    assert runtime.event_check_equations(tmp_path, "Car") == (kept, 4)
    if kept == 3:
        assert event_equations(path) == [5, 1, 3]


@pytest.mark.parametrize(
    "output",
    [
        # An array result, a second result and an array that a function fills.
        f"  real_array_create(&tmp1, ((modelica_real*)&({variable(2)})), 1, (_index_t)3);\n"
        "  real_array_copy_data(omc_f(threadData), tmp1);\n",
        f"  {variable(9)} = omc_f(threadData, {variable(0)}, &{variable(3)});\n",
        f"  real_array_create(&tmp1, ((modelica_real*)&({variable(2)})), 1, (_index_t)3);\n"
        "  omc_f(threadData, &tmp1);\n",
    ],
)
def test_the_event_check_finds_every_kind_of_result(tmp_path: Path, output: str) -> None:
    path = write_model(tmp_path, {1: assign(1, 0), 2: output})
    assert runtime.event_check_equations(tmp_path, "Car") == (1, 2)
    assert event_equations(path) == [2]


def test_an_array_that_an_equation_only_reads_is_not_a_result(tmp_path: Path) -> None:
    reads = (
        f"  real_array_create(&tmp1, ((modelica_real*)&({variable(2)})), 1, (_index_t)3);\n"
        f"  {variable(9)} = omc_f(threadData, tmp1);\n"
    )
    path = write_model(tmp_path, {**CAR, 9: reads})
    assert runtime.event_check_equations(tmp_path, "Car") == (2, 5)
    assert event_equations(path) == [1, 3]


@pytest.mark.parametrize(
    ("body", "reason"),
    [
        ("  modelica_real *all = data->localData[0]->realVars;\n", "in an unknown way"),
        ("  modelica_real *all = data->localData[ 0 ] -> realVars;\n", "in an unknown way"),
        ("  SIMULATION_DATA **times = data->localData;\n", "in an unknown way"),
        ("  SIMULATION_INFO *info = data->simulationInfo;\n", "in an unknown way"),
        ("  other->realVars[3] = 1.0;\n", "assigns something unknown"),
        ("  data->simulationInfo->realParameter[3] = 1.0;\n", "assigns something unknown"),
        ("  ++data->simulationInfo->integerVarsPre[3];\n", "assigns something unknown"),
        (f"  runtime_fill(&{variable(3)});\n", "takes the address"),
        (f"  runtime_fill(& ({variable(3)}));\n", "takes the address"),
        ("  delayImpl(data, threadData, 0);\n", "gives the model to delayImpl"),
        ("  solve_linear_system(data, threadData, 5, &aux_x[0]);\n", "solves an unknown system"),
    ],
)
def test_unknown_code_keeps_every_equation(
    tmp_path: Path, capsys: pytest.CaptureFixture[str], body: str, reason: str
) -> None:
    path = write_model(tmp_path, {**CAR, 2: body})
    before = path.read_text()
    assert runtime.event_check_equations(tmp_path, "Car") == (4, 4)
    assert path.read_text() == before
    assert reason in capsys.readouterr().out


@pytest.mark.parametrize(
    ("old", "new"),
    [
        ("  return 0;\n", "  runtime_fill(data, threadData);\n  return 0;\n"),
        ("  static void", "  data->simulationInfo->needToReThrow = 0;\n  static void"),
        ("    eqFunctions[id](data, threadData);\n", "    if (id != 2) eqFunctions[id](data, threadData);\n"),
        ("id < 4", "id < 3"),
        ("id = 0", "id = 1"),
    ],
)
def test_an_event_check_that_does_more_or_less_is_kept(
    tmp_path: Path, capsys: pytest.CaptureFixture[str], old: str, new: str
) -> None:
    path = write_model(tmp_path, CAR)
    changed = path.read_text().replace(old, new, 1)
    assert changed != path.read_text()
    path.write_text(changed)
    assert runtime.event_check_equations(tmp_path, "Car") == (4, 4)
    assert path.read_text() == changed
    assert "the event check has an unknown form" in capsys.readouterr().out


def test_the_layout_of_the_event_check_does_not_matter(tmp_path: Path) -> None:
    path = write_model(tmp_path, CAR)
    path.write_text(path.read_text().replace("for (int id = 0; id < 4; id++) {", "for(int id=0;id<4;id++)\n  {"))
    assert runtime.event_check_equations(tmp_path, "Car") == (2, 4)
    assert event_equations(path) == [1, 3]


def test_unknown_event_check_is_rejected(tmp_path: Path) -> None:
    (tmp_path / "Car_05evt.c").write_text("changed upstream runtime")
    with pytest.raises(RuntimeError, match="no longer matches"):
        runtime.event_check_equations(tmp_path, "Car")
