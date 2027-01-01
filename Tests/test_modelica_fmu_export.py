from __future__ import annotations

import contextlib
import ctypes
import functools
import math
import os
import re
import shutil
import zipfile
from pathlib import Path

import pytest

import modelica_fmu_export as fmu_export

fmpy = pytest.importorskip("fmpy")
np = pytest.importorskip("numpy")
from fmpy.fmi1 import FMICallException  # noqa: E402

# The module fixtures export each FMU once; keep their tests on one xdist worker.
pytestmark = pytest.mark.xdist_group("fmu_export")

DRIVER_INPUTS = ("steeringAngleCommand", "acceleratorPedalCommand", "brakePedalCommand")
# Hold the brake, drive off, steer left and back. Inputs ramp, as a driver would
# move them.
DRIVE_OFF = [
    (0.0, 0.0, 0.0, 0.0),
    (0.5, 0.0, 0.0, 0.3),
    (3.0, 0.0, 0.0, 0.3),
    (3.5, 0.0, 0.3, 0.0),
    (4.5, 0.0, 0.3, 0.0),
    (5.0, 0.5, 0.3, 0.0),
    (5.5, 0.5, 0.3, 0.0),
    (6.0, 0.0, 0.3, 0.0),
]

# x rises at 1/s and resets at 1, so 8.5 s hold exactly 8 resets. A state event
# found only at the end of each 0.3 s communication step makes every reset
# late, and one of them falls past the end.
RESET_PROBE = """model ResetProbe
  Real x(start = 0, fixed = true);
  Integer resets(start = 0, fixed = true);
equation
  der(x) = 1;
  when x >= 1 then
    reinit(x, 0);
    resets = pre(resets) + 1;
  end when;
end ResetProbe;"""

# x = exp(-t), so the error at the end shows the tolerance CVODE used.
# y sets the step size, unless its large nominal value reaches the solver. That
# value depends on a parameter, so it is not known at fmi2Instantiate.
DECAY_PROBE = """model DecayProbe
  parameter Real scale = 1e4;
  Real x(start = 1, fixed = true);
  Real y(start = 0, fixed = true, nominal = max(scale, 1));
equation
  der(x) = -x;
  der(y) = 20 * cos(20 * time) - y;
end DecayProbe;"""


# A torn linear system in a, b and c. Its matrix changes with time and the
# state x at every call, and one coefficient changes sign at 1 s, which the LU
# factors kept from before cannot follow.
LINEAR_PROBE = """model LinearProbe
  Real x(start = 0, fixed = true);
  Real a;
  Real b;
  Real c;
equation
  (2 + sin(time)) * a + b - c = cos(time);
  a - (3 + x) * b + 0.5 * c = 1;
  a + b + (if time < 1 then 4 else -4) * c = time;
  der(x) = 0.1 * a;
end LinearProbe;"""


# x integrates the input u. A crossing of u over 0.5 sets crossed to the time
# of the crossing. With an input derivative, both show whether CVODE saw the
# input move inside the communication step.
RAMP_PROBE = """model RampProbe
  input Real u(start = 0);
  Real x(start = 0, fixed = true);
  discrete Real crossed(start = -1, fixed = true);
equation
  der(x) = u;
  when u > 0.5 then
    crossed = time;
  end when;
end RampProbe;"""


# f follows a stiff state. A change in x of one solver tolerance moves f by a
# large part of the threshold, so an event check on a state that is only near the
# accepted one sees crossings that do not exist. f is about -cos(time), so it
# passes 0.5 in size 7 times in 10 s, and the events count each rise.
STIFF_PROBE = """model StiffProbe
  Real x(start = 0, fixed = true);
  Real f;
  Integer crossings(start = 0, fixed = true);
equation
  f = -1e4 * (x - sin(time));
  der(x) = f;
  when abs(f) > 0.5 then
    crossings = pre(crossings) + 1;
  end when;
end StiffProbe;"""


# f follows a stiff state and is above level only from about 2 ms to 20 ms. Its
# largest value is just over level, while a change in x of one solver tolerance
# moves f by far more than that. Only a check of the accepted states finds the
# event.
SHORT_EVENT_PROBE = """model ShortEventProbe
  input Real gain(start = 5000);
  input Real level(start = 0.9998);
  Real x(start = 0, fixed = true);
  Real f;
  Integer crossings(start = 0, fixed = true);
equation
  f = gain * (sin(time) - x);
  der(x) = f;
  when f > level then
    crossings = pre(crossings) + 1;
  end when;
end ShortEventProbe;"""


# u is a gain. A Jacobian kept from a large gain is wrong for a small one, and
# CVODE cannot tell. x follows r at the rate u. on resets x between steps.
GAIN_PROBE = """model GainProbe
  input Real u(start = 1);
  input Real r(start = 0);
  input Boolean on(start = false);
  Real x(start = 0, fixed = true);
  Real y(start = 0, fixed = true);
  Integer resets(start = 0, fixed = true);
equation
  der(x) = -u * (x - r);
  der(y) = 1;
  when on then
    reinit(y, 10);
    resets = pre(resets) + 1;
  end when;
end GainProbe;"""


# The reset lands 4e-16 s before the end of a 0.1 s step.
SAW_PROBE = """model SawProbe
  Real x(start = 0, fixed = true);
  Integer resets(start = 0, fixed = true);
equation
  der(x) = 1;
  when sample(0.09999999999999960, 10) then
    reinit(x, 0);
    resets = pre(resets) + 1;
  end when;
end SawProbe;"""


# A C function with an error, like a suspension corner that cannot close. The
# state x reaches its limit inside a step.
LIMIT_PROBE = """model LimitProbe
  function limited
    input Real x;
    output Real y;
    external "C" y = probe_limited(x)
      annotation(Include = "#include <ModelicaUtilities.h>
static double probe_limited(double x) { if (x > 1) ModelicaError(\\"x is over its limit\\"); return x; }");
  end limited;
  input Real u(start = 0);
  Real x(start = 0, fixed = true);
  Real z(start = 0, fixed = true);
equation
  der(x) = u;
  der(z) = limited(x);
end LimitProbe;"""


def _linear_probe_solution(time: float, x: float) -> np.ndarray:
    matrix = np.array(
        [
            [2 + math.sin(time), 1.0, -1.0],
            [1.0, -(3 + x), 0.5],
            [1.0, 1.0, 4.0 if time < 1 else -4.0],
        ]
    )
    return np.linalg.solve(matrix, [math.cos(time), 1.0, time])


def _configured_package_root(config: pytest.Config) -> Path:
    configured = config.getoption("--boblib-package-root")
    if configured:
        package_root = Path(configured)
        if not package_root.is_absolute():
            package_root = Path.cwd() / package_root
        return package_root.resolve()
    return fmu_export.default_package_root().resolve()


def _export(
    config: pytest.Config,
    tmp_path_factory: pytest.TempPathFactory,
    name: str = fmu_export.FMU_NAME,
    model: str = fmu_export.EXPORT_MODEL,
) -> Path:
    if os.name == "nt":
        pytest.skip("The FMU export does not support Windows yet")
    if shutil.which("omc") is None:
        pytest.skip("OpenModelica omc is not installed")
    if shutil.which("cmake") is None:
        pytest.skip("CMake is not installed")

    return fmu_export.export_fmu(
        _configured_package_root(config),
        tmp_path_factory.mktemp("fmu"),
        timeout_s=config.getoption("--boblib-fmu-timeout-s") or fmu_export.DEFAULT_TIMEOUT_S,
        name=name,
        model=model,
    )


@pytest.fixture(scope="module")
def vehicle_fmu(pytestconfig: pytest.Config, tmp_path_factory: pytest.TempPathFactory) -> Path:
    return _export(pytestconfig, tmp_path_factory)


@pytest.fixture(scope="module")
def limit_probe_fmu(
    pytestconfig: pytest.Config,
    tmp_path_factory: pytest.TempPathFactory,
) -> Path:
    return _export(pytestconfig, tmp_path_factory, name="LimitProbe", model=LIMIT_PROBE)


@pytest.fixture(scope="module")
def lite_fmu(pytestconfig: pytest.Config, tmp_path_factory: pytest.TempPathFactory) -> Path:
    name = fmu_export.LITE_FMU_NAME
    return _export(pytestconfig, tmp_path_factory, name=name, model=fmu_export.export_model(name))


@pytest.fixture(scope="module")
def reset_probe_fmu(
    pytestconfig: pytest.Config,
    tmp_path_factory: pytest.TempPathFactory,
) -> Path:
    return _export(pytestconfig, tmp_path_factory, name="ResetProbe", model=RESET_PROBE)


@pytest.fixture(scope="module")
def decay_probe_fmu(
    pytestconfig: pytest.Config,
    tmp_path_factory: pytest.TempPathFactory,
) -> Path:
    return _export(pytestconfig, tmp_path_factory, name="DecayProbe", model=DECAY_PROBE)


@pytest.fixture(scope="module")
def linear_probe_fmu(
    pytestconfig: pytest.Config,
    tmp_path_factory: pytest.TempPathFactory,
) -> Path:
    return _export(pytestconfig, tmp_path_factory, name="LinearProbe", model=LINEAR_PROBE)


@pytest.fixture(scope="module")
def ramp_probe_fmu(
    pytestconfig: pytest.Config,
    tmp_path_factory: pytest.TempPathFactory,
) -> Path:
    return _export(pytestconfig, tmp_path_factory, name="RampProbe", model=RAMP_PROBE)


@pytest.fixture(scope="module")
def restart_probe_fmus(
    pytestconfig: pytest.Config,
    tmp_path_factory: pytest.TempPathFactory,
) -> dict[str, Path]:
    probes = {
        "StiffProbe": STIFF_PROBE,
        "ShortEventProbe": SHORT_EVENT_PROBE,
        "GainProbe": GAIN_PROBE,
        "SawProbe": SAW_PROBE,
    }
    return {
        name: _export(pytestconfig, tmp_path_factory, name=name, model=model)
        for name, model in probes.items()
    }


@functools.cache
def _unpacked(fmu: Path) -> str:
    """One folder for each FMU, so that all its instances share one library and its globals."""
    return fmpy.extract(str(fmu))


class _Probe:
    """An FMU instance that takes held inputs step by step."""

    def __init__(self, fmu: Path, tolerance: float | None) -> None:
        from fmpy import read_model_description
        from fmpy.fmi2 import FMU2Slave

        description = read_model_description(str(fmu))
        self.refs = {v.name: v.valueReference for v in description.modelVariables}
        self.slave = FMU2Slave(
            guid=description.guid,
            unzipDirectory=_unpacked(fmu),
            modelIdentifier=description.coSimulation.modelIdentifier,
            instanceName="probe",
        )
        self.slave.instantiate()
        self.start(tolerance)

    def start(self, tolerance: float | None) -> None:
        self.slave.setupExperiment(tolerance=tolerance, startTime=0.0)
        self.slave.enterInitializationMode()
        self.slave.exitInitializationMode()
        self.time = 0.0

    def __enter__(self) -> _Probe:
        return self

    def __exit__(self, *error: object) -> None:
        self.slave.freeInstance()

    def step(self, end: float, **inputs: float | bool) -> None:
        for name, value in inputs.items():
            if isinstance(value, bool):
                self.slave.setBoolean([self.refs[name]], [value])
            else:
                self.slave.setReal([self.refs[name]], [value])
        self.slave.doStep(
            currentCommunicationPoint=self.time, communicationStepSize=end - self.time
        )
        self.time = end

    def real(self, name: str) -> float:
        return self.slave.getReal([self.refs[name]])[0]

    def integer(self, name: str) -> int:
        return self.slave.getInteger([self.refs[name]])[0]

    def solver_work(self) -> tuple[int, int]:
        """How often the solver evaluated the model, and how often it checked for events."""
        equations, event_checks = ctypes.c_long(), ctypes.c_long()
        self.slave.dll.boblibSolverWork(
            ctypes.c_void_p(self.slave.component),
            ctypes.byref(equations),
            ctypes.byref(event_checks),
        )
        return equations.value, event_checks.value


@pytest.mark.parametrize("tolerance", [1e-4, 1e-6])
def test_a_stiff_model_has_no_events_that_do_not_exist(
    restart_probe_fmus: dict[str, Path], tolerance: float
) -> None:
    with _Probe(restart_probe_fmus["StiffProbe"], tolerance) as probe:
        for k in range(1, 1001):
            probe.step(0.01 * k)
        # abs(cos(t)) rises over 0.5 at the start and once in each half turn.
        assert probe.integer("crossings") == 1 + sum(
            math.pi * n - math.pi / 3 < 10.0 for n in range(1, 5)
        )


@pytest.mark.parametrize("step", [0.02, 0.05])
@pytest.mark.parametrize("tolerance", [1e-4, 1e-5, 1e-6])
def test_a_short_event_inside_a_step_is_found(
    restart_probe_fmus: dict[str, Path], tolerance: float, step: float
) -> None:
    with _Probe(restart_probe_fmus["ShortEventProbe"], tolerance) as probe:
        probe.step(step, gain=5000.0, level=0.9998)
        assert probe.integer("crossings") == 1


@pytest.mark.parametrize("tolerance", [1e-4, 1e-6])
def test_a_gain_that_an_input_switches_keeps_the_accuracy(
    restart_probe_fmus: dict[str, Path], tolerance: float
) -> None:
    with _Probe(restart_probe_fmus["GainProbe"], tolerance) as probe:
        exact = worst = 0.0
        for k in range(1, 401):
            gain = 1.0 if (k // 10) % 2 else 1e4
            target = math.sin(0.7 * k)
            probe.step(0.01 * k, u=gain, r=target)
            exact = target + (exact - target) * math.exp(-0.01 * gain)
            worst = max(worst, abs(probe.real("x") - exact))
    # When CVODE does not start again at each jump, the error is over 100
    # tolerances.
    assert worst < 50 * tolerance, worst


def test_a_boolean_input_can_reset_a_state(restart_probe_fmus: dict[str, Path]) -> None:
    with _Probe(restart_probe_fmus["GainProbe"], 1e-8) as probe:
        probe.step(1.0, on=False)
        probe.step(2.0, on=True)
        assert probe.integer("resets") == 1
        assert math.isclose(probe.real("y"), 11.0, abs_tol=1e-6), probe.real("y")


def test_reading_a_variable_does_not_lose_a_reset(restart_probe_fmus: dict[str, Path]) -> None:
    with _Probe(restart_probe_fmus["GainProbe"], 1e-8) as probe:
        probe.step(1.0, on=False)
        probe.slave.setBoolean([probe.refs["on"]], [True])
        assert math.isclose(probe.real("y"), 10.0, abs_tol=1e-6)
        probe.step(2.0)
        assert math.isclose(probe.real("y"), 11.0, abs_tol=1e-6), probe.real("y")


def test_a_reset_within_rounding_of_a_step_end_is_kept(
    restart_probe_fmus: dict[str, Path],
) -> None:
    with _Probe(restart_probe_fmus["SawProbe"], 1e-8) as probe:
        probe.step(0.1)
        probe.step(0.15)
        assert probe.integer("resets") == 1
        assert math.isclose(probe.real("x"), 0.05, abs_tol=1e-6), probe.real("x")


def test_an_error_in_a_c_function_fails_only_its_own_step(limit_probe_fmu: Path) -> None:
    with _Probe(limit_probe_fmu, 1e-6) as failing, _Probe(limit_probe_fmu, 1e-6) as other:
        for probe in (failing, other):
            probe.step(0.5, u=1.0)
        # The instance that started last is not the one that fails.
        with pytest.raises(FMICallException):
            failing.step(1.5)
        # The states are CVODE's last trial now, so a retry must not pass.
        with pytest.raises(FMICallException):
            failing.step(1.5, u=0.0)
        other.step(0.9)
        assert math.isclose(other.real("x"), 0.9, abs_tol=1e-6)
        failing.slave.reset()
        failing.start(1e-6)
        failing.step(0.9, u=1.0)
        assert math.isclose(failing.real("x"), 0.9, abs_tol=1e-6)


def test_freeing_one_instance_keeps_the_others(limit_probe_fmu: Path) -> None:
    with _Probe(limit_probe_fmu, 1e-6) as kept:
        with _Probe(limit_probe_fmu, 1e-6) as freed:
            for probe in (kept, freed):
                probe.step(0.5, u=1.0)
        kept.step(0.9)
        assert math.isclose(kept.real("x"), 0.9, abs_tol=1e-6)
        kept.slave.reset()
        kept.start(1e-6)
        kept.step(0.5, u=1.0)
        assert math.isclose(kept.real("x"), 0.5, abs_tol=1e-6)


def test_each_instance_keeps_its_own_tolerance(reset_probe_fmu: Path) -> None:
    with _Probe(reset_probe_fmu, 1e-6) as fine, _Probe(reset_probe_fmu, 1e-2) as coarse:
        for probe in (fine, coarse):
            probe.step(1.5)
        # The hysteresis of the event follows the tolerance.
        assert math.isclose(fine.real("x"), 0.5, abs_tol=1e-5), fine.real("x")
        assert not math.isclose(coarse.real("x"), 0.5, abs_tol=1e-3), coarse.real("x")


def test_state_events_are_found_inside_a_step(reset_probe_fmu: Path) -> None:
    result = fmpy.simulate_fmu(
        str(reset_probe_fmu),
        fmi_type="CoSimulation",
        stop_time=8.5,
        output_interval=0.3,
        output=["x", "resets"],
    )

    assert result["resets"][-1] == 8
    assert math.isclose(result["x"][-1], 0.5, abs_tol=1e-4), result["x"][-1]


def test_chattering_guard_fails_the_step(reset_probe_fmu: Path) -> None:
    from fmpy.fmi2 import fmi2Error

    # 125 resets fall in a 125 s step, more than CHATTERING_STATE_EVENTS, so the
    # step fails rather than skip any. In 0.3 s steps all 250 happen.
    assert fmu_export.fmu_runtime.CHATTERING_STATE_EVENTS < 125
    with pytest.raises(FMICallException) as error:
        fmpy.simulate_fmu(
            str(reset_probe_fmu),
            fmi_type="CoSimulation",
            stop_time=250.0,
            output_interval=125.0,
            output=["resets"],
        )
    assert error.value.function == "fmi2DoStep"
    assert error.value.status == fmi2Error

    result = fmpy.simulate_fmu(
        str(reset_probe_fmu),
        fmi_type="CoSimulation",
        stop_time=250.5,
        output_interval=0.3,
        output=["resets"],
    )
    assert result["resets"][-1] == 250


def test_requested_tolerance_reaches_cvode(decay_probe_fmu: Path) -> None:
    errors = {}
    for tolerance in (1e-2, 1e-9):
        result = fmpy.simulate_fmu(
            str(decay_probe_fmu),
            fmi_type="CoSimulation",
            stop_time=5.0,
            output_interval=1.0,
            relative_tolerance=tolerance,
            output=["x"],
        )
        errors[tolerance] = abs(result["x"][-1] - math.exp(-5.0))

    # Before the tolerance edit both runs used the default 1e-6 and erred by 7.8e-7.
    assert errors[1e-9] < 1e-7, errors
    assert errors[1e-2] > 100 * errors[1e-9], errors


def test_the_default_tolerance_uses_the_nominal_values(decay_probe_fmu: Path) -> None:
    results = []
    for tolerance in (None, 1e-6):
        with _Probe(decay_probe_fmu, tolerance) as probe:
            probe.step(5.0)
            results.append(probe.real("y"))
    # 1e-6 is the default, so asking for it must change nothing.
    assert results[0] == results[1]


def test_linear_systems_solve_exactly_with_reused_factors(linear_probe_fmu: Path) -> None:
    # The export reuses LU factors between calls of a torn linear system
    # (LINEAR_REFINE). The unknowns must still solve the current system, also
    # after the jump at 1 s, where reuse must fall back to a fresh solve.
    with zipfile.ZipFile(linear_probe_fmu) as archive:
        systems = archive.read("sources/LinearProbe_03lsy.c").decode()
    # Reuse applies to torn (method 1) systems of two or more unknowns only.
    assert re.search(r"linearSystemData\[\d+\]\.size = [2-9];", systems), systems[:2000]
    assert "linearSystemData[0].method = 1;" in systems
    result = fmpy.simulate_fmu(
        str(linear_probe_fmu),
        fmi_type="CoSimulation",
        stop_time=2.0,
        output_interval=0.01,
        relative_tolerance=1e-8,
        output=["x", "a", "b", "c"],
    )

    worst = 0.0
    for row in result:
        if abs(row["time"] - 1.0) < 1e-9:
            continue  # both sides of the jump are reported at 1 s
        exact = _linear_probe_solution(float(row["time"]), float(row["x"]))
        got = np.array([row["a"], row["b"], row["c"]])
        worst = max(worst, float(np.abs(got - exact).max() / np.abs(exact).max()))
    assert worst < 1e-10, worst
    assert math.isclose(result["time"][-1], 2.0)


# Each torn nonlinear system in the exported C code lists its iteration
# variables in a getIterationVarsNLS function, one "/* name kind */" per line.
_NLS_GETTER = re.compile(r"void getIterationVarsNLS\w*\(.*?\n\}", re.S)
_NLS_VARIABLE = re.compile(r"/\* (\S+) [^*]*\*/")
# Bellcrank and anti-roll bar loops are closed analytically (BobLib #91). A
# numeric solve there can converge on the other assembly and park the car.
_CLOSED_FORM_LOOP = re.compile(r"(?i)bellcrank|stabar")


def _nonlinear_iteration_variables(fmu: Path) -> set[str]:
    names: set[str] = set()
    with zipfile.ZipFile(fmu) as archive:
        for member in archive.namelist():
            if re.fullmatch(r"sources/[^/]*_02nls\.c", member):
                code = archive.read(member).decode()
                for getter in _NLS_GETTER.findall(code):
                    names.update(_NLS_VARIABLE.findall(getter))
    return names


def test_vehicle_fmu_solves_no_bellcrank_or_stabar_loop_numerically(vehicle_fmu: Path) -> None:
    names = _nonlinear_iteration_variables(vehicle_fmu)
    # The tie-rod loops are still torn systems; finding them proves the parse.
    assert names, "No nonlinear systems found; the FMU source layout may have changed"
    loops = sorted(name for name in names if _CLOSED_FORM_LOOP.search(name))
    assert not loops, f"Bellcrank or anti-roll bar loop solved numerically: {loops}"


def _ramp_probe_steps(
    fmu: Path, steps: list[tuple[float, float | None]]
) -> list[tuple[float, float]]:
    """1 s steps of RampProbe, each from u with input derivative du: x and crossed after each.

    With du None, the importer does not call fmi2SetRealInputDerivatives.
    """
    from fmpy import extract, read_model_description
    from fmpy.fmi2 import FMU2Slave

    description = read_model_description(str(fmu))
    refs = {v.name: v.valueReference for v in description.modelVariables}
    slave = FMU2Slave(
        guid=description.guid,
        unzipDirectory=extract(str(fmu)),
        modelIdentifier=description.coSimulation.modelIdentifier,
        instanceName="probe",
    )
    slave.instantiate()
    results = []
    try:
        slave.setupExperiment(tolerance=1e-8, startTime=0.0)
        slave.enterInitializationMode()
        slave.exitInitializationMode()
        for k, (u, du) in enumerate(steps):
            slave.setReal([refs["u"]], [u])
            if du is not None:
                slave.setRealInputDerivatives([refs["u"]], [1], [du])
            slave.doStep(currentCommunicationPoint=float(k), communicationStepSize=1.0)
            x, crossed = slave.getReal([refs["x"], refs["crossed"]])
            results.append((x, crossed))
        slave.terminate()
    finally:
        slave.freeInstance()
    return results


def test_input_derivatives_apply_inside_a_step(ramp_probe_fmu: Path) -> None:
    # u ramps from 0 to 1 over the step. The integral is 0.5 and u crosses 0.5
    # at 0.5 s. Before the INPUT_RAMP edit, CVODE held u at 0 for the whole
    # step: x stayed 0 and the crossing showed at the end of the step, 1 s.
    [(x, crossed)] = _ramp_probe_steps(ramp_probe_fmu, [(0.0, 1.0)])
    assert math.isclose(x, 0.5, abs_tol=1e-6), x
    assert math.isclose(crossed, 0.5, abs_tol=1e-6), crossed


def test_a_ramp_starts_at_the_time_of_its_step(ramp_probe_fmu: Path) -> None:
    # u holds 0 for 1 s, then ramps from 0 to 1 over [1, 2]. A ramp timed from
    # 0 s instead of from the start of its step would cross at 1 s.
    steps = _ramp_probe_steps(ramp_probe_fmu, [(0.0, 0.0), (0.0, 1.0)])
    x, crossed = steps[-1]
    assert math.isclose(x, 0.5, abs_tol=1e-6), x
    assert math.isclose(crossed, 1.5, abs_tol=1e-6), crossed


@pytest.mark.parametrize("hold", [0.0, None], ids=["zero derivative", "no derivative"])
def test_a_ramp_ends_with_its_step(ramp_probe_fmu: Path, hold: float | None) -> None:
    # A step with no derivative after a ramp holds its own input, so x gains 1.
    steps = _ramp_probe_steps(ramp_probe_fmu, [(0.0, 1.0), (1.0, hold)])
    assert [x for x, _ in steps] == [
        pytest.approx(0.5, abs=1e-6),
        pytest.approx(1.5, abs=1e-6),
    ]


def test_inputs_without_derivatives_hold_over_a_step(ramp_probe_fmu: Path) -> None:
    [(x, crossed)] = _ramp_probe_steps(ramp_probe_fmu, [(1.0, 0.0)])
    assert math.isclose(x, 1.0, abs_tol=1e-6), x
    assert crossed == 0.0, crossed


def test_a_reset_forgets_the_input_derivatives(ramp_probe_fmu: Path) -> None:
    with _Probe(ramp_probe_fmu, 1e-6) as probe:
        probe.slave.setRealInputDerivatives([probe.refs["u"]], [1], [1.0])
        probe.step(1.0, u=0.0)
        assert math.isclose(probe.real("x"), 0.5, abs_tol=1e-5)
        probe.slave.reset()
        probe.start(1e-6)
        probe.step(1.0, u=0.0)
        assert math.isclose(probe.real("x"), 0.0, abs_tol=1e-6), probe.real("x")


def test_vehicle_fmu_exposes_driver_inputs(vehicle_fmu: Path) -> None:
    description = fmpy.read_model_description(str(vehicle_fmu))

    assert description.fmiVersion == "2.0"
    assert description.modelExchange is not None
    assert description.coSimulation is not None
    inputs = {
        variable.name
        for variable in description.modelVariables
        if variable.causality == "input"
    }
    assert inputs == set(DRIVER_INPUTS)


def _drive(
    vehicle_fmu: Path,
    rows: list[tuple[float, float, float, float]],
    output: tuple[str, ...] = ("vehicleSpeed", "yawVel"),
) -> np.ndarray:
    signals = np.array(
        rows,
        dtype=[("time", np.float64)] + [(name, np.float64) for name in DRIVER_INPUTS],
    )
    return fmpy.simulate_fmu(
        str(vehicle_fmu),
        fmi_type="CoSimulation",
        stop_time=rows[-1][0],
        output_interval=0.01,
        input=signals,
        output=list(output),
    )


# The compact chassis keeps every link mass, so it must reproduce the assembled
# vehicle, not only resemble it. Each limit is the largest difference allowed at
# any 10 ms sample of the drive.
LITE_LIMITS = {
    "velX": 2e-3,  # m/s
    "velY": 2e-3,  # m/s
    "yawVel": 2e-3,  # rad/s
    "roll": 2e-4,  # rad
    "handwheelTorque": 0.05,  # N m
    "Fz_FL": 5.0,  # N
    "Fz_FR": 5.0,
    "Fz_RL": 5.0,
    "Fz_RR": 5.0,
}


def test_lite_fmu_has_the_standard_interface(vehicle_fmu: Path, lite_fmu: Path) -> None:
    # One host can then load either FMU.
    def interface(path: Path) -> set[tuple[str, str, str | None]]:
        return {
            (variable.name, variable.causality, variable.unit)
            for variable in fmpy.read_model_description(str(path)).modelVariables
            if variable.causality in ("input", "output")
        }

    assert interface(vehicle_fmu) <= interface(lite_fmu)


def test_lite_fmu_reproduces_the_assembled_vehicle(vehicle_fmu: Path, lite_fmu: Path) -> None:
    # Launch, steer, brake to a stop and pull away again.
    rows = [
        *DRIVE_OFF,
        (6.5, 0.0, 0.0, 0.4),
        (9.0, 0.0, 0.0, 0.4),
        (9.5, 0.0, 0.5, 0.0),
        (11.0, 0.0, 0.5, 0.0),
    ]
    assembled = _drive(vehicle_fmu, rows, tuple(LITE_LIMITS))
    lite = _drive(lite_fmu, rows, tuple(LITE_LIMITS))
    assert np.array_equal(assembled["time"], lite["time"])
    worst = {name: float(np.abs(assembled[name] - lite[name]).max()) for name in LITE_LIMITS}
    assert all(worst[name] <= limit for name, limit in LITE_LIMITS.items()), worst


def test_lite_fmu_survives_a_corner_that_cannot_close(
    lite_fmu: Path, capfd: pytest.CaptureFixture[str]
) -> None:
    with _Probe(lite_fmu, 1e-6) as car:
        # The corner's C function fails inside CVODE. A shorter step can pass the
        # point, or the step fails, but the process must go on.
        with contextlib.suppress(FMICallException):
            for k in range(100):
                car.step(0.02 * (k + 1), steeringAngleCommand=-3.0 if (k // 15) % 2 else 3.0)
        ctypes.CDLL(None).fflush(None)
        assert "Corner branch is unreachable" in "".join(capfd.readouterr())
        car.slave.reset()
        car.start(1e-6)
        car.step(0.02, steeringAngleCommand=0.0)
        assert abs(car.real("yawVel")) < 1e-3, car.real("yawVel")


def _slalom(car: _Probe, seconds: float) -> None:
    """Drive off and steer left and right, with held inputs as a controller gives them."""
    for k in range(round(seconds / 0.02)):
        time = 0.02 * k
        car.step(
            0.02 * (k + 1),
            steeringAngleCommand=0.6 * math.sin(4.0 * time),
            acceleratorPedalCommand=0.4 if time < 0.7 * seconds else 0.0,
            brakePedalCommand=0.0 if time < 0.7 * seconds else 0.4,
        )


@pytest.mark.parametrize("fixture", ["vehicle_fmu", "lite_fmu"])
def test_the_event_check_skips_nothing_that_an_event_needs(
    fixture: str, request: pytest.FixtureRequest
) -> None:
    # In this mode the FMU makes the values of all skipped equations invalid, and
    # compares each event check with a check of all equations. A difference in an
    # event function or in a value behind it fails the step.
    with _Probe(request.getfixturevalue(fixture), 1e-6) as car:
        switch = ctypes.c_int.in_dll(car.slave.dll, "boblib_check_events")
        checks = ctypes.c_long.in_dll(car.slave.dll, "boblib_event_checks")
        switch.value, before = 1, checks.value
        try:
            _slalom(car, 2.0)
        finally:
            switch.value = 0
        assert checks.value - before > 1000


# Evaluations of the Lite FMU in 4 s of slalom, with 10% to spare. They count the
# solver's work, so they do not depend on the machine. When a change needs more,
# find out why before you raise them: lhre runs this FMU in real time.
LITE_EQUATIONS = 64_000
LITE_EVENT_CHECKS = 37_000


def test_lite_fmu_stays_within_its_solver_budget(lite_fmu: Path) -> None:
    with _Probe(lite_fmu, 1e-6) as car:
        _slalom(car, 4.0)
        equations, event_checks = car.solver_work()
    assert equations <= LITE_EQUATIONS, (equations, event_checks)
    assert event_checks <= LITE_EVENT_CHECKS, (equations, event_checks)
    # Most of the car has no part in its events.
    with zipfile.ZipFile(lite_fmu) as archive:
        name = fmu_export.LITE_FMU_NAME
        code = archive.read(f"sources/{name}_05evt.c").decode("utf-8")
    kept, every = (
        code[start : code.index("\n}\n", start)].count("_eqFunction_")
        for start in (
            code.index("static void boblibNeededEquations("),
            code.index("static void boblibAllEquations("),
        )
    )
    assert 0 < kept < 0.25 * every, (kept, every)


def test_vehicle_fmu_drives_from_standstill(vehicle_fmu: Path) -> None:
    # Drive off, then brake. Driving off after holding the brake is what failed
    # before the CVODE edits in modelica_fmu_export.
    result = _drive(vehicle_fmu, [*DRIVE_OFF, (6.5, 0.0, 0.0, 0.3), (7.0, 0.0, 0.0, 0.3)])

    time = result["time"]
    speed = result["vehicleSpeed"]
    yaw_rate = result["yawVel"]
    assert math.isclose(time[-1], 7.0)
    assert np.isfinite(speed).all()
    assert np.isfinite(yaw_rate).all()

    held = float(np.abs(speed[time <= 3.0]).max())
    turning = float(yaw_rate[(time >= 5.0) & (time <= 6.0)].max())
    speed_at_brake = float(np.interp(6.0, time, speed))
    assert held < 0.05, held
    assert speed_at_brake > 3.0, speed_at_brake
    assert turning > 0.1, turning
    assert speed[-1] < speed_at_brake - 2.0, (speed_at_brake, speed[-1])


def test_vehicle_fmu_pulls_away_again_after_stopping(vehicle_fmu: Path) -> None:
    # Regression for #32: re-launch after holding the brake must not chatter
    # at an already-established motor-direction threshold.
    # Allow the demonstration tire to settle before measuring the final half-second.
    result = _drive(
        vehicle_fmu,
        [
            *DRIVE_OFF,
            (6.5, 0.0, 0.0, 0.4),
            (12.0, 0.0, 0.0, 0.4),
            (12.5, 0.0, 0.5, 0.0),
            (14.0, 0.0, 0.5, 0.0),
        ],
    )

    time = result["time"]
    speed = result["vehicleSpeed"]
    assert math.isclose(time[-1], 14.0)
    stopped = float(np.abs(speed[(time >= 11.5) & (time <= 12.0)]).max())
    assert stopped < 0.05, stopped
    assert speed[-1] > 1.0, speed[-1]


def test_vehicle_fmu_stops_and_goes_without_a_requested_tolerance(
    vehicle_fmu: Path,
    tmp_path: Path,
) -> None:
    # fmi2SetupExperiment without a tolerance, as many importers call it: drive
    # and brake in turn for about 3 s each, five times. Without the
    # zero-crossing hysteresis edit, the motor direction latch chatters and a
    # step fails, but only with time accumulated as below (measured on
    # aarch64); with time = i * step the drive passed without the edit too.
    from fmpy.fmi2 import FMU2Slave

    description = fmpy.read_model_description(str(vehicle_fmu))
    references = {variable.name: variable.valueReference for variable in description.modelVariables}
    inputs = [references[name] for name in DRIVER_INPUTS]
    fmu = FMU2Slave(
        guid=description.guid,
        unzipDirectory=fmpy.extract(str(vehicle_fmu), unzipdir=str(tmp_path)),
        modelIdentifier=description.coSimulation.modelIdentifier,
        instanceName="stop_and_go",
    )
    fmu.instantiate()
    try:
        fmu.setupExperiment(startTime=0.0)
        fmu.enterInitializationMode()
        fmu.exitInitializationMode()
        step = 0.02
        time = accelerator = brake = 0.0
        speeds = []
        for _ in range(1500):
            driving = int(time / 3.0) % 2 == 0
            # Use moderate pedal and steering inputs for the demonstration tire.
            # Pedals are pressed at most 2 per second and released at once.
            accelerator = min(0.2 if driving else 0.0, accelerator + 2.0 * step)
            brake = min(0.0 if driving else 0.3, brake + 2.0 * step)
            fmu.setReal(inputs, [0.1 * math.sin(time), accelerator, brake])
            fmu.doStep(currentCommunicationPoint=time, communicationStepSize=step)
            time += step
            speeds.append(fmu.getReal([references["vehicleSpeed"]])[0])
    finally:
        fmu.freeInstance()

    speed = np.array(speeds)
    assert np.isfinite(speed).all()
    # Moving at the end of each drive phase, nearly stopped at the end of each
    # braking phase.
    assert (speed[[149, 449, 749, 1049, 1349]] > 5.0).all(), speed[[149, 449, 749, 1049, 1349]]
    assert (speed[[299, 599, 899, 1199, 1499]] < 0.1).all(), speed[[299, 599, 899, 1199, 1499]]
