"""Build and screen the native implicit driver against a frozen vehicle DAE.

Research harness with explicit source identity. No FMU or deadline qualification
is implied by a successful integration run.
"""

import argparse
import ctypes as ct
import hashlib
import importlib.util
import json
import re
import subprocess
import time
from pathlib import Path

import lite_dae_outputs
import numpy as np
from lite_dae_calibration import load_overrides, validate_overrides
from lite_dae_clutch import ImplicitClutch
from lite_dae_electrical import predictor_header
from lite_dae_tableau import fifth_order

ROOT = Path(__file__).resolve().parents[1]


def run(
    package,
    output,
    duration=0.25,
    rate=720,
    accelerator=0,
    brake=0.3,
    steering=0.08,
    ramp_start=0.01,
    ramp_duration=0.01,
    residual_tolerance=1e-6,
    order=4,
    predict_algebraics=False,
    event_refinement=0,
    cache_factors=False,
    broyden=False,
    stage_predictor=False,
    native_cpu=False,
    rescale_factors=False,
    startup_rate=0,
    startup_duration=0.02,
    event_predictor=False,
    refine_failures=False,
    momentum_tolerance=None,
    wheel_jacobian=False,
    cross_mode_factors=False,
    paced_host_rate=0,
    buffer_ms=25,
    embedded_tolerance=0,
    consistent_endpoint=True,
    solver="sdirk",
    ida_dense=False,
    ida_freeze_modes=False,
    ida_tolerance=1e-7,
    localize_clutch=False,
    root_time_tolerance=1e-6,
    brake_line_search=False,
    brake_predictor=False,
    brake_transition_rate=0,
    overrides=None,
    dense_jacobian=False,
    localize_shaft=False,
    newton_iterations=25,
    electrical_predictor=False,
    increment_unknowns=False,
    signed_differences=False,
    eliminate_electrical=False,
    fast_jacobian=False,
    color_selected=False,
    audit_selected=False,
    max_factor_age=0,
    eliminate_slip=False,
    initialize_chassis_schur=False,
    ida_reuse_jacobian=False,
    ida_jacobian_reuses=3,
    ida_convergence_coefficient=0.33,
    ida_audit_jacobian=False,
    profile_runtime=False,
    motor_torque_absolute_tolerance=0,
    exponential_motor=False,
    direct_rhs=False,
    cvode_tolerance=1e-7,
    cvode_profile=False,
    cvode_reuse_evaluations=False,
    cvode_fast_sliding_roots=False,
    cvode_root_slice=False,
    cvode_jacobian_frequency=0,
    cvode_restart_step_cap=0,
):
    package, output = Path(package).resolve(), Path(output).resolve()
    if not np.isfinite(motor_torque_absolute_tolerance) or motor_torque_absolute_tolerance < 0:
        raise ValueError("Motor torque absolute tolerance must be finite and nonnegative")
    overrides = validate_overrides(package / "_build/model_init.xml", overrides)
    if paced_host_rate and (paced_host_rate <= 0 or rate % paced_host_rate or buffer_ms < 0):
        raise ValueError(
            "Paced host rate must divide the internal rate and buffer must be nonnegative"
        )
    output.mkdir(parents=True, exist_ok=False)
    spec = importlib.util.spec_from_file_location("dae_runtime", package / "_runtime.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    system = module.System(package, overrides=overrides)
    if exponential_motor and (solver != "sdirk" or order != 5 or not consistent_endpoint):
        raise ValueError(
            "Exponential motor prototype requires fifth-order ESDIRK and consistent endpoints"
        )
    if direct_rhs:
        if not hasattr(system._lib, "bob_direct_rhs_mode"):
            raise ValueError("Direct RHS clutch callback is missing")
        if (
            solver not in ("sdirk", "cvode")
            or not eliminate_electrical
            or not increment_unknowns
            or fast_jacobian
            or wheel_jacobian
            or cross_mode_factors
            or eliminate_slip
            or exponential_motor
            or electrical_predictor
            or momentum_tolerance is not None
        ):
            raise ValueError(
                "Direct RHS prototype requires increment SDIRK with algebraic elimination and no DAE-specific coefficient shortcuts"
            )
    if solver == "cvode" and (
        not direct_rhs
        or not localize_shaft
        or not localize_clutch
        or not np.isfinite(cvode_tolerance)
        or cvode_tolerance <= 0
    ):
        raise ValueError(
            "CVODE requires direct RHS, clutch and shaft roots, and positive finite tolerance"
        )
    if not isinstance(cvode_jacobian_frequency, int) or cvode_jacobian_frequency < 0:
        raise ValueError("CVODE Jacobian frequency must be a nonnegative integer")
    if not np.isfinite(cvode_restart_step_cap) or cvode_restart_step_cap < 0:
        raise ValueError("CVODE restart step cap must be finite and nonnegative")
    if cvode_root_slice and (
        solver != "cvode" or not hasattr(system._lib, "bob_direct_clutch_margin")
    ):
        raise ValueError("CVODE root slice requires the generated clutch-margin callback")
    schur = system.metadata.get("chassis_schur", {})
    if schur.get("requires_disabled_endpoint_consistency") and (
        consistent_endpoint
        or not eliminate_electrical
        or not initialize_chassis_schur
        or solver != "sdirk"
    ):
        raise ValueError(
            "Assembled equilibrium prototype requires SDIRK, electrical elimination, equilibrium initialization and disabled endpoint consistency"
        )
    effective_overrides = {}
    for name, value in overrides.items():
        index = system._lib.bob_find(name.encode(), 1)
        if index < 0:
            raise ValueError(f"Runtime parameter is unavailable: {name}")
        actual = float(system._lib.bob_read(index, 1))
        if actual != value:
            raise ValueError(
                f"Runtime ignored override {name}: requested {value}, received {actual}"
            )
        effective_overrides[name] = actual
    clutch = ImplicitClutch(system, package)
    if eliminate_electrical:
        if not hasattr(system._lib, "bob_res_electrical"):
            raise ValueError("Package lacks the generated electrical elimination callback")
        from scipy.sparse import csc_matrix

        electrical = system.metadata["electrical_predictor"]
        erows = electrical["rows"]
        ordered_ecols = [
            system.nx + list(system.algebraic_names).index(n) for n in electrical["targets"]
        ]
        ecols = set(ordered_ecols)
        pattern = csc_matrix(
            (np.ones(len(system.indices), dtype=bool), system.indices, system.indptr),
            shape=(system.nr, system.nr),
        ).tolil()
        external = set().union(*(set(pattern.rows[row]) for row in erows)) - ecols
        for row in range(system.nr):
            old = set(pattern.rows[row])
            columns = (old - ecols) | external if old & ecols else old
            if row in erows:
                columns = {ordered_ecols[erows.index(row)]}
            pattern.rows[row] = sorted(columns)
            pattern.data[row] = [True] * len(columns)
        pattern = pattern.tocsc()
        graph = (pattern.T @ pattern).tocsr()
        colors = np.zeros(system.nr, dtype=np.int32)
        for col in np.argsort(-np.diff(graph.indptr), kind="stable"):
            used = set(colors[graph.indices[graph.indptr[col] : graph.indptr[col + 1]]])
            color = 1
            while color in used:
                color += 1
            colors[col] = color
        eliminated_pattern = (pattern.indptr, pattern.indices, colors)
    commands = dict(
        acceleratorPedalCommand=accelerator, brakePedalCommand=brake, steeringAngleCommand=steering
    )
    command = np.array([commands[n] for n in system.input_names])

    def inputs(t):
        fraction = (
            np.clip((t - ramp_start) / ramp_duration, 0, 1)
            if ramp_duration
            else float(t >= ramp_start)
        )
        return command * fraction

    chassis_initialization = None
    values = system.solve_consistent(inputs=inputs(0))
    x, dx, z = [values[k].copy() for k in ("x", "xdot", "z")]
    for _ in range(16):
        system.residual(0, x, dx, z, inputs(0))
        old = system.mode_signature()
        reset = system.update_mode(0, x, dx, z, inputs(0))
        if old == system.mode_signature() and np.array_equal(x, reset):
            break
        x = reset
        values = system.solve_consistent(x=x, xdot=dx, z=z, inputs=inputs(0))
        dx, z = values["xdot"], values["z"]
    else:
        raise RuntimeError("Initial mode failed to settle")
    if initialize_chassis_schur:
        if "chassis_schur" not in system.metadata:
            raise ValueError(
                "Chassis equilibrium initialization requires the research mass approximation"
            )
        from lite_chassis_initialization import initialize

        x, dx, z, chassis_initialization = initialize(system, x, dx, z, inputs(0))
    if eliminate_electrical:
        system.indptr, system.indices, system.colors = eliminated_pattern
    if direct_rhs:
        from scipy.sparse import block_diag, csc_matrix, eye

        pattern = block_diag((np.ones((system.nx, system.nx)), eye(system.nz)), format="csc")
        colors = np.concatenate(
            (np.arange(1, system.nx + 1), np.ones(system.nz, dtype=int))
        ).astype(np.int32)
        system.indptr, system.indices, system.colors = pattern.indptr, pattern.indices, colors
    slip_columns = []
    if eliminate_slip:
        if solver != "sdirk" or not increment_unknowns or not eliminate_electrical:
            raise ValueError(
                "Slip elimination requires the increment SDIRK electrical projection path"
            )
        if not (
            hasattr(system._lib, "bob_slip_coefficients")
            or hasattr(system._lib, "bob_res_slip_electrical")
        ):
            raise ValueError("Package lacks the generated relaxation coefficient slice")
        slip = system.metadata["slip_slice"]
        slip_columns = [list(system.state_names).index(n) for n in slip["states"]]
        from scipy.sparse import csc_matrix

        pattern = csc_matrix(
            (np.ones(len(system.indices), dtype=bool), system.indices, system.indptr),
            shape=(system.nr, system.nr),
        ).tolil()
        columns = set(slip_columns)
        external = set().union(*(set(pattern.rows[row]) for row in slip["rows"])) - columns
        for row in range(system.nr):
            old = set(pattern.rows[row])
            support = (old - columns) | external if old & columns else old
            if row in slip["rows"]:
                support = {slip_columns[slip["rows"].index(row)]}
            pattern.rows[row] = sorted(support)
            pattern.data[row] = [True] * len(support)
        pattern = pattern.tocsc()
        graph = (pattern.T @ pattern).tocsr()
        colors = np.zeros(system.nr, dtype=np.int32)
        for col in np.argsort(-np.diff(graph.indptr), kind="stable"):
            used = set(colors[graph.indices[graph.indptr[col] : graph.indptr[col + 1]]])
            color = 1
            while color in used:
                color += 1
            colors[col] = color
        system.indptr, system.indices, system.colors = pattern.indptr, pattern.indices, colors
    definitions = dict(
        NX=system.nx,
        NZ=system.nz,
        NR=system.nr,
        NU=system.nu,
        COLORS=system.nr if dense_jacobian else int(max(system.colors)),
        CLUTCH_STATE=clutch.state,
        CLUTCH_ROW=clutch.rows[0],
        TORQUE_ROW=clutch.rows[1],
    )
    for key, name in zip(
        ("SA", "ACCEL", "TORQUE", "STATIC", "SLIDING"), clutch.names, strict=False
    ):
        definitions[key + "_INDEX"] = system._lib.bob_find(name.encode(), 0)
        if definitions[key + "_INDEX"] < 0:
            raise ValueError(f"Missing native variable {name}")
        if key != "STATIC":
            definitions[key + "_COLUMN"] = system.nx + list(system.algebraic_names).index(name)
    header = "".join(f"#define {k} {v}\n" for k, v in definitions.items())
    if profile_runtime and solver != "sdirk":
        raise ValueError("Phase timing currently supports the SDIRK driver")
    header += f"#define MOTOR_TORQUE_ABSOLUTE_TOLERANCE {motor_torque_absolute_tolerance:.17g}\n"
    header += (
        f"#define MOTOR_TORQUE_STATE {list(system.state_names).index('motor.motor.tau_act')}\n"
    )
    header += f"#define EXPONENTIAL_MOTOR {int(exponential_motor)}\n"
    if exponential_motor:
        info = json.loads((package / "_build/model_info.json").read_text())
        rows = [
            e
            for e in info["equations"]
            if e.get("section") == "residuals"
            and "motor.motor.pMotor.tau_tau" in e.get("uses", [])
            and "der(motor.motor.tau_act)" in e.get("uses", [])
        ]
        if len(rows) != 1:
            raise ValueError("Unrecognized motor torque lag")
        row = int(rows[0]["defines"][0].removeprefix("$DAEres"))
        command_index = system._lib.bob_find(b"motor.tau_cmd", 0)
        tau_index = system._lib.bob_find(b"motor.motor.pMotor.tau_tau", 1)
        if min(command_index, tau_index) < 0:
            raise ValueError("Missing motor lag fields")
        header += f"#define MOTOR_LAG_ROW {row}\n#define MOTOR_COMMAND_INDEX {command_index}\n#define MOTOR_TAU_INDEX {tau_index}\n"
    header += f"#define DIRECT_RHS {int(direct_rhs)}\n"
    header += f"#define DIRECT_NATIVE_OBSERVATIONS {int(direct_rhs and system.metadata.get('direct_rhs', {}).get('observations_synchronized', False))}\n"
    header += f"#define PROFILE_RUNTIME {int(profile_runtime)}\n"
    header += f"#define ELIMINATE_SLIP {int(eliminate_slip)}\n#define PROJECTED_STATE_COUNT {len(slip_columns)}\n"
    header += f"#define PROJECT_CLUTCH {int(clutch.state in slip_columns)}\n"
    header += f"#define REUSE_SLIP_COEFFICIENTS {int(eliminate_slip and hasattr(system._lib, 'bob_res_slip_electrical'))}\n"
    if eliminate_slip:
        for name, values in (("slip_columns", slip_columns), ("slip_rows", slip["rows"])):
            header += (
                "static const int "
                + name
                + "[PROJECTED_STATE_COUNT]={"
                + ",".join(map(str, values))
                + "};\n"
            )

    header += f"#define RESIDUAL_TOLERANCE {residual_tolerance:.17g}\n"
    if newton_iterations < 2 or newton_iterations > 100:
        raise ValueError("Newton iteration bound must be between 2 and 100")
    header += f"#define NEWTON_ITERATIONS {newton_iterations}\n"
    header += f"#define INCREMENT_UNKNOWNS {int(increment_unknowns)}\n"
    header += f"#define SIGNED_DIFFERENCES {int(signed_differences)}\n"
    header += f"#define ELECTRICAL_PREDICTOR {int(electrical_predictor)}\n"
    header += f"#define ELIMINATE_ELECTRICAL {int(eliminate_electrical)}\n"
    native_electrical_predictor = electrical_predictor and hasattr(
        system._lib, "bob_electrical_guess"
    )
    header += f"#define NATIVE_ELECTRICAL_PREDICTOR {int(native_electrical_predictor)}\n"
    if electrical_predictor or eliminate_electrical:
        if not localize_shaft:
            raise ValueError("Electrical endpoint initialization requires shaft event localization")
        if direct_rhs:
            header += f"#define ELECTRICAL_COUNT {system.nz}\n"
            for name in ("electrical_rows", "electrical_columns"):
                header += (
                    "static const int "
                    + name
                    + "[]={"
                    + ",".join(map(str, range(system.nx, system.nr)))
                    + "};\n"
                )
            header += "#define ELECTRICAL_VOLTAGE_COLUMN 0\n"
        else:
            header += predictor_header(system, package)
    header += f"#define PREDICT_ALGEBRAICS {int(predict_algebraics)}\n"
    header += f"#define EVENT_REFINEMENT {event_refinement}\n"
    header += f"#define CACHE_FACTORS {int(cache_factors)}\n"
    header += f"#define BROYDEN {int(broyden)}\n"
    header += f"#define STAGE_PREDICTOR {int(stage_predictor)}\n"
    header += f"#define RESCALE_FACTORS {int(rescale_factors)}\n"
    header += f"#define EVENT_PREDICTOR {int(event_predictor)}\n"
    header += f"#define REFINE_FAILURES {int(refine_failures)}\n"
    if wheel_jacobian and not rescale_factors:
        raise ValueError("Wheel Jacobian updates require raw Jacobian storage")
    header += f"#define WHEEL_JACOBIAN {int(wheel_jacobian)}\n"
    header += f"#define CROSS_MODE_FACTORS {int(cross_mode_factors)}\n"
    header += f"#define CONSISTENT_ENDPOINT {int(consistent_endpoint)}\n"
    header += f"#define LOCALIZE_CLUTCH {int(localize_clutch)}\n"
    if localize_shaft and not localize_clutch:
        raise ValueError("Shaft event localization requires the localized event driver")
    header += f"#define LOCALIZE_SHAFT {int(localize_shaft)}\n"
    if localize_shaft:
        header += f"#define MOTOR_STATE {list(system.state_names).index('motor.rotor.w')}\n"
        for key, name, kind in [
            ("MOTOR_DIRECTION", "motor.motor.shaftDirection", 0),
            ("VCU_DIRECTION", "vcu.vcu.speedDirection", 0),
            ("MOTOR_EPS", "motor.motor.pMotor.w_eps", 1),
            ("VCU_EPS", "vcu.vcu.pVCU.w_eps", 1),
            ("VCU_SPEED_SIGN", "vcu.vcu.pVCU.motorSpeedSign", 1),
        ]:
            index = system._lib.bob_find(name.encode(), kind)
            if index < 0:
                raise ValueError(f"Missing shaft-event field: {name}")
            header += f"#define {key} {index}\n"
    if not np.isfinite(root_time_tolerance) or root_time_tolerance <= 0:
        raise ValueError("Root time tolerance must be positive and finite")
    header += f"#define ROOT_TIME_TOLERANCE {root_time_tolerance:.17g}\n"
    if brake_line_search and not wheel_jacobian:
        raise ValueError("Brake-aware line search requires wheel Jacobian updates")
    header += f"#define BRAKE_LINE_SEARCH {int(brake_line_search)}\n"
    if brake_predictor and not wheel_jacobian:
        raise ValueError("Brake predictor requires wheel Jacobian updates")
    header += f"#define BRAKE_PREDICTOR {int(brake_predictor)}\n"
    if brake_transition_rate and (
        not localize_clutch or not wheel_jacobian or brake_transition_rate < rate
    ):
        raise ValueError(
            "Brake transition stepping requires localized clutch and wheel Jacobians, at a rate above the base rate"
        )
    header += f"#define BRAKE_TRANSITION_RATE {brake_transition_rate:.17g}\n"
    header += f"#define BRAKE_INPUT {list(system.input_names).index('brakePedalCommand')}\n"
    header += f"#define IDA_DENSE {int(ida_dense)}\n"
    if ida_reuse_jacobian and ida_dense:
        raise ValueError("IDA Jacobian reuse requires the generated Jacobian callback")
    if ida_jacobian_reuses < 0:
        raise ValueError("IDA Jacobian reuse limit must be nonnegative")
    header += f"#define IDA_JACOBIAN_REUSES {ida_jacobian_reuses}\n"
    header += f"#define IDA_REUSE_JACOBIAN {int(ida_reuse_jacobian)}\n"
    header += f"#define IDA_FREEZE_MODES {int(ida_freeze_modes)}\n"
    if not np.isfinite(ida_tolerance) or ida_tolerance <= 0:
        raise ValueError("IDA tolerance must be positive and finite")
    if not np.isfinite(ida_convergence_coefficient) or ida_convergence_coefficient <= 0:
        raise ValueError("IDA convergence coefficient must be positive and finite")
    header += f"#define IDA_CONVERGENCE_COEFFICIENT {ida_convergence_coefficient:.17g}\n"
    header += f"#define CVODE_RESTART_STEP_CAP {cvode_restart_step_cap:.17g}\n"
    header += f"#define CVODE_JACOBIAN_FREQUENCY {cvode_jacobian_frequency}\n"
    header += f"#define CVODE_ROOT_SLICE {int(cvode_root_slice)}\n"
    header += f"#define CVODE_FAST_SLIDING_ROOTS {int(cvode_fast_sliding_roots)}\n"
    header += f"#define CVODE_PROFILE {int(cvode_profile)}\n#define CVODE_REUSE_EVALUATIONS {int(cvode_reuse_evaluations)}\n"
    header += f"#define CVODE_TOLERANCE {cvode_tolerance:.17g}\n"
    header += f"#define IDA_TOLERANCE {ida_tolerance:.17g}\n"
    wheel_columns = [
        list(system.state_names).index(f"chassis.tire{i}.wheelModel.hubAxis.w") for i in range(1, 5)
    ]
    header += "static const int wheel_columns[4]={" + ",".join(map(str, wheel_columns)) + "};\n"
    if not np.isfinite(max_factor_age) or max_factor_age < 0:
        raise ValueError("Maximum factor age must be finite and nonnegative")
    header += f"#define LIMIT_FACTOR_AGE {int(max_factor_age > 0)}\n#define MAX_FACTOR_AGE {max_factor_age:.17g}\n"
    header += f"#define FAST_JACOBIAN {int(fast_jacobian)}\n"
    fast_columns = []
    if fast_jacobian:
        if not wheel_jacobian:
            raise ValueError("Fast-block Jacobian refresh requires wheel Jacobian storage")
        fast_names = [
            f"chassis.tire{i}.slipModel.{axis}" for i in range(1, 5) for axis in ("u", "v")
        ]
        fast_names += [
            "motor.rotor.w",
            "motor.motor.tau_act",
            "battery.battery.SOC_state",
            "battery.battery.v_rc",
        ]
        fast_columns = sorted(
            set(wheel_columns + [list(system.state_names).index(n) for n in fast_names])
        )
        generated = "\n".join(p.read_text() for p in (package / "_build").glob("model_16dae*.c"))
        capacity_rows = list(
            map(int, re.findall(r"\$DAEres(\d+) = .*\.capacityValue\(", generated))
        )
        if len(capacity_rows) != 1:
            raise ValueError("Unrecognized continuous differential capacity row")
        for col in range(system.nr):
            if capacity_rows[0] in system.indices[system.indptr[col] : system.indptr[col + 1]]:
                fast_columns.append(col)
        fast_columns = sorted(set(fast_columns))
        header += f"#define FAST_COLUMNS {len(fast_columns)}\n"
        header += "static const int fast_columns[]={" + ",".join(map(str, fast_columns)) + "};\n"
    if color_selected and (not wheel_jacobian or solver != "sdirk"):
        raise ValueError("Selected-column coloring requires the SDIRK wheel Jacobian")
    if audit_selected and not color_selected:
        raise ValueError("Selected-column audit requires coloring")
    header += f"#define COLOR_SELECTED {int(color_selected)}\n#define AUDIT_SELECTED {int(audit_selected)}\n"
    selected_groups = []
    if color_selected:
        selected = sorted(set(wheel_columns + fast_columns))
        support = {
            col: set(range(system.nr))
            if dense_jacobian
            else set(system.indices[system.indptr[col] : system.indptr[col + 1]])
            for col in selected
        }
        for col in sorted(selected, key=lambda col: (-len(support[col]), col)):
            for group in selected_groups:
                if all(not support[col].intersection(support[other]) for other in group):
                    group.append(col)
                    break
            else:
                selected_groups.append([col])
        colors = [-1] * system.nr
        for color, group in enumerate(selected_groups):
            for col in group:
                colors[col] = color
        header += f"#define SELECTED_COLORS {len(selected_groups)}\n"
        header += "static const int selected_color[]={" + ",".join(map(str, colors)) + "};\n"
    if wheel_jacobian:
        index = system._lib.bob_find(b"brakes.pBrakes.wRegularization", 1)
        if index < 0:
            raise ValueError("Missing brake regularization calibration")
        header += f"#define BRAKE_BAND_INDEX {index}\n"
    row_tolerances = np.full(system.nr, residual_tolerance)
    momentum_rows = []
    if momentum_tolerance is not None:
        generated = "\n".join(p.read_text() for p in (package / "_build").glob("model_16dae*.c"))
        momentum_rows = sorted(
            set(map(int, re.findall(r"\$DAEres(\d+) = chassis\.core\.massMatrix\[", generated)))
        )
        if len(momentum_rows) != 12:
            raise ValueError("Expected twelve recognized chassis momentum balances")
        row_tolerances[momentum_rows] = momentum_tolerance
    header += (
        "static const double row_tolerances[NR]={"
        + ",".join(f"{v:.17g}" for v in row_tolerances)
        + "};\n"
    )
    tableau_origin = None
    if order == 5:
        gamma, tableau, tableau_origin = fifth_order()
    elif order == 4:
        gamma = 0.25
        tableau = [
            [gamma, 0, 0, 0, 0],
            [0.5, gamma, 0, 0, 0],
            [17 / 50, -1 / 25, gamma, 0, 0],
            [371 / 1360, -137 / 2720, 15 / 544, gamma, 0],
            [25 / 24, -49 / 48, 125 / 16, -85 / 12, gamma],
        ]
    elif order == 3:
        gamma = 0.435866521508459
        tableau = [
            [gamma, 0, 0],
            [(1 - gamma) / 2, gamma, 0],
            [(-6 * gamma**2 + 16 * gamma - 1) / 4, (6 * gamma**2 - 20 * gamma + 5) / 4, gamma],
        ]
    else:
        raise ValueError("Supported native research orders are 3, 4 and 5")
    header += f"#define STAGES {len(tableau)}\n#define GAMMA {gamma:.17g}\n"
    header += (
        "static const double tableau[STAGES][STAGES]={"
        + ",".join("{" + ",".join(f"{v:.17g}" for v in row) + "}" for row in tableau)
        + "};\n"
    )
    header += (
        "static const double nodes[STAGES]={"
        + ",".join(f"{sum(row):.17g}" for row in tableau)
        + "};\n"
    )
    if embedded_tolerance and (order != 5 or embedded_tolerance < 0):
        raise ValueError(
            "Embedded error control requires the fifth-order method and positive tolerance"
        )
    header += f"#define EMBEDDED_CONTROL {int(bool(embedded_tolerance))}\n"
    header += f"#define EMBEDDED_TOLERANCE {embedded_tolerance:.17g}\n"
    if embedded_tolerance:
        error = np.asarray(tableau[-1]) - np.asarray(tableau_origin["embedded_weights"])
        header += (
            "static const double error_weights[STAGES]={"
            + ",".join(f"{v:.17g}" for v in error)
            + "};\n"
        )
    pattern = (
        (
            np.arange(system.nr + 1) * system.nr,
            np.tile(np.arange(system.nr), system.nr),
            np.arange(1, system.nr + 1),
        )
        if dense_jacobian
        else (system.indptr, system.indices, system.colors)
    )
    for name, array in zip(("column_start", "row_index", "column_color"), pattern, strict=False):
        header += f"static const int {name}[]={{" + ",".join(map(str, array)) + "};\n"
    (output / "stepper_config.h").write_text(header)
    source = (
        ROOT
        / "development/prototypes"
        / dict(ida="lite_dae_ida.c", cvode="lite_direct_cvode.c", sdirk="lite_dae_stepper.c")[
            solver
        ]
    )
    (output / source.name).write_bytes(source.read_bytes())
    if solver == "cvode":
        (output / "lite_clutch.h").write_bytes(source.with_name("lite_clutch.h").read_bytes())
    if exponential_motor:
        (output / "motor_lag_quadrature.h").write_bytes(
            (ROOT / "development/prototypes/motor_lag_quadrature.h").read_bytes()
        )
    (output / Path(__file__).name).write_bytes(Path(__file__).read_bytes())
    (output / "lite_dae_clutch.py").write_bytes(
        Path(__file__).with_name("lite_dae_clutch.py").read_bytes()
    )
    (output / "lite_dae_outputs.py").write_bytes(
        Path(__file__).with_name("lite_dae_outputs.py").read_bytes()
    )
    (output / "lite_dae_tableau.py").write_bytes(
        Path(__file__).with_name("lite_dae_tableau.py").read_bytes()
    )
    (output / "lite_dae_calibration.py").write_bytes(
        Path(__file__).with_name("lite_dae_calibration.py").read_bytes()
    )
    (output / "lite_chassis_initialization.py").write_bytes(
        Path(__file__).with_name("lite_chassis_initialization.py").read_bytes()
    )
    (output / "lite_dae_electrical.py").write_bytes(
        Path(__file__).with_name("lite_dae_electrical.py").read_bytes()
    )
    build = [
        "cc",
        "-std=c11",
        "-O3",
        "-shared",
        "-fPIC",
        "-ffp-contract=off",
        str(output / source.name),
        "-L" + str(package / "_build"),
        "-l:bridge.so",
        "-Wl,-rpath," + str(package / "_build"),
        "-lm",
        "-o",
        str(output / "stepper.so"),
    ]
    if native_cpu:
        build.insert(1, "-march=native")
    if solver in ("ida", "cvode"):
        build.extend(
            [
                "-lsundials_" + solver,
                "-lsundials_nvecserial",
                "-lsundials_sunmatrixdense",
                "-lsundials_sunlinsoldense",
                "-lsundials_core",
            ]
        )
    result = subprocess.run(build, capture_output=True, text=True)
    (output / "build.log").write_text(result.stdout + result.stderr)
    result.check_returncode()
    native = ct.CDLL(str(output / "stepper.so"))
    array = np.ctypeslib.ndpointer(dtype=np.float64, ndim=1, flags="C_CONTIGUOUS")
    native.lite_step.argtypes = [ct.c_double, ct.c_double, array, array, array, array, array]
    native.lite_counters.argtypes = [ct.POINTER(ct.c_long)]
    if native.lite_init():
        raise RuntimeError("Native stepper initialization failed")
    native.lite_prepare.argtypes = [ct.c_double, array, array, array, array]
    start = time.perf_counter()
    if native.lite_prepare(0, x, dx, z, inputs(0)):
        raise RuntimeError("Native solver preparation failed")
    preparation_seconds = time.perf_counter() - start
    observations = lite_dae_outputs.NAMES
    rows, observed, times = [np.r_[0, x, z]], [lite_dae_outputs.read(system)], []
    counts = (ct.c_long * 8)()
    counter_history = [np.zeros(8, dtype=np.int64)]
    failure = None
    failed_step_wall = 0
    profiling = hasattr(system._lib, "bob_profile_size")
    if profiling:
        system._lib.bob_profile_reset()
    start = time.perf_counter()
    paced_ticks = []
    for step in range(round(duration * rate)):
        t, end = step / rate, (step + 1) / rate
        if paced_host_rate and step % (rate // paced_host_rate) == 0:
            remaining = start + t - time.perf_counter()
            if remaining > 0:
                time.sleep(remaining)
            host_start = time.perf_counter()
        boundaries = (
            [t]
            + sorted(
                {v for v in (ramp_start, ramp_start + ramp_duration) if t + 1e-12 < v < end - 1e-12}
            )
            + [end]
        )
        if startup_rate and t < startup_duration:
            refined = [boundaries[0]]
            for left, right in zip(boundaries, boundaries[1:], strict=False):
                count = max(1, int(np.ceil((right - left) * startup_rate - 1e-10)))
                refined.extend(np.linspace(left, right, count + 1)[1:])
            boundaries = refined
        tick = time.perf_counter()
        for left, right in zip(boundaries, boundaries[1:], strict=False):
            status = native.lite_step(left, right - left, x, dx, z, inputs(left), inputs(right))
            if status:
                failure = f"Native status {status} at {left}"
                failed_step_wall = time.perf_counter() - tick
                break
        if failure:
            break
        times.append(time.perf_counter() - tick)
        native.lite_counters(counts)
        counter_history.append(np.array(counts, dtype=np.int64))
        rows.append(np.r_[end, x, z])
        observed.append(lite_dae_outputs.read(system))
        if paced_host_rate and (step + 1) % (rate // paced_host_rate) == 0:
            finished = time.perf_counter()
            paced_ticks.append((end, finished - host_start, max(0, finished - start - end)))
    wall = time.perf_counter() - start
    native.lite_counters(counts)
    native.lite_jacobian_trace.argtypes = [ct.c_void_p]
    trace_count = native.lite_jacobian_trace(None)
    trace = np.zeros((trace_count, 7))
    native.lite_jacobian_trace(trace.ctypes.data)
    np.savez(
        output / "jacobian_trace.npz",
        values=trace,
        names=["time", "interval", "kind", "clutch_mode", "row", "residual", "normalized_residual"],
    )
    np.savez(
        output / "trajectory.npz",
        values=rows,
        names=["time", *system.state_names, *system.algebraic_names],
        observed=observed,
        observation_names=observations,
        step_wall=times,
        step_counters=np.diff(counter_history, axis=0),
        counter_names=[
            "residual_calls",
            "jacobians",
            "corrections",
            "events",
            "rejected_sets",
            "refined_steps",
            "factor_cache_hits",
            "secant_updates",
        ],
    )
    embedded_dominant = None
    if solver == "sdirk":
        native.lite_embedded_dominant.argtypes = [ct.c_void_p]
        dominant = np.zeros((2, system.nx), dtype=np.int64)
        native.lite_embedded_dominant(dominant.ctypes.data)
        embedded_dominant = {
            name: dict(trials=int(dominant[0, i]), over_tolerance=int(dominant[1, i]))
            for i, name in enumerate(system.state_names)
            if dominant[0, i]
        }
        native.lite_event_trace.argtypes = [ct.c_void_p]
        event_count = native.lite_event_trace(None)
        event_values = np.empty((event_count, 10))
        native.lite_event_trace(event_values.ctypes.data)
        np.savez(
            output / "event_trace.npz",
            values=event_values,
            names=[
                "time",
                "interval",
                "normalized_error",
                "event_margin",
                "event_type",
                "motor_speed",
                "motor_direction",
                "vcu_direction",
                "error_state",
                "absolute_state_error",
            ],
        )
    elif hasattr(native, "lite_ida_events"):
        native.lite_ida_events.argtypes = [ct.c_void_p]
        event_values = np.empty((native.lite_ida_events(None), 5))
        native.lite_ida_events(event_values.ctypes.data)
        np.savez(
            output / "ida_events.npz",
            values=event_values,
            names=[
                "time",
                "root_mask",
                "clutch_mode",
                "motor_speed",
                "consistent_initialization_status",
            ],
        )
    report = dict(
        scope=__doc__,
        qualified=False,
        chassis_initialization=chassis_initialization,
        completed=failure is None,
        failure=failure,
        solver=solver,
        overrides=overrides,
        effective_overrides=effective_overrides,
        dense_jacobian=dense_jacobian,
        ida_dense=ida_dense,
        ida_reuse_jacobian=ida_reuse_jacobian,
        ida_jacobian_reuses=ida_jacobian_reuses,
        ida_convergence_coefficient=ida_convergence_coefficient,
        ida_freeze_modes=ida_freeze_modes,
        ida_relative_tolerance=ida_tolerance if solver == "ida" else None,
        states=system.nx,
        algebraics=system.nz,
        rate_hz=rate,
        requested_seconds=duration,
        completed_seconds=len(times) / rate,
        wall_seconds=wall,
        kernel_wall_seconds=sum(times) + failed_step_wall,
        failed_step_wall_seconds=failed_step_wall,
        maximum_step_ms=1000 * max([*times, failed_step_wall]),
        commands=commands,
        ramp_start=ramp_start,
        ramp_duration=ramp_duration,
        order=order,
        clutch_complementarity=True,
        residual_tolerance=residual_tolerance,
        newton_iterations=newton_iterations,
        electrical_predictor=electrical_predictor,
        native_electrical_predictor=native_electrical_predictor,
        eliminate_electrical=eliminate_electrical,
        direct_rhs=direct_rhs,
        cvode_relative_tolerance=cvode_tolerance if solver == "cvode" else None,
        increment_unknowns=increment_unknowns,
        signed_differences=signed_differences,
        predict_algebraics=predict_algebraics,
        event_refinement=event_refinement,
        cache_factors=cache_factors,
        broyden=broyden,
        stage_predictor=stage_predictor,
        native_cpu_optimization=native_cpu,
        rescale_factors=rescale_factors,
        preparation_seconds=preparation_seconds,
        startup_rate_hz=startup_rate,
        startup_duration=startup_duration,
        event_predictor=event_predictor,
        refine_failures=refine_failures,
        momentum_tolerance=momentum_tolerance,
        momentum_rows=momentum_rows,
        wheel_jacobian=wheel_jacobian,
        fast_jacobian=fast_jacobian,
        fast_columns=fast_columns,
        color_selected=color_selected,
        audit_selected=audit_selected,
        selected_groups=selected_groups,
        max_factor_age=max_factor_age,
        eliminate_slip=eliminate_slip,
        cross_mode_factors=cross_mode_factors,
        embedded_tolerance=embedded_tolerance,
        consistent_endpoint=consistent_endpoint,
        localize_clutch=localize_clutch,
        localize_shaft=localize_shaft,
        root_time_tolerance=root_time_tolerance,
        brake_line_search=brake_line_search,
        brake_predictor=brake_predictor,
        brake_transition_rate=brake_transition_rate,
        tableau_origin=tableau_origin,
        package=str(package),
        system_metadata=system.metadata,
        build_command=build,
        exponential_motor=exponential_motor,
        motor_integration="shifted Lawson ESDIRK5" if exponential_motor else "native ESDIRK or IDA",
        embedded_dominant=embedded_dominant,
        motor_torque_absolute_tolerance=motor_torque_absolute_tolerance,
        counters=dict(
            zip(
                (
                    "residual_calls",
                    "jacobians",
                    "corrections",
                    "events",
                    "rejected_sets",
                    "refined_steps",
                    "factor_cache_hits",
                    "secant_updates",
                ),
                counts,
                strict=False,
            )
        ),
        source_hashes={
            p.name: hashlib.sha256(p.read_bytes()).hexdigest()
            for p in output.iterdir()
            if p.suffix in (".c", ".h", ".py", ".so")
        },
    )
    if solver == "sdirk":
        last_projection = np.zeros(4)
        native.lite_projection_failure.argtypes = [array]
        native.lite_projection_failure.restype = ct.c_long
        count = native.lite_projection_failure(last_projection)
        report["electrical_projection_failures"] = dict(count=count, last=last_projection.tolist())
        native.lite_fast_jacobians.restype = ct.c_long
        report["fast_jacobian_updates"] = native.lite_fast_jacobians()
        selected_audit = np.zeros(3)
        native.lite_selected_audit.argtypes = [array]
        native.lite_selected_audit(selected_audit)
        report["selected_jacobian_audit"] = dict(
            zip(
                ("columns", "maximum_scaled_error", "nonfinite"),
                selected_audit.tolist(),
                strict=False,
            )
        )
    if solver == "cvode":
        diagnostics = np.zeros(8)
        native.lite_cvode_diagnostics.argtypes = [array]
        diagnostic_status = native.lite_cvode_diagnostics(diagnostics)
        report["cvode_current_history"] = dict(
            zip(
                (
                    "time",
                    "step_size",
                    "order",
                    "steps",
                    "error_test_failures",
                    "nonlinear_failures",
                    "clutch_mode",
                    "last_rhs_status",
                ),
                diagnostics.tolist(),
                strict=False,
            )
        )
        report["cvode_current_history"]["diagnostic_status"] = diagnostic_status
        report["cvode_jacobian_frequency"] = cvode_jacobian_frequency
        report["cvode_restart_step_cap"] = cvode_restart_step_cap
        profile = np.zeros(12)
        native.lite_cvode_profile.argtypes = [array]
        native.lite_cvode_profile(profile)
        report["cvode_evaluation_profile"] = {
            name: dict(
                seconds=float(profile[i]) if cvode_profile else None,
                calls=int(profile[3 + i]),
                cache_hits=int(profile[6 + i]),
                exact_duplicates=int(profile[9 + i]),
            )
            for i, name in enumerate(("solver_rhs", "root_checks", "endpoint_and_event_checks"))
        }
        report["cvode_reuse_evaluations"] = cvode_reuse_evaluations
        native.lite_cvode_fast_roots.restype = ct.c_long
        native.lite_cvode_root_slice_calls.restype = ct.c_long
        report["cvode_root_slice"] = dict(
            enabled=cvode_root_slice, calls=native.lite_cvode_root_slice_calls()
        )
        report["cvode_fast_sliding_roots"] = dict(
            enabled=cvode_fast_sliding_roots, calls=native.lite_cvode_fast_roots()
        )
    if solver == "ida":
        diagnostics = np.zeros(7)
        weighted_error = np.zeros(system.nr)
        native.lite_ida_diagnostics.argtypes = [array, array]
        status = native.lite_ida_diagnostics(diagnostics, weighted_error)
        names = [*system.state_names, *system.algebraic_names]
        np.savez(
            output / "ida_diagnostics.npz",
            metadata=diagnostics,
            weighted_error=weighted_error,
            names=names,
        )
        report["ida_current_history"] = dict(
            zip(
                [
                    "time",
                    "step_size",
                    "order",
                    "steps",
                    "error_test_failures",
                    "nonlinear_failures",
                    "clutch_mode",
                ],
                diagnostics.tolist(),
                strict=False,
            )
        )
        report["ida_current_history"]["diagnostic_status"] = status
        if ida_audit_jacobian:
            audit = np.zeros(6)
            native.lite_ida_jacobian_audit.argtypes = [array]
            audit_status = native.lite_ida_jacobian_audit(audit)
            report["ida_jacobian_audit"] = dict(
                status=audit_status,
                time=float(audit[0]),
                maximum_scaled_error=float(audit[1]),
                row=int(audit[2]),
                column=int(audit[3]),
                column_name=names[int(audit[3])],
                dense_value=float(audit[4]),
                colored_value=float(audit[5]),
            )
        report["ida_current_history"]["largest_state_errors"] = [
            dict(name=names[i], weighted_error=float(weighted_error[i]))
            for i in np.argsort(np.abs(weighted_error[: system.nx]))[-5:][::-1]
        ]
    if profile_runtime:
        profile = np.zeros(6)
        native.lite_runtime_profile.argtypes = [array]
        native.lite_runtime_profile(profile)
        report["runtime_profile"] = {
            name: dict(seconds=float(profile[i]), calls=int(profile[i + 3]))
            for i, name in enumerate(["residual_evaluation", "factorization", "triangular_solve"])
        }
        report["runtime_profile"]["scope"] = (
            "Instrumented SDIRK phases, with clock overhead. Other work is not attributed."
        )
        if hasattr(system._lib, "bob_electrical_profile"):
            electrical_profile = np.zeros(4)
            system._lib.bob_electrical_profile.argtypes = [array]
            system._lib.bob_electrical_profile(electrical_profile)
            report["electrical_runtime_profile"] = dict(
                root_seconds=float(electrical_profile[0]),
                residual_seconds=float(electrical_profile[1]),
                calls=int(electrical_profile[2]),
                current_trials=int(electrical_profile[3]),
            )
    if hasattr(system._lib, "bob_equation_profile"):
        system._lib.bob_equation_profile.argtypes = [ct.c_void_p]
        n = system._lib.bob_equation_profile(None)
        blocks = np.zeros((n, 3))
        system._lib.bob_equation_profile(blocks.ctypes.data)
        report["sampled_equation_profile"] = dict(
            stride=system.metadata["equation_profile"]["stride"],
            kind=system.metadata["equation_profile"].get("kind", "equation"),
            blocks=[
                dict(index=int(row[0]), sampled_seconds=float(row[1]), sampled_calls=int(row[2]))
                for row in sorted(blocks, key=lambda row: -row[1])
            ],
        )
    if hasattr(system._lib, "bob_direct_phase_profile"):
        system._lib.bob_direct_phase_profile.argtypes = [ct.c_void_p]
        count = system._lib.bob_direct_phase_profile(None)
        phases = np.zeros((count, 3))
        system._lib.bob_direct_phase_profile(phases.ctypes.data)
        labels = system.metadata["direct_phase_profile"]["phases"]
        report["direct_phase_profile"] = dict(
            stride=system.metadata["direct_phase_profile"]["stride"],
            phases={
                labels[int(row[0])]: dict(sampled_seconds=float(row[1]), sampled_calls=int(row[2]))
                for row in phases
            },
        )
    meta, residual, trials = np.zeros(12), np.zeros(3 * system.nr), np.zeros(3 * system.nr)
    info = np.zeros(12, dtype=np.int32)
    native.lite_failure_data.argtypes = [
        array,
        array,
        array,
        np.ctypeslib.ndpointer(dtype=np.int32, ndim=1, flags="C_CONTIGUOUS"),
    ]
    native.lite_failure_data(meta, residual, trials, info)
    if np.any(info):
        np.savez(
            output / "nonlinear_failures.npz",
            metadata=meta.reshape(3, 4),
            information=info.reshape(3, 4),
            residual=residual.reshape(3, system.nr),
            trial=trials.reshape(3, system.nr),
            names=[*system.state_names, *system.algebraic_names],
        )
        report["last_nonlinear_failures"] = [
            dict(
                mode=i - 1,
                time=meta[4 * i],
                stage_interval=meta[4 * i + 1],
                maximum_residual=meta[4 * i + 2],
                row=int(meta[4 * i + 3]),
                status=int(info[4 * i + 1]),
                iteration=int(info[4 * i + 2]),
            )
            for i in range(3)
            if info[4 * i]
        ]
    if rate % 120 == 0 and len(times) >= rate // 120:
        per_tick = rate // 120
        host = (
            np.asarray(times[: len(times) // per_tick * per_tick]).reshape(-1, per_tick).sum(axis=1)
        )
        lag = 0
        backlog = []
        for cost in host:
            lag = max(0, lag + cost - 1 / 120)
            backlog.append(lag)
        report["unpaced_host_estimate"] = dict(
            frequency_hz=120,
            excludes_host_io=True,
            maximum_compute_ms=1000 * float(max(host)),
            p99_compute_ms=1000 * float(np.percentile(host, 99)),
            deadline_misses=int(np.count_nonzero(host > 1 / 120)),
            minimum_buffer_ms=1000 * max(backlog),
        )
    if paced_host_rate:
        paced = np.asarray(paced_ticks).reshape(-1, 3)
        np.savez(
            output / "paced_host.npz",
            values=paced,
            names=["simulation_time", "compute_seconds", "presentation_lag_seconds"],
        )
        lag = 1000 * paced[:, 2] if len(paced) else np.array([float("inf")])
        report["paced_host"] = dict(
            frequency_hz=paced_host_rate,
            buffer_ms=buffer_ms,
            maximum_presentation_lag_ms=float(max(lag)),
            p99_presentation_lag_ms=float(np.percentile(lag, 99)),
            buffer_misses=int(np.count_nonzero(lag > buffer_ms)),
            passed=failure is None and bool(np.all(lag <= buffer_ms)),
            scope="Replay pacing includes Python observation reads and recording, excludes FMU and BobDIL I/O",
        )
    if profiling:
        count = system._lib.bob_profile_size()
        ticks, calls = (ct.c_uint64 * count)(), (ct.c_uint64 * count)()
        system._lib.bob_profile_read(ticks, calls)
        report["instrumented_equations"] = sorted(
            [
                dict(equation=i, seconds=ticks[i] / 1e9, calls=calls[i])
                for i in range(count)
                if calls[i]
            ],
            key=lambda item: item["seconds"],
            reverse=True,
        )
    if hasattr(system._lib, "bob_joint_statistics"):
        statistics = np.zeros(6, dtype=np.float64)
        system._lib.bob_joint_statistics.argtypes = [
            np.ctypeslib.ndpointer(dtype=np.float64, ndim=1, flags="C_CONTIGUOUS")
        ]
        system._lib.bob_joint_statistics(statistics)
        report["joint_mechanical_work"] = dict(
            zip(
                (
                    "preparations",
                    "trial_evaluations",
                    "jacobian_builds",
                    "accepted_newton_iterations",
                    "chord_reuses",
                    "failed_chord_refreshes",
                ),
                map(float, statistics),
                strict=False,
            )
        )
    (output / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(
        json.dumps(
            {
                k: v
                for k, v in report.items()
                if k not in ("system_metadata", "source_hashes", "scope")
            },
            indent=2,
        )
    )
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("package", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument(
        "--overrides",
        type=load_overrides,
        help="JSON file of editable Real initialization parameters",
    )
    parser.add_argument(
        "--dense-jacobian",
        action="store_true",
        help="Diagnostic full numerical Jacobian without compiler sparsity",
    )
    parser.add_argument("--duration", type=float, default=0.25)
    parser.add_argument("--rate", type=int, default=720)
    parser.add_argument("--residual-tolerance", type=float, default=1e-6)
    parser.add_argument("--newton-iterations", type=int, default=25)
    parser.add_argument("--cvode-jacobian-frequency", type=int, default=0)
    parser.add_argument("--cvode-restart-step-cap", type=float, default=0)
    parser.add_argument("--cvode-root-slice", action="store_true")
    parser.add_argument("--cvode-fast-sliding-roots", action="store_true")
    parser.add_argument("--cvode-profile", action="store_true")
    parser.add_argument("--cvode-reuse-evaluations", action="store_true")
    parser.add_argument("--cvode-tolerance", type=float, default=1e-7)
    parser.add_argument("--direct-rhs", action="store_true")
    parser.add_argument("--electrical-predictor", action="store_true")
    parser.add_argument("--eliminate-electrical", action="store_true")
    parser.add_argument(
        "--increment-unknowns",
        action="store_true",
        help="Solve for stage increments to retain small-step derivative precision",
    )
    parser.add_argument("--signed-differences", action="store_true")
    parser.add_argument("--order", type=int, choices=(3, 4, 5), default=4)
    parser.add_argument("--predict-algebraics", action="store_true")
    parser.add_argument("--event-refinement", type=int, choices=range(11), default=0)
    parser.add_argument("--cache-factors", action="store_true")
    parser.add_argument("--broyden", action="store_true")
    parser.add_argument("--stage-predictor", action="store_true")
    parser.add_argument("--native-cpu", action="store_true")
    parser.add_argument("--rescale-factors", action="store_true")
    parser.add_argument("--startup-rate", type=int, default=0)
    parser.add_argument("--startup-duration", type=float, default=0.02)
    parser.add_argument("--event-predictor", action="store_true")
    parser.add_argument("--refine-failures", action="store_true")
    parser.add_argument("--wheel-jacobian", action="store_true")
    parser.add_argument("--fast-jacobian", action="store_true")
    parser.add_argument("--color-selected", action="store_true")
    parser.add_argument("--max-factor-age", type=float, default=0)
    parser.add_argument("--eliminate-slip", action="store_true")
    parser.add_argument("--initialize-chassis-schur", action="store_true")
    parser.add_argument("--audit-selected", action="store_true")
    parser.add_argument("--cross-mode-factors", action="store_true")
    parser.add_argument("--paced-host-rate", type=int, default=0)
    parser.add_argument("--buffer-ms", type=float, default=25)
    parser.add_argument("--exponential-motor", action="store_true")
    parser.add_argument("--motor-torque-absolute-tolerance", type=float, default=0)
    parser.add_argument("--embedded-tolerance", type=float, default=0)
    parser.add_argument(
        "--consistent-endpoint", action=argparse.BooleanOptionalAction, default=True
    )
    parser.add_argument("--solver", choices=["sdirk", "ida", "cvode"], default="sdirk")
    parser.add_argument("--profile-runtime", action="store_true")
    parser.add_argument("--ida-dense", action="store_true")
    parser.add_argument(
        "--ida-audit-jacobian",
        action="store_true",
        help="Compare colored and dense numerical Jacobians after the replay",
    )
    parser.add_argument("--ida-reuse-jacobian", action="store_true")
    parser.add_argument("--ida-jacobian-reuses", type=int, default=3)
    parser.add_argument(
        "--ida-freeze-modes",
        action="store_true",
        help="Diagnostic only: suppress native discrete updates",
    )
    parser.add_argument("--ida-tolerance", type=float, default=1e-7)
    parser.add_argument("--ida-convergence-coefficient", type=float, default=0.33)
    parser.add_argument("--localize-clutch", action="store_true")
    parser.add_argument(
        "--localize-shaft",
        action="store_true",
        help="Localize motor and VCU direction-latch transitions",
    )
    parser.add_argument("--root-time-tolerance", type=float, default=1e-6)
    parser.add_argument("--brake-line-search", action="store_true")
    parser.add_argument("--brake-predictor", action="store_true")
    parser.add_argument("--brake-transition-rate", type=float, default=0)
    parser.add_argument("--momentum-tolerance", type=float)
    for name, default in (
        ("accelerator", 0),
        ("brake", 0.3),
        ("steering", 0.08),
        ("ramp_start", 0.01),
        ("ramp_duration", 0.01),
    ):
        parser.add_argument("--" + name.replace("_", "-"), type=float, default=default)
    args = parser.parse_args()
    if args.rescale_factors and not args.cache_factors:
        parser.error("Factor rescaling requires --cache-factors")
    if args.startup_rate < 0 or args.startup_duration < 0:
        parser.error("Invalid startup refinement")
    if args.momentum_tolerance is not None and (
        not np.isfinite(args.momentum_tolerance) or args.momentum_tolerance <= 0
    ):
        parser.error("Invalid momentum tolerance")
    if (
        args.duration <= 0
        or args.rate <= 0
        or args.ramp_start < 0
        or args.ramp_duration < 0
        or not np.isfinite(args.residual_tolerance)
        or args.residual_tolerance <= 0
    ):
        parser.error("Invalid duration, rate or ramp bounds")
    raise SystemExit(0 if run(**vars(args))["completed"] else 1)
