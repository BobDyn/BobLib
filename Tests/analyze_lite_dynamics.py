"""Local, frozen-mode dynamics audit of a Model Exchange FMU.

Linearizations along a trajectory are diagnostics, not equilibrium transfer
functions or permission to truncate modes in a nonlinear vehicle.
"""

import argparse
import ctypes as C
import hashlib
import json
from pathlib import Path

import numpy as np
from fmpy import read_model_description, simulate_fmu
from fmpy.fmi2 import FMU2Model, FMU2Slave
from scipy.linalg import eig

INPUTS = ["steeringAngleCommand", "acceleratorPedalCommand", "brakePedalCommand"]
OUTPUTS = ["velX", "velY", "yawVel", "roll", "handwheelTorque"] + [
    f"chassis.normalLoads[{i}]" for i in range(1, 5)
]
SCALES = np.array([0.02, 0.02, 0.005, 0.002, 0.1, 2, 2, 2, 2])
PTR = C.POINTER(C.c_double)


def pointer(a):
    return a.ctypes.data_as(PTR)


def family(name):
    if "slipModel" in name:
        return "tire relaxation"
    if "tire" in name:
        return "wheel rotation"
    if "Halfshaft" in name or "driveline" in name or "motor.rotor" in name:
        return "drivetrain"
    if any(k in name for k in ("battery", "motor", "inverter", "vcu")):
        return "electrical and control"
    if any(k in name for k in ("core.q", "core.qd")):
        return "suspension and rack"
    if "torsion" in name:
        return "chassis torsion"
    if "steeringPosition" in name:
        return "steering command filter"
    return "sprung-body motion"


def modal_summary(a, b, c, names):
    values, left_columns, right = eig(a, left=True, right=True)
    left = left_columns.conj().T
    overlaps = np.array([left[i, :] @ right[:, i] for i in range(len(values))])
    for i, overlap in enumerate(overlaps):
        if abs(overlap) > 1e-12:
            left[i, :] /= overlap
        else:
            left[i, :] = 0
    result = []
    for i, value in enumerate(values):
        if value.imag < -1e-7:
            continue
        participation = np.abs(right[:, i] * left[i, :])
        total = participation.sum()
        participation = participation / total if total else participation
        indices = np.argsort(participation)[-5:][::-1]
        result.append(
            {
                "modal_residue_reliable": bool(abs(overlaps[i]) > 1e-12),
                "real_per_s": float(value.real),
                "imag_per_s": float(value.imag),
                "oscillation_hz": float(abs(value.imag) / (2 * np.pi)),
                "decay_time_s": float(-1 / value.real) if value.real < -1e-8 else None,
                "damping_ratio": float(-value.real / abs(value)) if abs(value) > 1e-8 else None,
                "dominant_states": [
                    {
                        "name": names[j],
                        "family": family(names[j]),
                        "participation": float(participation[j]),
                    }
                    for j in indices
                ],
                "residue_output_by_input": np.abs(
                    np.outer(c @ right[:, i], left[i, :] @ b)
                ).tolist(),
            }
        )
    return sorted(
        result, key=lambda m: abs(complex(m["real_per_s"], m["imag_per_s"])), reverse=True
    ), float(np.linalg.cond(right))


def linearize(fmu, md, variables, command):
    n = md.numberOfContinuousStates
    x = np.empty(n)
    fmu.getContinuousStates(pointer(x), n)
    u = np.array(command, dtype=float)
    ir = [variables[k] for k in INPUTS]
    orr = [variables[k] for k in OUTPUTS]
    z = np.empty(md.numberOfEventIndicators)

    def evaluate(state, inputs):
        fmu.setContinuousStates(pointer(state), n)
        fmu.setReal(ir, inputs)
        f = np.empty(n)
        fmu.getDerivatives(pointer(f), n)
        y = np.array(fmu.getReal(orr))
        fmu.getEventIndicators(pointer(z), len(z))
        return f, y, z.copy()

    base_f, base_y, base_z = evaluate(x, u)

    def matrices(eps):
        a = np.empty((n, n))
        c = np.empty((len(OUTPUTS), n))
        b = np.empty((n, 3))
        d = np.empty((len(OUTPUTS), 3))
        cross = []
        for j in range(n + 3):
            xx = x.copy()
            uu = u.copy()
            scale = max(1, abs(x[j])) if j < n else 1
            delta = eps * scale
            if j < n:
                xx[j] += delta
            else:
                uu[j - n] += delta
            fp, yp, zp = evaluate(xx, uu)
            if j < n:
                xx[j] -= 2 * delta
            else:
                uu[j - n] -= 2 * delta
            fm, ym, zm = evaluate(xx, uu)
            if j < n:
                a[:, j] = (fp - fm) / (2 * delta)
                c[:, j] = (yp - ym) / (2 * delta)
            else:
                k = j - n
                if k > 0 and u[k] <= delta:
                    b[:, k] = (fp - base_f) / delta
                    d[:, k] = (yp - base_y) / delta
                elif k > 0 and u[k] >= 1 - delta:
                    b[:, k] = (base_f - fm) / delta
                    d[:, k] = (base_y - ym) / delta
                else:
                    b[:, k] = (fp - fm) / (2 * delta)
                    d[:, k] = (yp - ym) / (2 * delta)
            crossed = np.flatnonzero(zp * zm < 0).tolist()
            if crossed:
                cross.append({"column": j, "indicators": crossed})
            evaluate(x, u)
        return a, b, c, d, cross

    first = matrices(1e-6)
    second = matrices(5e-7)
    restored = evaluate(x, u)
    relative = [
        float(np.linalg.norm(left - right) / max(np.linalg.norm(right), 1e-12))
        for left, right in zip(first[:4], second[:4], strict=True)
    ]
    return second[:4], {
        "input_boundary_one_sided": [INPUTS[k] for k in (1, 2) if u[k] <= 1e-6 or u[k] >= 1 - 1e-6],
        "state": x.tolist(),
        "derivative": base_f.tolist(),
        "outputs": base_y.tolist(),
        "finite_difference_relative_change_ABCD": relative,
        "event_surface_crossings": second[4],
        "restored_derivative_relative_error": float(
            np.linalg.norm(restored[0] - base_f) / max(np.linalg.norm(base_f), 1e-12)
        ),
        "restored_output_max_error": float(max(abs(restored[1] - base_y))),
    }


def run(folder, out):
    out.mkdir(parents=True, exist_ok=True)
    md = read_model_description(str(folder), validate=False)
    variables = {v.name: v.valueReference for v in md.modelVariables}
    names = [v.variable.derivative.name for v in md.derivatives]
    binary = folder / "binaries/linux64" / f"{md.modelExchange.modelIdentifier}.so"
    reports = []
    previous = out / "modal_report.json"
    if previous.exists():
        saved = json.loads(previous.read_text())
        if saved["binary_sha256"] != hashlib.sha256(binary.read_bytes()).hexdigest():
            raise ValueError("Existing audit belongs to a different FMU binary")
        reports = saved["cases"]
    cases = [
        ("crawl_coast", 0.5, [0, 0, 0]),
        ("slow_coast", 5, [0, 0, 0]),
        ("medium_coast", 15, [0, 0, 0]),
        ("fast_coast", 25, [0, 0, 0]),
        ("drive", 5, [0, 0.15, 0]),
        ("brake", 8, [0, 0, 0.2]),
        ("corner", 15, [0.04, 0.1, 0]),
    ]
    for label, speed, command in cases:
        if any(c["case"] == label for c in reports):
            continue
        use_cs = label in ("drive", "brake", "corner")
        cls = FMU2Slave if use_cs else FMU2Model
        fmu = cls(
            guid=md.guid,
            unzipDirectory=str(folder),
            modelIdentifier=md.modelExchange.modelIdentifier,
            instanceName=label,
        )
        fmu.instantiate()
        captured = []
        if use_cs:
            # Diagnostic access after the final CS step only. The instance is
            # discarded after perturbations, so CVODE is never resumed with a
            # modified continuous state. No production FMI behavior is changed.
            native = C.CDLL(str(binary))
            for public, internal in [
                ("getContinuousStates", "internalGetContinuousStates"),
                ("setContinuousStates", "internalSetContinuousStates"),
                ("getDerivatives", "internalGetDerivatives"),
                ("getEventIndicators", "internalGetEventIndicators"),
            ]:
                fn = getattr(native, internal)
                fn.argtypes = [C.c_void_p, PTR, C.c_size_t]
                fn.restype = C.c_int

                def call(values, count, fn=fn, fmu=fmu):
                    status = fn(fmu.component, values, count)
                    if status > 1:
                        raise RuntimeError("Internal diagnostic evaluation failed")

                setattr(fmu, public, call)

        def callback(
            t,
            recorder,
            fmu=fmu,
            command=command,
            label=label,
            captured=captured,
            use_cs=use_cs,
            speed=speed,
        ):
            if t < 0.5 - 1e-8:
                return True
            matrices, quality = linearize(fmu, md, variables, command)
            a, b, c, d = matrices
            modes, condition = modal_summary(a, b, c, names)
            np.savez(
                out / f"{label}.npz",
                A=a,
                B=b,
                C=c,
                D=d,
                state_names=np.array(names),
                inputs=np.array(INPUTS),
                outputs=np.array(OUTPUTS),
            )
            captured.append(
                {
                    "case": label,
                    "access": "OpenModelica internal diagnostic after CS"
                    if use_cs
                    else "Model Exchange",
                    "time": float(t),
                    "initial_speed": speed,
                    "command": command,
                    "quality": quality,
                    "eigenvector_condition": condition,
                    "modes": modes,
                }
            )
            return False

        signal = np.zeros(3, dtype=[("time", float)] + [(k, float) for k in INPUTS])
        signal["time"] = [0, 0.1, 0.5]
        for j, name in enumerate(INPUTS):
            signal[name] = [0, command[j], command[j]]
        try:
            simulate_fmu(
                str(folder),
                validate=False,
                model_description=md,
                fmu_instance=fmu,
                fmi_type="CoSimulation" if use_cs else "ModelExchange",
                stop_time=0.5,
                output_interval=0.001,
                relative_tolerance=1e-9,
                start_values={
                    "initialVel": speed,
                    **{
                        key: 0
                        for key in ("fastSlipDampingTime", "brakeRoundingWidth")
                        if key in variables
                    },
                },
                input=signal,
                output=OUTPUTS,
                step_finished=callback,
            )
        finally:
            fmu.freeInstance()
        reports.extend(captured)
        print(label, "captured", bool(captured), flush=True)
        (out / "modal_report.json").write_text(
            json.dumps(
                {
                    "binary_sha256": hashlib.sha256(binary.read_bytes()).hexdigest(),
                    "states": names,
                    "outputs": OUTPUTS,
                    "inputs": INPUTS,
                    "cases": reports,
                    "equilibrium_linearizations": False,
                    "validated_reduction": False,
                },
                indent=2,
            )
            + "\n"
        )


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("fmu", type=Path)
    p.add_argument("output", type=Path)
    a = p.parse_args()
    run(a.fmu.resolve(), a.output.resolve())
