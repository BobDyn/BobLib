"""Retest unresolved parameters under paired, nondefault calibration settings."""

import tool_paths  # noqa: F401

# isort: split
import argparse
import json
import re
import tempfile
from collections import Counter
from functools import partial
from pathlib import Path

import numpy as np
from build_lite_direct_fmu import sha
from fmpy import extract, read_model_description
from screen_lite_fmi_parameters import simulate


def scenarios():
    # Locate initial ride heights inside each cell, so all four interpolation
    # weights are nonzero. This tests map access, not suspension travel limits.
    for i in range(1, 5):
        for j in range(1, 5):
            settings = {}
            for axle, idx, height in (("front", i, 0.069), ("rear", j, 0.077)):
                for n in range(1, 6):
                    settings[f"pVehicle.aero.{axle}RideHeightGrid[{n}]"] = height + 0.012 * (
                        n - idx - 0.5
                    )
            yield f"grid-{i}-{j}", settings
    coefficients = {
        "fxPure.PHX1": 0.001,
        "fxPure.PVX1": 0.001,
        "fyPure.PHY1": 0.001,
        "fyPure.PVY1": 0.001,
        "myPure.QSY1": 0.01,
        "myPure.QSY3": 0.001,
        "mzCombined.SSZ1": 0.01,
        "relaxation.PTX1": 2.0,
        "relaxation.PTX2": 0.1,
        "relaxation.PTX3": 0.1,
        "relaxation.PTY1": 2.0,
        "relaxation.PTY2": 1.0,
        "relaxation.alpha_max": 0.01,
        "relaxation.kappa_max": 0.01,
        "setup.FZMIN": 800.0,
    }
    for group in ("fyCombined", "mzCombined"):
        for i, value in enumerate((0.01, 0.01, 0.01, 2.0, 1.0, 3.0), 1):
            coefficients[f"{group}.RVY{i}"] = value
    yield (
        "tire",
        {
            f"pVehicle.chassis.{axle}Axle.tire.force.{key}": val
            for axle in ("front", "rear")
            for key, val in coefficients.items()
        },
    )
    for i, soc in enumerate((0.05, 0.15, 0.3, 0.5, 0.7, 0.9), 1):
        yield f"soc-{i}", {"pVehicle.battery.SOC_start": soc}
    yield "low-speed", {"initialVel": 0.1, "pVehicle.brakes.wRegularization": 1.0}
    yield "drive", {"initialVel": 26.0, "pVehicle.controller.P_max_mot": 15000.0}
    yield "limit", {"initialVel": 12.0, "pVehicle.inverter.I_dc_dis_max": 12.0}
    # Change the hinge direction so each endpoint can affect alignment.
    yield "hinge", {"pVehicle.chassis.frontAxle.geometry.lowerFore_i[2]": 0.231314}
    yield "rear-slip", {"pVehicle.chassis.rearAxle.tire.force.relaxation.alpha_max": 0.001}
    yield "launch", {"initialVel": 0.01, "pVehicle.controller.w_eps": 5.0}
    # Put a single limiting branch below the requested motor command.
    for field, value in (
        ("motor.T_peak", 45.0),
        ("motor.I_peak_2min", 75.0),
        ("motor.P_mech_peak", 4000.0),
        ("inverter.P_dc_max_mot", 4000.0),
        ("inverter.P_max_mot", 4000.0),
        ("inverter.eta_max", 0.85),
        ("inverter.eta_min", 0.96),
    ):
        yield field, {"pVehicle." + field: value}
    yield (
        "derate",
        {"pVehicle.inverter.V_dc_min": 575.0, "pVehicle.inverter.voltageDeratingBand": 100.0},
    )
    yield "map-low", {"initialVel": 2.0}
    yield "map-high", {"initialVel": 14.0, "pVehicle.inverter.P_nominal": 24000.0}
    # Synthetic branch test only. Raise the regularization threshold above
    # nominal bus voltage to expose the low-voltage current law.
    yield "motor.V_eps", {"pVehicle.motor.V_eps": 600.0}
    for field, value in (
        ("T_cont", 45.0),
        ("I_cont", 75.0),
        ("P_cont_low", 4000.0),
        ("P_cont_high", 4000.0),
    ):
        yield (
            "continuous-" + field,
            {
                "pVehicle.motor.peakTime": 0.06,
                "initialVel": 28.0 if field == "P_cont_high" else 8.0,
                "pVehicle.motor." + field: value,
            },
        )
    # Positive drive torque during rollback gives negative shaft power.
    # Pedal-operated regenerative braking remains disabled in this vehicle.
    for i, soc in enumerate((0.05, 0.15, 0.3, 0.5, 0.7, 0.9), 1):
        yield f"rollback-{i}", {"initialVel": -8.0, "pVehicle.battery.SOC_start": soc}
    for field, value in (
        ("I_dc_chg_max", 6.0),
        ("P_dc_max_reg", 3000.0),
        ("P_max_reg", 3000.0),
        ("V_dc_max", 588.0),
    ):
        yield (
            "rollback-limit-" + field,
            {
                "initialVel": -8.0,
                "pVehicle.battery.SOC_start": 0.5,
                "pVehicle.inverter." + field: value,
            },
        )


def relevant(case, name):
    if case.startswith("rollback-limit-"):
        return name == "pVehicle.inverter." + case.split("-")[-1]
    if case.startswith("rollback-"):
        i = int(case[-1])
        return name.endswith((".eta_reg", ".eta_charge_coulombic")) or name in {
            f"pVehicle.battery.tau1_chg_table[{n}]" for n in (i, i + 1)
        }
    if case == "hinge":
        return name.endswith(("lowerAft_i[1]", "lowerFore_i[1]"))
    if case == "rear-slip":
        return name.endswith("relaxation.alpha_max")
    if case == "launch":
        return name.endswith("controller.w_eps")
    if case.startswith(("motor.", "inverter.")):
        return name == "pVehicle." + case or (
            case == "motor.I_peak_2min" and name.endswith(".Kt_Nm_per_A")
        )
    if case == "derate":
        return name.endswith(("V_dc_min", "voltageDeratingBand"))
    if case.startswith("map-"):
        return ".powerFractionTable[" in name or ".lossTable[" in name
    if case.startswith("continuous-"):
        return name in ("pVehicle.motor.peakTime", "pVehicle.motor." + case.split("-")[1])
    if case.startswith("grid-"):
        i, j = map(int, case.split("-")[1:])
        match = re.fullmatch(r"pVehicle\.aero\.\w+Table\[(\d),(\d)\]", name)
        return (match and int(match[1]) in (i, i + 1) and int(match[2]) in (j, j + 1)) or name in {
            f"pVehicle.aero.{side}RideHeightGrid[{n}]"
            for side, k in (("front", i), ("rear", j))
            for n in (k, k + 1)
        }
    if case.startswith("soc-"):
        i = int(case[-1])
        return name.startswith("pVehicle.battery.") and name.endswith((f"[{i}]", f"[{i + 1}]"))
    if case == "tire":
        return ".tire.force." in name
    if case == "low-speed":
        return name.startswith("pVehicle.brakes.")
    if case == "limit":
        return name.startswith("pVehicle.inverter.")
    return name.startswith(("pVehicle.motor.", "pVehicle.controller."))


def run(directory):
    archive = directory / "LiteDirect.fmu"
    sweep = directory / "sensitivity.json"
    original = json.loads(sweep.read_text())
    if sha(archive) != original["archive_sha256"]:
        raise ValueError("Sweep archive differs")
    pending = {
        key for r in original["probes"] if r["status"] == "unresolved" for key in r["changes"]
    }
    model = read_model_description(str(archive))
    refs = {v.name: v.valueReference for v in model.modelVariables}
    starts = {v.name: float(v.start) for v in model.modelVariables if v.causality == "parameter"}
    names = [v.name for v in model.modelVariables if v.causality == "output"]
    cases = {}
    with tempfile.TemporaryDirectory() as folder:
        extract(str(archive), folder)
        sample = partial(
            simulate,
            directory=folder,
            guid=model.guid,
            identifier=model.coSimulation.modelIdentifier,
            refs=refs,
            outputs=[refs[n] for n in names],
        )
        for case, settings in scenarios():
            candidates = sorted(n for n in pending if relevant(case, n))
            if not candidates:
                continue
            baseline = sample(settings)
            rows = {}
            for name in candidates:
                x = settings.get(name, starts[name])
                dx = 0.0002 if "RideHeightGrid" in name else max(0.01 * abs(x), 0.001)
                if name.endswith(".peakTime"):
                    dx = 0.025
                if case.startswith("rollback-"):
                    dx = -0.2 * x
                if name.endswith(("V_ocv_cell_table[7]", "SOC_table[7]", "eta_max")) or x == 1.0:
                    dx = -dx
                y = x + dx
                result = sample({**settings, name: y})
                differences = np.max(abs(result - baseline), axis=0)
                idx = int(differences.argmax())
                peak = float(differences[idx])
                rows[name] = dict(value=y, peak=peak, output=names[idx])
                if peak > 1e-6:
                    pending.remove(name)
            cases[case] = dict(settings=settings, changes=rows)
            print(case, len(pending), flush=True)
    report = dict(
        archive_sha256=sha(archive),
        sweep_sha256=sha(sweep),
        cases=cases,
        unresolved=sorted(pending),
        additional=original["counts"]["unresolved"] - len(pending),
        groups=Counter(n.split(".")[1] for n in pending),
    )
    (directory / "conditional.json").write_text(json.dumps(report, indent=2) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    run(**vars(parser.parse_args()))
