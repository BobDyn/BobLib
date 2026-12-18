"""Correlate the compact port chassis with assembled full EV configurations."""

import argparse
import csv
import hashlib
import json
import re
import shutil
import subprocess
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
AXLES = {
    "direct": ("DWDirect", "DoubleWishboneDirect", "Direct"),
    "bellcrank": ("DWBC", "DoubleWishboneBellcrank", "Bellcrank"),
    "stabar": ("DWBCStabar", "DoubleWishboneBellcrankStabar", "Stabilizer"),
}


def write_report(path, value):
    """Preserve the previous report if a filesystem write fails."""
    temporary = path.with_suffix(path.suffix + '.tmp')
    temporary.write_text(json.dumps(value, indent=2) + '\n')
    temporary.replace(path)


def run_case(directory, source, case):
    """Compile both representations with matched initialization and commands."""
    front, rear, diff, fb, rb, rotors = case
    name = "_".join((front, rear, diff, fb, rb, str(rotors)))
    record = f"BobLib.Records.VehicleDefn.EVBatInvMotDiff_{AXLES[front][0]}_{AXLES[rear][0]}Record"
    results = {}
    timings = {}
    for kind in ("candidate", "reference"):
        work = directory / name / kind
        work.mkdir(parents=True, exist_ok=True)
        chassis = (
            f"redeclare model FrActuationModel = BobLib.Chassis.Suspension.Components.FittedActuation.{AXLES[front][2]}, "
            f"redeclare model RrActuationModel = BobLib.Chassis.Suspension.Components.FittedActuation.{AXLES[rear][2]}"
            if kind == "candidate"
            else f"redeclare model FrAxleModel = BobLib.Chassis.Suspension.{AXLES[front][1]}, "
            f"redeclare model RrAxleModel = BobLib.Chassis.Suspension.{AXLES[rear][1]}"
        )
        (work / "Case.mo").write_text(f"""model Case
  {"BobLib.Experiments.Standards.VehicleFMICompact" if kind == "candidate" else "CompactVehicleReference.Reference"} vehicle(
    headless=true, initialVel=8,
    redeclare record VehicleRecord = {record},
    differentialArchitecture = BobLib.Drivelines.Types.DifferentialArchitecture.{diff},
    frontBrakePlacement = BobLib.Brakes.Types.Placement.{fb},
    rearBrakePlacement = BobLib.Brakes.Types.Placement.{rb},
    includeRotorEffects = {str(rotors).lower()}, chassis({chassis}));
equation
  vehicle.steeringAngleCommand = 0.03*sin(time);
  vehicle.acceleratorPedalCommand = if time<0.5 then 0.05 else 0;
  vehicle.brakePedalCommand = if time<0.5 then 0 else 0.1;
end Case;
""")
        (work / "run.mos").write_text(f'''loadModel(Modelica,{{"4.1.0"}});
loadModel(VehicleInterfaces,{{"2.0.2"}});
loadFile("{source}/BobLib/package.mo");
loadFile("{source}/CompactVehicleReference.mo");
loadFile("Case.mo");getErrorString();
setCommandLineOptions("--numProcs=2 --matchingAlgorithm=PFPlusExt --indexReductionMethod=dynamicStateSelection --maxSizeLinearTearing=5000 --homotopyApproach=equidistantLocal --generateDynamicJacobian=numeric --postOptModules+=cseBinary -d=-NLSanalyticJacobian,-LSanalyticJacobian");
simulate(Case,stopTime=1,numberOfIntervals=1000,tolerance=1e-9,outputFormat="csv",
  simflags="-s=gbode -gbm=esdirk4 -nlssMinSize=10000 -nlssMaxDensity=0 -lssMinSize=10000 -lssMaxDensity=0",
  variableFilter="time|vehicle.chassis.chassisFrame.r_0.*|vehicle.chassis.bodyVelocity.*|vehicle.chassis.bodyAngularVelocity.*|vehicle.Fz_.*|vehicle.handwheelTorque");getErrorString();
''')
        with (work / "omc.log").open("w") as log:
            subprocess.run(["omc", "run.mos"], cwd=work, stdout=log,
                           stderr=subprocess.STDOUT, timeout=480, check=True)
        log = (work / "omc.log").read_text()
        if (
            "Error:" in log
            or "The simulation finished successfully" not in log
            or "LOG_ASSERT" in log
        ):
            raise RuntimeError(f"{name}/{kind}: {log[-6000:]}")
        timings[kind] = {
            key: float(value)
            for key, value in re.findall(
                r"(timeFrontend|timeBackend|timeCompile|timeSimulation|timeTotal) = ([0-9.eE+-]+)",
                log,
            )
        }
        with (work / "Case_res.csv").open() as stream:
            rows = list(csv.DictReader(stream))
        results[kind] = {key: np.array([float(row[key]) for row in rows]) for key in rows[0]}
        assert abs(results[kind]["time"][-1] - 1) < 1e-10
        assert all(np.isfinite(v).all() for v in results[kind].values())
    a, b = results["candidate"], results["reference"]
    errors = {}
    for key in a.keys() & b.keys():
        if key == "time" or not key.startswith(
            (
                "vehicle.chassis.body",
                "vehicle.chassis.chassisFrame.r_0",
                "vehicle.Fz_",
                "vehicle.handwheelTorque",
            )
        ):
            continue
        value = float(np.max(np.abs(a[key] - np.interp(a["time"], b["time"], b[key]))))
        limit = 0.02 if key.endswith("handwheelTorque") else (0.2 if "Fz_" in key else 2e-4)
        if "r_0" in key:
            limit = 2e-5
        errors[key] = {"maximum": value, "limit": limit, "passed": value < limit}
    assert len(errors) == 14, errors
    result = {
        "case": case,
        "passed": all(e["passed"] for e in errors.values()),
        "errors": errors,
        "timings_seconds": timings,
        "solver": {"method": "gbode", "tableau": "esdirk4", "tolerance": 1e-9},
    }
    write_report(directory / name / "comparison.json", result)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--matrix", action="store_true")
    parser.add_argument("--case-filter", help="Regular expression selecting matrix case names")
    parser.add_argument("--jobs", type=int, default=1)
    parser.add_argument(
        "--resume", action="store_true", help="Continue using the existing frozen source snapshot"
    )
    parser.add_argument("--front", choices=AXLES, default="stabar")
    parser.add_argument("--rear", choices=AXLES, default="stabar")
    parser.add_argument(
        "--differential",
        choices=("Open", "ClutchLSD", "TorqueBiasing", "Locked"),
        default="ClutchLSD",
    )
    parser.add_argument("--front-brake", choices=("Outboard", "Inboard"), default="Outboard")
    parser.add_argument(
        "--rear-brake", choices=("Outboard", "Inboard", "DifferentialInput"), default="Outboard"
    )
    parser.add_argument("--rotors", action="store_true")
    args = parser.parse_args()
    if args.jobs < 1:
        parser.error("jobs must be positive")
    args.output = args.output.resolve()
    args.output.mkdir(parents=True, exist_ok=args.resume)
    source = args.output / "source"
    if not args.resume:
        shutil.copytree(ROOT / "BobLib", source / "BobLib")
        shutil.copy2(ROOT / "Tests/fixtures/CompactVehicleReference.mo", source / "CompactVehicleReference.mo")
        shutil.copy2(__file__, source / Path(__file__).name)
    hashes = {
        str(p.relative_to(source)): hashlib.sha256(p.read_bytes()).hexdigest()
        for p in sorted(source.rglob("*"))
        if p.is_file()
    }
    if args.resume:
        if (source / Path(__file__).name).read_bytes() != Path(__file__).read_bytes():
            raise ValueError("Comparison runner changed, use a new output directory")
        if hashes != json.loads((args.output / "sources.json").read_text()):
            raise ValueError("Frozen source snapshot changed")
    else:
        (args.output / "sources.json").write_text(json.dumps(hashes, indent=2) + "\n")
    default = ("stabar", "stabar", "ClutchLSD", "Outboard", "Outboard", False)
    cases = [
        (args.front, args.rear, args.differential, args.front_brake, args.rear_brake, args.rotors)
    ]
    if args.matrix:
        cases = [(f, r, *default[2:]) for f in AXLES for r in AXLES]
        cases += [
            ("stabar", "stabar", d, *default[3:]) for d in ("Open", "TorqueBiasing", "Locked")
        ]
        cases += [
            ("stabar", "stabar", "ClutchLSD", f, r, False)
            for f, r in [
                ("Inboard", "Outboard"),
                ("Outboard", "Inboard"),
                ("Outboard", "DifferentialInput"),
            ]
        ]
        cases += [(*default[:-1], True)]
    if args.case_filter:
        pattern = re.compile(args.case_filter)
        cases = [c for c in cases if pattern.search("_".join(map(str, c)))]
        if not cases:
            parser.error("case-filter matched no cases")
    report = (
        [r for r in json.loads((args.output / "report.json").read_text()) if r["passed"]]
        if args.resume and (args.output / "report.json").exists()
        else []
    )
    completed = {tuple(r["case"]) for r in report}
    cases = [c for c in cases if c not in completed]
    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        futures = {pool.submit(run_case, args.output, source, c): c for c in cases}
        for future in as_completed(futures):
            try:
                result = future.result()
            except Exception as exc:
                result = {"case": futures[future], "passed": False, "error": str(exc)}
            report.append(result)
            print(json.dumps({"case": result["case"], "passed": result["passed"]}), flush=True)
            write_report(args.output / "report.json", report)
    if not all(r["passed"] for r in report):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
