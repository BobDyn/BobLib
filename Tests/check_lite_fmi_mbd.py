"""Compare FMU ramp traces with the assembled multibody vehicle from source."""

import tool_paths  # noqa: F401

# isort: split
import argparse
import csv
import json
import re
import shutil
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import lite_dae_outputs as channels
import numpy as np
from build_lite_direct_fmu import REACTIONS, ROOT, SRC, sha
from lite_reference import CASES, event_aligned_reference

COMMANDS = ["acceleratorPedalCommand", "brakePedalCommand", "steeringAngleCommand"]
MODEL = """model MultibodyReference
  extends PortVehicle.Reference;
  output Real referenceAngles[3] = Modelica.Mechanics.MultiBody.Frames.axesRotationsAngles(
    chassis.chassisFrame.R,{1,2,3},0);
  output Real referenceSpeed[4] = {der(chassis.wheelHub_1.flange.phi),
    der(chassis.wheelHub_2.flange.phi),der(chassis.wheelHub_3.flange.phi),
    der(chassis.wheelHub_4.flange.phi)};
end MultibodyReference;
"""


def mapping():
    names = {n: n for n in (*channels.RAW_NAMES, *REACTIONS)}
    for j in range(1, 4):
        names[f"chassis.core.position[{j}]"] = f"chassis.chassisFrame.r_0[{j}]"
        names[f"chassis.core.angles[{j}]"] = f"referenceAngles[{j}]"
    for i, corner in enumerate(("frontLeft", "frontRight", "rearLeft", "rearRight"), 1):
        names[f"chassis.springLengths[{i}]"] = f"chassis.{corner}SpringLength"
        names[f"chassis.rideHeights[{i}]"] = f"chassis.rideHeight_{i}"
        names[f"chassis.tire{i}.wheelModel.hubAxis.w"] = f"referenceSpeed[{i}]"
        tire = ("frAxleDW" if i <= 2 else "rrAxleDW") + (".leftTire" if i % 2 else ".rightTire")
        for field in ("Fx", "Fy", "Mz"):
            names[f"chassis.tire{i}.{field}"] = f"chassis.{tire}.{field}"
    return names


def build(output, low_speed_relaxation=False):
    output.mkdir(parents=True, exist_ok=False)
    source = output / "source"
    shutil.copytree(ROOT / "BobLib", source / "BobLib")
    for name in ("PortActuation.mo", "PortVehicle.mo"):
        shutil.copy2(SRC / name, source / name)
    if low_speed_relaxation:
        # Axle components are protected in the assembled MBD. Bind the option
        # on the shared tire in this isolated, hashed reference source tree.
        path = source / "BobLib/Chassis/Suspension/Tires/MF52Tire.mo"
        marker = "TransientSlip slipModel(pSlip = pTire.force.relaxation)"
        text = path.read_text()
        if text.count(marker) != 1:
            raise ValueError("Unrecognized MF52 tire assembly")
        path.write_text(text.replace(marker, marker[:-1] + ", useLowSpeedRelaxation = true)"))
    (source / "MultibodyReference.mo").write_text(MODEL)
    hashes = {str(p.relative_to(source)): sha(p) for p in sorted(source.rglob("*")) if p.is_file()}
    (output / "sources.json").write_text(json.dumps(hashes, indent=2) + "\n")
    (output / "build.mos").write_text("""loadModel(Modelica,{"4.1.0"});
loadModel(VehicleInterfaces,{"2.0.2"});
loadFile("source/BobLib/package.mo");
loadFile("source/PortActuation.mo");
loadFile("source/PortVehicle.mo");
loadFile("source/MultibodyReference.mo");
setCommandLineOptions("--numProcs=2 --matchingAlgorithm=PFPlusExt --indexReductionMethod=dynamicStateSelection --maxSizeLinearTearing=5000 --homotopyApproach=equidistantLocal --postOptModules+=cseBinary --preOptModules-=evaluateParameters --evaluateFinalParameters=false --evaluateProtectedParameters=false --ignoreCommandLineOptionsAnnotation=true --ignoreSimulationFlagsAnnotation=true --generateDynamicJacobian=numeric -d=-NLSanalyticJacobian,-LSanalyticJacobian");
buildModel(MultibodyReference,fileNamePrefix="Reference",stopTime=2,numberOfIntervals=2400,tolerance=1e-10,method="dassl",outputFormat="csv",variableFilter=".*",cflags="-O2");getErrorString();
""")
    with (output / "build.log").open("w") as log:
        subprocess.run(
            ["omc", "build.mos"],
            cwd=output,
            stdout=log,
            stderr=subprocess.STDOUT,
            check=True,
            timeout=900,
        )
    if not (output / "Reference").is_file():
        raise RuntimeError(f"Translation failed, see {output}/build.log")


def simulate(work, case, tolerance=1e-9, prefix="ramp_", solver="dassl", extra=()):
    name, duration, a, b, s, _, overrides = case
    out = work / (prefix + name)
    out.mkdir(exist_ok=False)
    xml = ET.parse(work / "Reference_init.xml")
    fields = {v.get("name"): v for v in xml.findall(".//ScalarVariable")}
    names = {"time", *mapping().values(), *COMMANDS, *extra}
    missing = names - fields.keys() - {"time"}
    if missing:
        raise ValueError(f"Missing reference outputs {sorted(missing)}")
    xml.find("DefaultExperiment").attrib.update(
        stopTime=str(duration),
        stepSize=str(1 / 1200),
        tolerance=str(tolerance),
        solver=solver,
        outputFormat="csv",
        variableFilter="^(" + "|".join(map(re.escape, sorted(names))) + ")$",
    )
    xml.write(out / "init.xml")
    with (out / "inputs.csv").open("w") as stream:
        writer = csv.writer(stream)
        writer.writerow(["time", *COMMANDS])
        writer.writerows([[0, 0, 0, 0], [0.01, 0, 0, 0], [0.02, a, b, s], [duration, a, b, s]])
    command = [
        str(work / "Reference"),
        "-emit_protected",
        "-f=" + str(out / "init.xml"),
        "-csvInput=" + str(out / "inputs.csv"),
        "-r=" + str(out / "reference.csv"),
        "-nlssMinSize=10000",
        "-nlssMaxDensity=0",
        "-lssMinSize=10000",
        "-lssMaxDensity=0",
        "-maxStepSize=0.001",
        "-output=" + ",".join(dict.fromkeys(["initialVel", *overrides])),
    ]
    speed = overrides.get("initialVel", 8)
    if overrides:
        if any(
            key not in fields or fields[key].get("isValueChangeable") != "true" for key in overrides
        ):
            raise ValueError("Uneditable reference parameter")
        command.append("-override=" + ",".join(f"{k}={v}" for k, v in overrides.items()))
    with (out / "run.log").open("w") as log:
        subprocess.run(
            command, cwd=work, stdout=log, stderr=subprocess.STDOUT, check=True, timeout=1800
        )
    if not re.search(rf"initialVel={speed}(?:\.0*)?(?:,|\s|$)", (out / "run.log").read_text()):
        raise ValueError("Initial speed mismatch")
    (out / "identity.json").write_text(
        json.dumps(
            dict(
                binary=sha(work / "Reference"),
                trace=sha(out / "reference.csv"),
                init=sha(out / "init.xml"),
                inputs=sha(out / "inputs.csv"),
            ),
            indent=2,
        )
        + "\n"
    )


def compare(work, archive_dir, case, prefix="ramp_"):
    name, duration, a, b, s, _, overrides = case
    out = work / (prefix + name)
    identity = json.loads((out / "identity.json").read_text())
    if identity != dict(
        binary=sha(work / "Reference"),
        trace=sha(out / "reference.csv"),
        init=sha(out / "init.xml"),
        inputs=sha(out / "inputs.csv"),
    ):
        raise ValueError("Changed MBD reference")
    with (out / "reference.csv").open() as stream:
        reader = csv.DictReader(stream)
        data = {k: [] for k in ("time", *COMMANDS, *mapping().values())}
        for row in reader:
            for k in data:
                data[k].append(float(row[k]))
    t = np.array(data["time"])
    if abs(t[-1] - duration) > 1e-8 or any(
        np.max(abs(data[k] - v * np.clip((t - 0.01) / 0.01, 0, 1))) > 1e-8
        for k, v in zip(COMMANDS, [a, b, s], strict=False)
    ):
        raise ValueError("MBD trace duration or commands differ")
    reference = {k: np.array(data[v]) for k, v in mapping().items()}
    trace = archive_dir / "accuracy" / (name + ".npz")
    sample = np.load(trace)
    grid = sample["time"]
    rate = json.loads((archive_dir / "accuracy/accuracy.json").read_text()).get("rate_hz", 240)
    if rate not in (120, 240) or not np.array_equal(grid, np.arange(duration * rate + 1) / rate):
        raise ValueError("Incomplete FMU trace")
    actual = dict(zip(sample["names"], sample["values"].T, strict=False))
    for raw in (actual, reference):
        raw.update(channels.normalize(raw))
    limits = {**channels.LIMITS, **{k: 0.1 for k in REACTIONS}}
    errors = {k: abs(actual[k] - event_aligned_reference(grid, t, reference[k])) for k in limits}
    maxima = {k: float(np.max(v)) for k, v in errors.items()}
    failures = {k: v for k, v in maxima.items() if not v <= limits[k]}
    impulse = float(np.trapezoid(errors["steeringTorque"], grid))
    return dict(
        case=name,
        identity=identity,
        trace_sha256=sha(trace),
        max_errors=maxima,
        steering_error_integral=impulse,
        failures=failures,
        limits=limits,
        passed=not failures and impulse <= 0.002,
    )


def shared_parameters(work, direct):
    """Compare record declarations independently of dynamic response."""

    def inventory(path):
        return {
            v.get("name"): (v[0].tag, v[0].get("start"), v.get("isValueChangeable"))
            for v in ET.parse(path).findall(".//ScalarVariable")
            if v.get("name").startswith("pVehicle.")
        }

    original = work / "Reference_init.xml"
    compact = direct / "direct/_build/model_init.xml"
    left, right = inventory(original), inventory(compact)
    if not left or left.keys() != right.keys():
        raise ValueError("Different vehicle record fields")
    for name in left:
        if left[name][:2] != right[name][:2]:
            raise ValueError(f"Different type or starting value for {name}")
    return dict(
        matching_fields=len(left),
        changeable_both=sum(left[k][2] == right[k][2] == "true" for k in left),
        mbd_xml_sha256=sha(original),
        direct_xml_sha256=sha(compact),
        full_activity_verified=False,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("work", type=Path)
    parser.add_argument("archive_dir", type=Path)
    parser.add_argument("--direct-build", type=Path)
    parser.add_argument(
        "--fine",
        action="store_true",
        help="Repeat launch with steering at 1e-10 reference tolerance",
    )
    parser.add_argument(
        "--low-speed-relaxation",
        action="store_true",
        help="Use accelerated low-speed relaxation on all four full MBD tires",
    )
    args = parser.parse_args()
    work = args.work.resolve()
    if not work.exists():
        build(work, args.low_speed_relaxation)
    source_model = (work / "source/BobLib/Chassis/Suspension/Tires/MF52Tire.mo").read_text()
    if ("useLowSpeedRelaxation = true" in source_model) != args.low_speed_relaxation:
        raise ValueError(
            "MBD tire option differs from requested reference. Choose another work directory."
        )
    hashes = json.loads((work / "sources.json").read_text())
    if any(sha(work / "source" / k) != v for k, v in hashes.items()):
        raise ValueError("Changed MBD build sources")
    digest = sha(args.archive_dir / "LiteDirect.fmu")
    accuracy = json.loads((args.archive_dir / "accuracy/accuracy.json").read_text())
    if digest != accuracy["archive_sha256"]:
        raise ValueError("FMU changed after ramp replay")
    direct = args.direct_build or args.archive_dir.with_name(args.archive_dir.name + ".native")
    artifact = json.loads((args.archive_dir / "build.json").read_text())
    if (
        artifact["model_sha256"] != sha(direct / "direct/_build/bridge.so")
        or artifact["archive_sha256"] != digest
        or artifact["calibration"]
    ):
        raise ValueError("Comparison requires the original calibration and matching direct build")
    result = dict(
        scope=__doc__,
        archive_sha256=digest,
        low_speed_relaxation=args.low_speed_relaxation,
        source_manifest=sha(work / "sources.json"),
        shared_parameters=shared_parameters(work, direct),
        cases=[],
        passed=False,
    )
    report_name = "mbd-low-speed.json" if args.low_speed_relaxation else "mbd.json"
    for case in CASES:
        if not (work / ("ramp_" + case[0]) / "identity.json").exists():
            simulate(work, case)
        check = compare(work, args.archive_dir, case)
        result["cases"].append(check)
        print(
            case[0],
            check["passed"],
            check["steering_error_integral"],
            check["failures"],
            flush=True,
        )
        result["passed"] = len(result["cases"]) == len(CASES) and all(
            c["passed"] for c in result["cases"]
        )
        (args.archive_dir / report_name).write_text(json.dumps(result, indent=2) + "\n")
    if args.fine:
        combined = next(c for c in CASES if c[0] == "launch_steer")
        if not (work / "fine_launch_steer/identity.json").exists():
            simulate(work, combined, 1e-10, "fine_")
        fine = compare(work, args.archive_dir, combined, "fine_")
        (args.archive_dir / report_name.replace(".json", "-fine.json")).write_text(
            json.dumps(fine, indent=2) + "\n"
        )
        print("Tighter combined reference", fine["passed"], fine["failures"])
        if not fine["passed"]:
            return 1
    return 0 if result["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
