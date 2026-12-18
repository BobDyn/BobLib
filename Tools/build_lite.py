#!/usr/bin/env python3
"""Build and validate an experimental fitted-actuation vehicle.

The first backend converts massless bellcrank/stabilizer actuation. It retains
the existing independent-coordinate dynamics and does not qualify real time.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import re
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
VEHICLE = "BobLib.Experiments.Standards.VehicleSim"
RECORD = "BobLib.Records.VehicleDefn.EVBatInvMotDiff_DWBCStabar_DWBCStabarRecord"
IDENTIFIER = re.compile(r"[A-Za-z_][A-Za-z_0-9]*\Z")
FLAGS = (
    "--ignoreCommandLineOptionsAnnotation=true --ignoreSimulationFlagsAnnotation=true "
    "--matchingAlgorithm=PFPlusExt --indexReductionMethod=dynamicStateSelection "
    "--maxSizeLinearTearing=5000 --homotopyApproach=equidistantLocal "
    "--generateDynamicJacobian=numeric --postOptModules+=cseBinary "
    "-d=execstat,initialization,disableStartCalc,-NLSanalyticJacobian,-LSanalyticJacobian"
)
FILTER = (
    "time|terminationStatus|accX|accY|velX|velY|yawVel|roll|sideslip|"
    "handwheelAngle|handwheelTorque|leftSteerAngle|rightSteerAngle|Fz_.*"
)


def literal(value):
    """Serialize calibration data without accepting Modelica expressions."""
    if isinstance(value, bool):
        return str(value).lower()
    if isinstance(value, (int, float)) and math.isfinite(value):
        return repr(value)
    if isinstance(value, list) and value:
        return "{" + ",".join(literal(item) for item in value) + "}"
    raise ValueError("Calibration values must be finite numbers, booleans or nonempty arrays")


def modifiers(values):
    if not isinstance(values, dict):
        raise ValueError("Record modifications must be JSON objects")
    result = []
    for key, value in sorted(values.items()):
        if not IDENTIFIER.fullmatch(key):
            raise ValueError(f"Invalid record field: {key}")
        result.append(key + (modifiers(value) if isinstance(value, dict) else "=" + literal(value)))
    return "(" + ",".join(result) + ")" if result else ""


def recipe(path):
    data = json.loads(path.read_text()) if path else {}
    if not isinstance(data, dict) or set(data) - {
        "schema_version",
        "vehicle",
        "pVehicle",
        "pInitialization",
    }:
        raise ValueError("Recipe fields: schema_version, vehicle, pVehicle, pInitialization")
    if data.get("schema_version", 1) != 1:
        raise ValueError("Unsupported recipe schema_version")
    if data.get("vehicle", VEHICLE) != VEHICLE:
        raise ValueError(
            "No conversion backend for this vehicle. The experimental backend supports " + VEHICLE
        )
    data = {
        "schema_version": 1,
        "vehicle": VEHICLE,
        "pVehicle": data.get("pVehicle", {}),
        "pInitialization": data.get("pInitialization", {}),
    }
    modifiers(data["pVehicle"])
    modifiers(data["pInitialization"])
    return data


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def run(command, directory, log, timeout=600):
    with log.open("w") as stream:
        result = subprocess.run(
            command,
            cwd=directory,
            stdout=stream,
            stderr=subprocess.STDOUT,
            timeout=timeout,
            check=False,
        )
    if result.returncode:
        raise RuntimeError(f"Command failed ({result.returncode}), see {log}")


def omc_script(directory, text, name):
    script = directory / f"{name}.mos"
    script.write_text(text)
    log = directory / f"{name}.log"
    run(["omc", script.name], directory, log)
    if "Error:" in log.read_text() or "LOG_ASSERT" in log.read_text():
        raise RuntimeError(f"Modelica generation failed, see {log}")


def load_sources(output):
    return (
        'loadModel(Modelica,{"4.1.0"});\n'
        'loadModel(VehicleInterfaces,{"2.0.2"});\n'
        f"loadFile({json.dumps(str(output / 'sources/BobLib/package.mo'))});\n"
    )


def extract(output, config):
    work = output / "extraction"
    work.mkdir()
    calibration = modifiers(config["pVehicle"])
    fits = "\n".join(
        f"  final parameter Real {axle}[64,2,6] = BobLib.Chassis.Suspension.Components.FittedActuation.fit("
        f"p.chassis.{axle}Axle.geometry,p.chassis.{axle}Axle.actuation,"
        f'p.chassis.{axle}Axle.stabilizer,-0.14,0.18,64) "Offline actuation coefficients";'
        for axle in ("front", "rear")
    )
    writes = "\n".join(
        f'        Modelica.Utilities.Streams.print(String({axle}[i,j,k],significantDigits=17),"{axle}.txt");'
        for axle in ("front", "rear")
    )
    (work / "Extract.mo").write_text(f"""model Extract
  parameter {RECORD} p{calibration} "Source vehicle calibration";
{fits}
initial algorithm
  for i in 1:64 loop
    for j in 1:2 loop
      for k in 1:6 loop
{writes}
      end for;
    end for;
  end for;
end Extract;
""")
    omc_script(
        work,
        load_sources(output) + 'loadFile("Extract.mo");\n'
        "simulate(Extract,stopTime=0);\ngetErrorString();\n",
        "extract",
    )
    maps = {}
    for axle in ("front", "rear"):
        values = [float(s) for s in (work / f"{axle}.txt").read_text().splitlines()]
        if len(values) != 768 or not all(math.isfinite(v) for v in values):
            raise RuntimeError(f"Invalid generated coefficients for {axle}")
        maps[axle] = [
            [values[12 * i + 6 * j : 12 * i + 6 * j + 6] for j in range(2)] for i in range(64)
        ]
    (output / "coefficients.json").write_text(json.dumps(maps, indent=2) + "\n")
    return maps


def generate(output, config, maps):
    models = []
    for axle in ("front", "rear"):
        models.append(f"""  model {axle.title()}Axle
    extends BobLib.Chassis.Suspension.DoubleWishboneFittedStabar(actuation(final coefficients={literal(maps[axle])}));
  end {axle.title()}Axle;""")
    calibration = modifiers(config["pVehicle"])
    initialization = modifiers(config["pInitialization"])
    bindings = ", final pVehicle" + calibration + ", final pInitialization" + initialization
    source = f"""within;
package BobLibLite
{chr(10).join(models)}
  model SourceVehicle
    extends {VEHICLE}(headless=true,driver(targetVel=15,steerStart=20){bindings});
  end SourceVehicle;
  model Vehicle
    extends SourceVehicle(
      redeclare model ChassisModel=BobLib.Chassis.IndependentCoordinates,
      chassis(
        redeclare model FrAxleModel=FrontAxle,
        redeclare model RrAxleModel=RearAxle,
        flatRoadFastPath=true));
  end Vehicle;
end BobLibLite;
"""
    (output / "BobLibLite.mo").write_text(source)


def build(output, role):
    work = output / role
    work.mkdir()
    model = "SourceVehicle" if role == "reference" else "Vehicle"
    script = load_sources(output)
    script += f"loadFile({json.dumps(str(output / 'BobLibLite.mo'))});\n"
    script += f"setCommandLineOptions({json.dumps(FLAGS)});\n"
    script += f'''buildModel(BobLibLite.{model},cflags="-O2",stopTime=2,
  numberOfIntervals=1000,tolerance=1e-9,outputFormat="csv",fileNamePrefix="candidate",
  variableFilter="{FILTER}");
getErrorString();
'''
    omc_script(work, script, "build")
    if not (work / "candidate").is_file():
        raise RuntimeError(f"Build failed, see {work / 'build.log'}")
    (work / "build.json").write_text(
        json.dumps(
            {
                "conversion_manifest": str(output / "manifest.json"),
                "generated_model_sha256": digest(output / "BobLibLite.mo"),
                "flags": FLAGS,
                "cflags": "-O2",
                "model": "BobLibLite." + model,
                "executable_sha256": digest(work / "candidate"),
            },
            indent=2,
        )
        + "\n"
    )


def validate_components(output, config, maps):
    report = {}
    limits = {
        "leftLengthError": 1e-8,
        "rightLengthError": 1e-8,
        "twistError": 1e-7,
        "leftTorqueError": 1e-3,
        "rightTorqueError": 1e-3,
        "powerError": 1e-3,
    }
    for axle in ("front", "rear"):
        work = output / ("component_" + axle)
        work.mkdir()
        calibration = modifiers(config["pVehicle"])
        (work / "Probe.mo").write_text(f"""model Probe
  extends FittedActuationReference.Probe(rear={str(axle == "rear").lower()},
    vehicle{calibration}, fitted(final coefficients={literal(maps[axle])}));
  Real powerError = referencePower-fittedPower;
end Probe;
""")
        script = load_sources(output)
        script += f"loadFile({json.dumps(str(output / 'sources/FittedActuationReference.mo'))});\n"
        script += """loadFile("Probe.mo");
simulate(Probe,stopTime=1,numberOfIntervals=1000,tolerance=1e-10,
  outputFormat="csv",variableFilter="time|.*Error");
getErrorString();
"""
        omc_script(work, script, "validate")
        with (work / "Probe_res.csv").open() as stream:
            rows = [{k: float(v) for k, v in row.items()} for row in csv.DictReader(stream)]
        valid = bool(rows) and abs(rows[-1]["time"] - 1) < 1e-12
        valid &= all(math.isfinite(v) for row in rows for v in row.values())
        errors = {k: max(abs(row[k]) for row in rows) for k in limits} if rows else {}
        valid &= bool(errors) and all(errors[k] < v for k, v in limits.items())
        report[axle] = {
            "passed": valid,
            "max_absolute_error": errors,
            "limits": limits,
            "scope": "Prescribed left travel +/-0.13 rad and right-equivalent travel +/-0.11 rad",
        }
        (output / "components.json").write_text(json.dumps(report, indent=2) + "\n")
        if not valid:
            raise RuntimeError(f"{axle} component validation failed")


def convert(config, output, repetitions):
    if output.is_relative_to(ROOT / "BobLib"):
        raise ValueError("Output must be outside the BobLib source package")
    if output.exists() and any(output.iterdir()):
        raise ValueError("Output directory must be empty")
    output.mkdir(parents=True, exist_ok=True)
    manifest = {
        "schema_version": 1,
        "backend": "fitted-actuation-v1",
        "recipe": config,
        "status": "started",
        "stage": "snapshot",
        "real_time_qualified": False,
        "model": "BobLibLite.Vehicle",
        "scope": "Massless actuation maps with existing independent-coordinate mechanics. "
        "No compact generalized dynamics backend or deadline qualification yet.",
        "envelope": {
            "left_equivalent_lower_arm_rad": [-0.14, 0.18],
            "segments": 64,
            "polynomial_degree": 5,
        },
        "libraries": {"Modelica": "4.1.0", "VehicleInterfaces": "2.0.2"},
    }

    def save(stage):
        manifest["stage"] = stage
        (output / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
        print(stage, flush=True)

    try:
        save("snapshot")
        sources = output / "sources"
        shutil.copytree(ROOT / "BobLib", sources / "BobLib")
        shutil.copy2(
            ROOT / "Tests/fixtures/FittedActuationReference.mo",
            sources / "FittedActuationReference.mo",
        )
        shutil.copy2(Path(__file__), sources)
        for name in ("compare_full_coordinate_vehicles.py", "benchmark_coordinate_runtime.py"):
            shutil.copy2(ROOT / "Tests" / name, sources)
        manifest["source_sha256"] = {
            str(p.relative_to(sources)): digest(p)
            for p in sorted(sources.rglob("*"))
            if p.is_file()
        }
        for p in sorted((sources / "BobLib").rglob("*")):
            if p.is_file() and digest(p) != digest(ROOT / p.relative_to(sources)):
                raise RuntimeError(
                    "BobLib sources changed during snapshot creation, rerun conversion"
                )
        manifest["compiler"] = subprocess.check_output(["omc", "--version"], text=True).strip()
        save("extract_maps")
        maps = extract(output, config)
        generate(output, config, maps)
        manifest["generated_sha256"] = {
            name: digest(output / name) for name in ("BobLibLite.mo", "coefficients.json")
        }
        save("validate_components")
        validate_components(output, config, maps)
        for role in ("reference", "candidate"):
            save("build_" + role)
            build(output, role)
        save("validate_trajectories")
        run(
            [
                sys.executable,
                str(sources / "compare_full_coordinate_vehicles.py"),
                str(output / "reference"),
                str(output / "candidate"),
                str(output / "validation.json"),
                "--source-root",
                str(sources),
                "--reference-executable=candidate",
                "--reference-arg=-s=gbode",
                "--reference-arg=-gbm=esdirk4",
                "--reference-arg=-tolerance=1e-9",
                "--candidate-arg=-s=gbode",
                "--candidate-arg=-gbm=esdirk4",
                "--candidate-arg=-tolerance=1e-9",
            ],
            output,
            output / "validation.log",
            timeout=1800,
        )
        validation = json.loads((output / "validation.json").read_text())
        if len(validation["cases"]) != 5 or not all(
            c["passed"] for c in validation["cases"].values()
        ):
            raise RuntimeError("Trajectory validation failed")
        save("benchmark")
        run(
            [
                sys.executable,
                str(sources / "benchmark_coordinate_runtime.py"),
                str(output / "reference"),
                str(output / "candidate"),
                str(output / "runtime.json"),
                "--reference-arg=-s=gbode",
                "--reference-arg=-gbm=esdirk4",
                "--reference-arg=-tolerance=1e-9",
                "--candidate-arg=-s=gbode",
                "--candidate-arg=-gbm=esdirk4",
                "--candidate-arg=-tolerance=1e-9",
                "--cases",
                "hold_speed",
                "steering",
                "--repetitions",
                str(repetitions),
            ],
            output,
            output / "runtime.log",
            timeout=1800,
        )
        manifest["status"] = "validated_experimental"
        manifest["artifact_sha256"] = {
            name: digest(output / name)
            for name in (
                "components.json",
                "validation.json",
                "runtime.json",
                "reference/candidate",
                "candidate/candidate",
            )
        }
        save("complete")
    except Exception as exc:
        manifest["status"] = "failed"
        manifest["error"] = str(exc)
        save(manifest["stage"])
        raise
    return manifest


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--config", type=Path, help="JSON calibration recipe, default is the shipped VehicleSim"
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("build/lite"),
        help="New artifact directory, default build/lite",
    )
    parser.add_argument(
        "--repetitions", type=int, default=3, help="Throughput repetitions per maneuver, default 3"
    )
    parser.add_argument(
        "--direct-fmu",
        action="store_true",
        help="Build the experimental driver-controlled vehicle for BobDIL on Linux x64",
    )
    parser.add_argument(
        "--low-speed-relaxation",
        action="store_true",
        help="Shorten MF52 transients below 2 m/s for direct FMU driving practice",
    )
    parser.add_argument(
        "--dae-exporter", type=Path, help="Path to an alternate export_dae_system.py"
    )
    args = parser.parse_args()
    if args.repetitions < 1:
        parser.error("repetitions must be positive")
    try:
        if args.direct_fmu:
            import build_lite_direct

            build_lite_direct.build(
                args.output,
                recipe(args.config),
                args.dae_exporter,
                low_speed_relaxation=args.low_speed_relaxation,
            )
            print("Experimental FMI 2.0 Co-Simulation archive at", args.output / "LiteDirect.fmu")
            return
        if args.low_speed_relaxation:
            parser.error("--low-speed-relaxation requires --direct-fmu")
        if args.dae_exporter:
            parser.error("--dae-exporter requires --direct-fmu")
        result = convert(recipe(args.config), args.output.resolve(), args.repetitions)
    except (ValueError, RuntimeError, OSError, subprocess.SubprocessError) as exc:
        parser.exit(1, str(exc) + "\n")
    print(result["status"] + ". Real-time qualification remains pending.")


if __name__ == "__main__":
    main()
