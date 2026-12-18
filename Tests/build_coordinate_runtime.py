"""Build a source-snapshotted assembled or independent-coordinate vehicle."""

import argparse
import hashlib
import json
import shutil
import subprocess
from pathlib import Path

MODEL = '''model CandidateVehicle
  extends BobLib.Experiments.Standards.VehicleSim(
    headless=true, driver(targetVel=15,steerStart=20),
    redeclare BobLib.Chassis.IndependentCoordinates chassis(
      redeclare record ChassisRecord=VehicleRecord.ChassisRecord,
      pChassis=pVehicle.chassis,
      chassisReferencePosition=pInitialization.chassisReferencePosition,
      chassisReferenceAngles=pInitialization.chassisReferenceAngles,
      fixInitialSuspensionAngles=true,
      initialFrontLeftLowerArmAngle=pInitialization.frontLeftLowerArmAngle,
      initialFrontRightLowerArmAngle=pInitialization.frontRightLowerArmAngle,
      initialRearLeftLowerArmAngle=pInitialization.rearLeftLowerArmAngle,
      initialRearRightLowerArmAngle=pInitialization.rearRightLowerArmAngle));
end CandidateVehicle;
'''


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--source-root", type=Path, default=Path(__file__).resolve().parents[1],
                        help="Checkout whose BobLib package will be copied into the build")
    parser.add_argument("--implementation", choices=("assembled", "independent"), default="independent")
    parser.add_argument("--jacobian", choices=("none", "numeric", "symbolic"), default="numeric")
    parser.add_argument("--dae", action="store_true")
    parser.add_argument("--analytic-systems", action="store_true")
    parser.add_argument("--no-cse", action="store_true")
    parser.add_argument("--no-wrap", action="store_true")
    parser.add_argument("--flat-road", action="store_true",
                        help="Use the exact horizontal-road projection specialization")
    parser.add_argument("--inline-implicit", action="store_true",
                        help="Generate OpenModelica's symbolic implicit Euler step")
    parser.add_argument("--profile", action="store_true",
                        help="Instrument function and equation-block timing")
    args = parser.parse_args()
    root = args.source_root.resolve()
    if not (root / "BobLib/package.mo").is_file():
        parser.error("Source root must contain BobLib/package.mo")
    directory = args.directory.resolve()
    if directory == root / "BobLib" or (root / "BobLib") in directory.parents:
        parser.error("Build directory must be outside the source package")
    directory.mkdir(parents=True, exist_ok=True)
    if any(directory.iterdir()):
        raise SystemExit("Build directory must be empty to preserve artifact identity")
    shutil.copytree(root/"BobLib", directory/"BobLib")
    digest = hashlib.sha256()
    for path in sorted((directory/"BobLib").rglob("*")):
        if path.is_file():
            digest.update(str(path.relative_to(directory)).encode())
            digest.update(path.read_bytes())
    flags = ["--matchingAlgorithm=PFPlusExt", "--indexReductionMethod=dynamicStateSelection",
             "--maxSizeLinearTearing=5000", "--homotopyApproach=equidistantLocal",
             f"--generateDynamicJacobian={args.jacobian}"]
    flags.append("--postOptModules-=cseBinary" if args.no_cse
                 else "--postOptModules+=cseBinary")
    if args.no_wrap:
        flags.append("--postOptModules-=wrapFunctionCalls")
    systems = "NLSanalyticJacobian,LSanalyticJacobian" if args.analytic_systems else "-NLSanalyticJacobian,-LSanalyticJacobian"
    flags.append("-d=execstat,initialization,disableStartCalc," + systems)
    if args.dae:
        flags.append("--daeMode")
    if args.inline_implicit:
        flags.append("--symSolver=impEuler")
    if args.profile:
        flags.append("--profiling=blocks")
    model = MODEL.replace("pChassis=pVehicle.chassis,",
                          "pChassis=pVehicle.chassis, flatRoadFastPath=true,") if args.flat_road else MODEL
    if args.implementation == "assembled":
        model = model.replace("BobLib.Chassis.IndependentCoordinates", "BobLib.Chassis.DoubleWishbone")
    (directory/"CandidateVehicle.mo").write_text(model)
    (directory/"build.mos").write_text('''loadModel(Modelica,{"4.1.0"});
loadModel(VehicleInterfaces,{"2.0.2"});
loadFile("BobLib/package.mo");
loadFile("CandidateVehicle.mo");getErrorString();
setCommandLineOptions("''' + " ".join(flags) + '''");
buildModel(CandidateVehicle,cflags="-O3",stopTime=2,numberOfIntervals=1000,
  tolerance=1e-8,outputFormat="csv",fileNamePrefix="candidate",
  variableFilter="time|terminationStatus|accX|accY|velX|velY|yawVel|roll|sideslip|handwheelAngle|handwheelTorque|leftSteerAngle|rightSteerAngle|Fz_.*");
getErrorString();
''')
    metadata = {"library_sha256": digest.hexdigest(), "flags": flags,
                "flat_road": args.flat_road,
                "implementation": args.implementation,
                "wrapper_sha256": hashlib.sha256(model.encode()).hexdigest(),
                "compiler": subprocess.check_output(["omc", "--version"], text=True).strip()}
    with (directory/"build.log").open("w") as log:
        result = subprocess.run(["omc", "build.mos"], cwd=directory, stdout=log,
                                stderr=subprocess.STDOUT, timeout=600, check=False)
    metadata["returncode"] = result.returncode
    metadata["built"] = result.returncode == 0 and (directory/"candidate").is_file() and "Error:" not in (directory/"build.log").read_text()
    if metadata["built"]:
        metadata["executable_sha256"] = hashlib.sha256((directory/"candidate").read_bytes()).hexdigest()
    (directory/"build.json").write_text(json.dumps(metadata, indent=2) + "\n")
    if not metadata["built"]:
        raise SystemExit(f"Build failed, see {directory}/build.log")


if __name__ == "__main__":
    main()
