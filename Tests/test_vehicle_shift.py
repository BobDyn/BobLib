"""The assembled vehicle must send the live reduction to the VCU without BobSim."""
import csv
import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]


@pytest.mark.skipif(not shutil.which("omc"), reason="OpenModelica is required")
def test_rolling_upshift_tracks_axle_torque(tmp_path):
    (tmp_path / "Shift.mo").write_text("""\
model Shift
  extends BobLib.Experiments.Standards.VehicleSim(
    initialVel = 15, driver(targetVel = 19),
    redeclare BobLib.Transmissions.SpeedScheduledTransmission transmission(
      pTransmission = pVehicle.transmission,
      axleReduction = pVehicle.driveline.inputRatio,
      pSchedule(gearRatios = {1.2, 1}, upshiftSpeeds = {15.2}, downshiftSpeeds = {13},
        wheelRadius = pVehicle.chassis.rearAxle.tire.wheel.geometry.R0)));
  output Real expectedRatio = transmission.appliedRatio*pVehicle.driveline.inputRatio;
end Shift;
""")
    (tmp_path / "shift.mos").write_text(f"""\
loadModel(Modelica, {{"4.1.0"}});
loadModel(VehicleInterfaces, {{"2.0.2"}});
loadFile("{ROOT}/BobLib/package.mo");
loadFile("Shift.mo");
setCommandLineOptions("--matchingAlgorithm=PFPlusExt --indexReductionMethod=dynamicStateSelection -d=initialization,NLSanalyticJacobian,disableStartCalc --maxSizeLinearTearing=5000 --generateDynamicJacobian=none --homotopyApproach=equidistantLocal");
buildModel(Shift, stopTime=0.8, numberOfIntervals=400, tolerance=1e-6, outputFormat="csv",
  variableFilter="time|expectedRatio|vcu.activeDriveRatio|vcu.driveTorqueCmd|vcu.motorTorqueRequest.y|transmission.selectedGear|transmission.scheduler.vehicleSpeed");
getErrorString();
""")
    build = subprocess.run(["omc", "--numProcs=1", "shift.mos"], cwd=tmp_path,
                           text=True, capture_output=True, timeout=600, check=True)
    assert (tmp_path / "Shift").is_file(), build.stdout + build.stderr
    subprocess.run([str(tmp_path / "Shift"), "-emit_protected"], cwd=tmp_path,
                   timeout=120, check=True)
    with (tmp_path / "Shift_res.csv").open() as stream:
        rows = list(csv.DictReader(stream))
    assert float(rows[-1]["time"]) >= 0.8
    assert float(rows[0]["transmission.selectedGear"]) == 1
    assert float(rows[-1]["transmission.selectedGear"]) == 2
    start, end = (float(row["expectedRatio"]) for row in (rows[0], rows[-1]))
    assert start > 1.1 * end
    loaded_shift = False
    for row in rows:
        ratio = float(row["expectedRatio"])
        axle = float(row["vcu.driveTorqueCmd"])
        assert float(row["vcu.activeDriveRatio"]) == pytest.approx(ratio)
        assert float(row["vcu.motorTorqueRequest.y"]) == pytest.approx(axle / ratio)
        if end * 1.02 < ratio < start * 0.98 and abs(axle) > 1:
            loaded_shift = True
    assert loaded_shift


@pytest.mark.skipif(not shutil.which("omc"), reason="OpenModelica is required")
def test_replacement_controller_inherits_vehicle_bindings(tmp_path):
    """A controller can implement the bus contract without extending the stock VCU."""
    (tmp_path / "Replacement.mo").write_text("""\
model Replacement
  extends BobLib.Controllers.Interfaces.Base;
  BobLib.Controllers.VCU implementation(pVCU=pVCU, activeDriveRatio=activeDriveRatio);
equation
  connect(controlBus, implementation.controlBus);
end Replacement;
model Standalone
  extends BobLib.Experiments.Standards.VehicleSim(redeclare Replacement vcu);
end Standalone;
model Exported
  extends BobLib.Experiments.Standards.VehicleFMI(redeclare Replacement vcu);
end Exported;
""")
    (tmp_path / "replacement.mos").write_text(f"""\
loadModel(Modelica, {{"4.1.0"}});
loadModel(VehicleInterfaces, {{"2.0.2"}});
loadFile("{ROOT}/BobLib/package.mo");
loadFile("Replacement.mo");
writeFile("Standalone.txt", instantiateModel(Standalone));
getErrorString();
writeFile("Exported.txt", instantiateModel(Exported));
getErrorString();
""")
    run = subprocess.run(["omc", "replacement.mos"], cwd=tmp_path,
                         text=True, capture_output=True, timeout=180, check=True)

    def binding(flat, name):
        return flat.split(f" {name} = ", 1)[1].split('"', 1)[0].strip()

    for model in ("Standalone", "Exported"):
        flat = (tmp_path / f"{model}.txt").read_text()
        assert flat, run.stdout + run.stderr
        # The standalone template evaluates the vehicle record during translation.
        # The FMU keeps the calibration as a parameter expression.
        assert binding(flat, "vcu.pVCU.finalDriveRatio") in (
            "pVehicle.controller.finalDriveRatio", binding(flat, "pVehicle.controller.finalDriveRatio")
        )
        assert "transmission.ratioMultiplier" in binding(flat, "vcu.activeDriveRatio")
