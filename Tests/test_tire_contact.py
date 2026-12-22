"""The road contact of every chassis uses the car's own tire calibration."""

import re
import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize(("chassis", "ground"), [("DoubleWishbone", "ground_"), ("Compact", "ground")])
def test_road_contact_uses_the_tire_calibration(tmp_path: Path, chassis: str, ground: str) -> None:
    if shutil.which("omc") is None:
        pytest.skip("OpenModelica is not installed")
    vertical = "wheel(vertical(wheelC = {}, wheelD = {}))"
    (tmp_path / "Car.mo").write_text(
        f"""model Car
  extends BobLib.Experiments.Standards.VehicleFMI{"" if chassis == "DoubleWishbone" else chassis}(
    headless = true, pVehicle(chassis(
      frontAxle(tire({vertical.format(81000, 101)})),
      rearAxle(tire({vertical.format(123000, 202)})))));
end Car;"""
    )
    (tmp_path / "check.mos").write_text(
        f"""loadModel(Modelica, {{"4.1.0"}});
loadModel(VehicleInterfaces, {{"2.0.2"}});
loadFile("{ROOT}/BobLib/package.mo");
loadFile("{tmp_path}/Car.mo");
setCommandLineOptions("--evaluateFinalParameters=true");
writeFile("flat.mo", instantiateModel(Car));
getErrorString();"""
    )
    result = subprocess.run(
        ["omc", "check.mos"], cwd=tmp_path, capture_output=True, text=True, timeout=600, check=True
    )
    flat = (tmp_path / "flat.mo").read_text()
    assert "end Car;" in flat, result.stdout + result.stderr

    def value(name: str) -> float:
        """Follow the bindings of a parameter to a number."""
        binding = re.search(rf"parameter [^;=]*? {re.escape(name)}(?:\(.*?\))? = ([^;\"]+?)(?: \"|;)", flat)
        assert binding, name
        text = binding.group(1).strip()
        return float(text) if re.fullmatch(r"[-+.\de]+", text) else value(text)

    for corner in (1, 2, 3, 4):
        stiffness, damping = (81000, 101) if corner < 3 else (123000, 202)
        assert value(f"chassis.{ground}{corner}.c") == stiffness
        assert value(f"chassis.{ground}{corner}.d") == damping
