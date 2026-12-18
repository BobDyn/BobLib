"""Analytic step response of the optional driving tire, including sideways motion."""

import shutil
import subprocess
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]


@pytest.mark.skipif(not shutil.which("omc"), reason="OpenModelica required")
def test_relaxation_rate(tmp_path):
    # Each tire starts in equilibrium. Apply a spin step and a lateral
    # velocity step together, holding the planar velocity fixed afterwards.
    cases = [
        (0.0, 0.0, 0.5, True),
        (0.0, 0.5, 0.5, True),
        (0.0, 2.0, 0.5, True),
        (-3.0, 0.2, 0.5, True),
        (0.5, 0.2, 0.9, True),
        (0.0, 0.5, 0.5, False),
    ]
    declarations, equations = [], []
    for i, (x, y, vmin, active) in enumerate(cases):
        name = f"t{i}"
        modifier = "useLowSpeedRelaxation=true," if active else ""
        declarations.append(f"""
  BobLib.Chassis.Suspension.Tires.MF52.SlipModel.TransientSlip {name}(
    {modifier} pSlip(V_min={vmin}, sigma_alpha_default=0.4));
  output Real ux{i}={name}.u;
  output Real vy{i}={name}.v;""")
        equations.append(f"""
  {name}.Vx={x};
  {name}.Vy=if time<0.1 then 0 else {y};
  {name}.R0=0.2;
  {name}.omega=({x})/0.2+(if time<0.1 then 0 else 1);
  {name}.Fz=700;
  {name}.gamma=0;""")
    (tmp_path / "Trial.mo").write_text(
        "model Trial\n"
        + "".join(declarations)
        + "\nequation\n"
        + "".join(equations)
        + "\nend Trial;\n"
    )
    script = tmp_path / "run.mos"
    script.write_text(f'''loadModel(Modelica,{{"4.1.0"}});
loadModel(VehicleInterfaces,{{"2.0.2"}});
loadFile("{ROOT}/BobLib/package.mo");
loadFile("Trial.mo");
simulate(Trial,stopTime=1,numberOfIntervals=1000,tolerance=1e-10,outputFormat="csv");
getErrorString();
''')
    result = subprocess.run(
        ["omc", script.name],
        cwd=tmp_path,
        text=True,
        timeout=90,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
    )
    csv = tmp_path / "Trial_res.csv"
    assert result.returncode == 0 and csv.exists(), result.stdout
    data = np.genfromtxt(csv, delimiter=",", names=True)
    for i, (x, y, vmin, active) in enumerate(cases):
        ratio = 1 + 80 * max(0, 1 - (x * x + y * y) / 4) ** 2 if active else 1
        for prefix, drive, length in [("ux", 0.2, 0.5), ("vy", -y, 0.4)]:
            rate = np.hypot(x, vmin) / length
            elapsed = np.maximum(0, data["time"] - 0.1)
            expected = drive / rate * (1 - np.exp(-rate * ratio * elapsed))
            np.testing.assert_allclose(data[prefix + str(i)], expected, atol=2e-8)
