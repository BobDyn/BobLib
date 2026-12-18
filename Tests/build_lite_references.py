"""Regenerate continuous reference traces from the same frozen source as a direct FMU."""

import argparse
import hashlib
import json
import subprocess
from pathlib import Path

from lite_reference import CASES
from run_lite_dae_reference import run


def build(model, work):
    """Compile the pre-projection equations and exercise all four ramp inputs."""
    source = model.resolve() / "source"
    hashes = json.loads((model / "sources.json").read_text())
    for name, digest in hashes.items():
        if hashlib.sha256((source / name).read_bytes()).hexdigest() != digest:
            raise ValueError(f"Changed reference source {name}")
    work.mkdir(exist_ok=False, parents=True)
    files = ("BobLib/package.mo", "PortActuation.mo", "PortVehicle.mo")
    commands = ['loadModel(Modelica,{"4.1.0"});', 'loadModel(VehicleInterfaces,{"2.0.2"});']
    commands.extend(f"loadFile({json.dumps(str(source / f))});" for f in files)
    commands.extend(
        [
            'setCommandLineOptions("--numProcs=2 --matchingAlgorithm=PFPlusExt --indexReductionMethod=dynamicStateSelection --maxSizeLinearTearing=5000 --homotopyApproach=equidistantLocal --postOptModules+=cseBinary --preOptModules-=evaluateParameters --evaluateFinalParameters=false --evaluateProtectedParameters=false --ignoreCommandLineOptionsAnnotation=true --ignoreSimulationFlagsAnnotation=true --generateDynamicJacobian=numeric -d=-NLSanalyticJacobian,-LSanalyticJacobian");',
            'buildModel(PortVehicle.FMI,fileNamePrefix="Reference",stopTime=2,numberOfIntervals=2400,tolerance=1e-10,method="dassl",outputFormat="csv",variableFilter=".*",cflags="-O2");',
            "getErrorString();",
        ]
    )
    (work / "build.mos").write_text("\n".join(commands) + "\n")
    with (work / "build.log").open("w") as log:
        subprocess.run(
            ["omc", "build.mos"],
            cwd=work,
            stdout=log,
            stderr=subprocess.STDOUT,
            timeout=900,
            check=True,
        )
    if not (work / "Reference").is_file():
        raise RuntimeError(f"Compilation failed, see {work}/build.log")
    for name, duration, a, b, s, reference, overrides in CASES:
        result = run(
            work,
            work / reference,
            duration=duration,
            accelerator=a,
            brake=b,
            steering=s,
            overrides=overrides,
        )
        if not result["completed"]:
            raise RuntimeError(f"Incomplete reference {name}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("model", type=Path)
    parser.add_argument("work", type=Path)
    build(**vars(parser.parse_args()))
