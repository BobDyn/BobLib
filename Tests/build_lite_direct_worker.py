"""Build a native process-isolation prototype from a validated solver screen.

This is a local research executable, not a portable FMU distribution.
"""

import argparse
import hashlib
import json
import shutil
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import lite_dae_outputs


def build(package, screen, output, extra_outputs=(), config=None):
    package, screen, output = package.resolve(), screen.resolve(), output.resolve()
    report = json.loads((screen / "report.json").read_text())
    if Path(report["package"]).resolve() != package or not report["completed"]:
        raise ValueError("Screen does not identify this completed native candidate")
    metadata = json.loads((package / "system.json").read_text())
    for name, digest in metadata["sha256"].items():
        if hashlib.sha256((package / "_build" / name).read_bytes()).hexdigest() != digest:
            raise ValueError("Package changed: " + name)
    nodes = {
        v.get("name"): v.attrib
        for v in ET.parse(package / "_build/model_init.xml").findall(".//ScalarVariable")
    }
    inputs = sorted(
        (v for v in nodes.values() if v.get("causality") == "input"),
        key=lambda v: int(v["inputIndex"]),
    )
    names, signs, kinds = [], [], []
    raw_names = list(dict.fromkeys((*lite_dae_outputs.RAW_NAMES, *extra_outputs)))
    for original in raw_names:
        name, sign, seen = original, 1, set()
        while nodes[name].get("alias", "noAlias") != "noAlias":
            if name in seen:
                raise ValueError("Alias cycle")
            seen.add(name)
            if nodes[name]["alias"] == "negatedAlias":
                sign = -sign
            name = nodes[name]["aliasVariable"]
        names.append(name)
        signs.append(sign)
        kinds.append({"rSta": 0, "rDer": 0, "rAlg": 0, "rPar": 1}[nodes[name]["classType"]])
    nx, nz = report["states"], report["algebraics"]
    count = 3 + 2 * nx + nz + len(names)
    output.mkdir(parents=True, exist_ok=False)
    source = Path(__file__).resolve().parents[1] / "development/prototypes/lite_direct_worker.c"
    shutil.copy2(source, output / source.name)
    header = f"#define NX {nx}\n#define NZ {nz}\n#define OUTPUT_COUNT {len(names)}\n#define RESPONSE_COUNT {count}\n"
    header += (
        "static const char*input_names[3]={"
        + ",".join(json.dumps(v["name"]) for v in inputs)
        + "};\n"
    )
    header += (
        "static const char*output_names[OUTPUT_COUNT]={" + ",".join(map(json.dumps, names)) + "};\n"
    )
    for label, values in (("output_signs", signs), ("output_kinds", kinds)):
        header += f"static const int {label}[OUTPUT_COUNT]={{" + ",".join(map(str, values)) + "};\n"
    if config:
        header += config
    (output / "worker_config.h").write_text(header)
    command = [
        "cc",
        "-std=c11",
        "-O3",
        "-ffp-contract=off",
        str(output / source.name),
        "-L" + str(screen),
        "-l:stepper.so",
        "-L" + str(package / "_build"),
        "-l:bridge.so",
        "-Wl,-rpath," + str(screen),
        "-Wl,-rpath," + str(package / "_build"),
        "-lm",
        "-o",
        str(output / "worker"),
    ]
    with (output / "build.log").open("w") as log:
        subprocess.run(command, stdout=log, stderr=subprocess.STDOUT, check=True)
    result = dict(
        scope=__doc__,
        protocol=1,
        package=str(package),
        screen=str(screen),
        states=nx,
        algebraics=nz,
        input_names=[v["name"] for v in inputs],
        raw_output_names=raw_names,
        response_count=count,
        response_layout=[
            "status",
            "time",
            "compute_seconds",
            f"x[{nx}]",
            f"dx[{nx}]",
            f"z[{nz}]",
            f"raw[{len(names)}]",
        ],
        portable=False,
        fmu_qualified=False,
        source_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
        executable_sha256=hashlib.sha256((output / "worker").read_bytes()).hexdigest(),
        bridge_sha256=hashlib.sha256((package / "_build/bridge.so").read_bytes()).hexdigest(),
        stepper_sha256=hashlib.sha256((screen / "stepper.so").read_bytes()).hexdigest(),
    )
    (output / "worker.json").write_text(json.dumps(result, indent=2) + "\n")
    shutil.copy2(__file__, output / Path(__file__).name)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("package", "screen", "output"):
        parser.add_argument(name, type=Path)
    build(**vars(parser.parse_args()))
