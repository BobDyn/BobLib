#!/usr/bin/env python3
"""Extend a generated vehicle wrapper with a world-vertical yaw fixture."""

from __future__ import annotations

import argparse
import hashlib
import json
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "Tools"))
from export_dae_system import export_system


def add_yaw_fixture(source, base_model):
    if not re.fullmatch(r"[A-Za-z_]\w*", base_model):
        raise ValueError("Use a simple generated wrapper class name")
    name = "BobLibYawMomentResearch"
    if (
        len(re.findall(rf"\bmodel\s+{base_model}\b", source)) != 1
        or source.count(f"end {base_model};") != 1
    ):
        raise ValueError("Expected one complete generated wrapper model")
    source = re.sub(rf"\b{base_model}\b", name, source)
    return source.replace(
        f"end {name};",
        """  Modelica.Blocks.Interfaces.RealInput yawHoldingTorque(unit="N.m")
    "Applied torque about world vertical; opposite is the yaw-moment demand";
  Modelica.Mechanics.MultiBody.Forces.WorldTorque yawFixture(
    animation=false,
    resolveInFrame=Modelica.Mechanics.MultiBody.Types.ResolveInFrameB.world);
equation
  yawFixture.torque = {0, 0, yawHoldingTorque};
  connect(yawFixture.frame_b, chassis.chassisFrame);
end BobLibYawMomentResearch;""",
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("base_source", type=Path)
    parser.add_argument("base_model")
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    source = args.base_source.read_text()
    export_system(
        "BobLibYawMomentResearch",
        args.output,
        source=add_yaw_fixture(source, args.base_model),
        jobs=2,
        lto=True,
    )
    path = args.output / "system.json"
    metadata = json.loads(path.read_text())
    metadata["base_wrapper_sha256"] = hashlib.sha256(source.encode()).hexdigest()
    metadata["yaw_fixture"] = (
        "Pure torque resolved in world frame, attached at chassisFrame; positive world Z"
    )
    path.write_text(json.dumps(metadata, indent=2) + "\n")


if __name__ == "__main__":
    main()
