#!/usr/bin/env python3
"""Build the Lite FMU, or LiteDirect for BobDIL.

The Lite FMU is VehicleFMI with the compact chassis, from the exporter that also
builds the assembled vehicle (export_fmu.py). LiteDirect is a separate, fixed
vehicle with its own solver. --direct-fmu selects it.
"""

from __future__ import annotations

import argparse
import json
import math
import re
import subprocess
from pathlib import Path

VEHICLE = "BobLib.Experiments.Standards.VehicleSim"
IDENTIFIER = re.compile(r"[A-Za-z_][A-Za-z_0-9]*\Z")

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


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--config",
        type=Path,
        help="JSON calibration recipe of LiteDirect, default is the shipped VehicleSim",
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("build/lite"),
        help="New artifact directory, default build/lite",
    )
    parser.add_argument("--jobs", type=int, default=4, help="Compiler jobs of the Lite FMU, default 4")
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
    if not args.direct_fmu:
        for name in ("config", "low_speed_relaxation", "dae_exporter"):
            if getattr(args, name):
                parser.error(f"--{name.replace('_', '-')} requires --direct-fmu")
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
        import export_fmu

        layout = export_fmu.DEFAULTS
        print(
            export_fmu.build(
                layout["front"],
                layout["rear"],
                args.output.resolve(),
                args.jobs,
                implementation="compact",
            )
        )
    except (ValueError, RuntimeError, OSError, subprocess.SubprocessError) as exc:
        parser.exit(1, str(exc) + "\n")


if __name__ == "__main__":
    main()
