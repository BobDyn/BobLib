"""Freeze the complete compact Modelica vehicle and export a native DAE trial.

The exporter and its native bridge are copied into the trial and hashed.
"""

import argparse
import hashlib
import importlib.util
import json
import shutil
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def specialize_alignment(package):
    """Bind the runtime alignment only in the isolated export source tree."""
    wheels = package / "Chassis/Suspension/Tires/Wheels/PartialWheel.mo"
    record = (
        package
        / "Records/VehicleRecord/Chassis/Suspension/Templates/Tire/Templates/PartialWheelRecord.mo"
    )
    text = wheels.read_text()
    for component, sequence, angles, inverse in (
        ("toHub", "{1, 2, 3}", "{pWheel.geometry.staticGamma, 0, pWheel.geometry.staticAlpha}", ""),
        (
            "massOrientation",
            "{3, 2, 1}",
            "{-pWheel.geometry.staticAlpha, 0, -pWheel.geometry.staticGamma}",
            ",\n    inverse = true",
        ),
    ):
        old = (
            f"BobLib.Utilities.Mechanics.MultiBody.TunableFixedRotation {component}(\n"
            f"    sequence = {sequence},\n    angles = {angles})"
        )
        new = (
            f"WheelAlignment {component}(\n"
            f"    staticAlpha = pWheel.geometry.staticAlpha, staticGamma = pWheel.geometry.staticGamma{inverse})"
        )
        if text.count(old) != 1:
            raise ValueError(f"Unsupported wheel transform {component}")
        text = text.replace(old, new)
    attitude = 'Dialog(group = "Attitude")'
    params = record.read_text()
    if params.count(attitude) != 2:
        raise ValueError("Unsupported wheel calibration")
    wheels.write_text(text)
    record.write_text(params.replace(attitude, "Evaluate = false, " + attitude))


def build(
    output,
    exporter,
    geometry_cache=False,
    tabulated_geometry=False,
    symbolic_jacobian=False,
    inline_tire=False,
    constant_efficiency_gear=False,
    compact_differential_capacity=False,
    preserve_brake_band=False,
    low_speed_relaxation=False,
):
    output, exporter = Path(output).resolve(), Path(exporter).resolve()
    output.mkdir(parents=True, exist_ok=False)
    source = output / "source"
    shutil.copytree(ROOT / "BobLib", source / "BobLib")
    specialize_alignment(source / "BobLib")
    if preserve_brake_band:
        for relative, description in (
            (
                "Records/VehicleRecord/Brakes/BrakeRecord.mo",
                "Wheel-speed magnitude where braking torque reaches full sign",
            ),
            (
                "Brakes/Internal/AxleBrakes.mo",
                "Speed band over which brake torque reverses smoothly",
            ),
        ):
            path = source / "BobLib" / relative
            text = path.read_text()
            marker = '"' + description + '";'
            if '"' + description + '" annotation(Evaluate = false);' in text:
                continue
            if text.count(marker) != 1:
                raise ValueError("Unsupported brake-band declaration")
            path.write_text(
                text.replace(marker, '"' + description + '" annotation(Evaluate = false);')
            )
    if compact_differential_capacity:
        path = source / "BobLib/Drivelines/Internal/Differential1D.mo"
        text = path.read_text()
        # The direct solver projects the MSL clutch's discrete modes. Retain that
        # layout only in its frozen source and use the shared capacity function.
        clutch = "ConstantFrictionClutch clutch("
        ratio = "slidingFrictionRatio = frictionRatio"
        begin = "  driveTorque = noEvent("
        end = "\n  if limitedSlip then"
        if any(text.count(k) != 1 for k in (clutch, ratio, begin, end)):
            raise ValueError("Unsupported differential capacity equations")
        text = text.replace(clutch, "Modelica.Mechanics.Rotational.Components.Clutch clutch(")
        text = text.replace(ratio, "mu_pos = [0, frictionRatio]")
        start = text.index('  SI.Torque driveTorque "')
        text = text[:start] + text[text.index("  Modelica.Mechanics.Rotational.Components.Clutch clutch("):]
        marker = text[text.index(begin):text.index(end)]
        wrapper = """protected
  function capacityValue "Scalar DAE interface to the shared capacity law"
    input BobLib.Records.VehicleRecord.Drivelines.DifferentialRecord pDifferential "Shared differential calibration";
    input BobLib.Drivelines.Types.DifferentialArchitecture architecture "Differential architecture";
    input Modelica.Units.SI.Torque carrierTorque "Signed carrier torque";
    output Modelica.Units.SI.Torque value "Static transfer capacity";
  protected
    Real slidingRatio;
  algorithm
    (value, slidingRatio) := BobLib.Drivelines.Internal.differentialCapacity(pDifferential, architecture, carrierTorque);
    annotation(Inline = false);
  end capacityValue;
"""
        text = text.replace("protected\n", wrapper, 1)
        path.write_text(
            text.replace(
                marker, "  capacity = capacityValue(pDifferential, differentialArchitecture, T_in);"
            )
        )
    if constant_efficiency_gear:
        directory = source / "BobLib/Transmissions/Internal"
        path = directory / "FixedRatioGear.mo"
        text = path.read_text()
        marker = "Modelica.Mechanics.Rotational.Components.LossyGear gear(\n    lossTable = [0, efficiency, efficiency, 0, 0],"
        if text.count(marker) != 1:
            raise ValueError("Unsupported fixed-ratio core")
        path.write_text(
            text.replace(
                marker,
                "BobLib.Transmissions.Internal.ConstantEfficiencyGear gear(\n    efficiency = efficiency,",
            )
        )
    if inline_tire:
        path = source / "BobLib/Chassis/Suspension/Tires/MF52/Eval.mo"
        text = path.read_text()
        if text.count("  annotation(\n") != 1:
            raise ValueError("Unsupported aggregate tire annotation")
        path.write_text(text.replace("  annotation(\n", "  annotation(\n    Inline = true,\n"))
    if geometry_cache or tabulated_geometry:
        corner = (
            [
                ("interpolate_corner_geometry.py", "BobLibCornerGeometry.h"),
                ("share_interpolated_corner.py", "BobLibCornerGeometry.h"),
            ]
            if tabulated_geometry
            else [("cache_corner_basis.py", "BobLibCornerGeometry.h")]
        )
        for script, header in (
            *corner,
            ("specialize_fixed_rear_kinematics.py", "BobLibLiteKinematics.h"),
            ("cache_body_projection.py", "BobLibMovingBodies.h"),
        ):
            shutil.copy2(ROOT / "development/prototypes" / script, source / script)
            spec = importlib.util.spec_from_file_location("geometry_transform", source / script)
            transform = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(transform)
            path = source / "BobLib/Resources/Include" / header
            path.write_text(transform.transform(path.read_text()))
    (source / "Tools/native").mkdir(parents=True)
    shutil.copy2(exporter, source / "Tools/export_dae_system.py")
    for name in ("dae_bridge.c", "dae_system.py"):
        shutil.copy2(exporter.parent / "native" / name, source / "Tools/native" / name)
    for name in ("PortActuation.mo", "PortVehicle.mo"):
        shutil.copy2(ROOT / "development/prototypes" / name, source / name)
    if low_speed_relaxation:
        vehicle = source / "PortVehicle.mo"
        text = vehicle.read_text()
        marker = "      exposeWheelBearing = true, useRoadSurface = true,"
        if text.count(marker) != 4:
            raise ValueError("Expected four MF52 wheel assemblies")
        vehicle.write_text(
            text.replace(marker, "      slipModel(useLowSpeedRelaxation = true),\n" + marker)
        )
    hashes = {
        str(p.relative_to(source)): hashlib.sha256(p.read_bytes()).hexdigest()
        for p in sorted(source.rglob("*"))
        if p.is_file()
    }
    (output / "sources.json").write_text(json.dumps(hashes, indent=2) + "\n")
    spec = importlib.util.spec_from_file_location(
        "frozen_dae_exporter", source / "Tools/export_dae_system.py"
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    if symbolic_jacobian:
        module.FLAGS = module.FLAGS.replace(
            "--generateDynamicJacobian=numeric", "--generateDynamicJacobian=symbolic"
        )
    module.FLAGS += (
        " --matchingAlgorithm=PFPlusExt --indexReductionMethod=dynamicStateSelection"
        " --maxSizeLinearTearing=5000 --homotopyApproach=equidistantLocal --postOptModules+=cseBinary"
        " --preOptModules-=evaluateParameters --evaluateFinalParameters=false"
        " --evaluateProtectedParameters=false"
    )
    package = module.export_system(
        "PortVehicle.FMI",
        output / "vehicle_dae",
        load_files=[source / "PortActuation.mo", source / "PortVehicle.mo"],
        jobs=2,
        timeout=600,
        lto=True,
    )
    print(package, flush=True)
    return package


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--exporter", type=Path, required=True)
    parser.add_argument("--geometry-cache", action="store_true")
    parser.add_argument("--tabulated-geometry", action="store_true")
    parser.add_argument("--symbolic-jacobian", action="store_true")
    parser.add_argument("--inline-tire", action="store_true")
    parser.add_argument("--constant-efficiency-gear", action="store_true")
    parser.add_argument("--compact-differential-capacity", action="store_true")
    parser.add_argument("--preserve-brake-band", action="store_true")
    parser.add_argument("--low-speed-relaxation", action="store_true")
    args = parser.parse_args()
    build(**vars(args))
