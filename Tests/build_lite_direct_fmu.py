"""Package a translated direct vehicle and its isolated Linux FMI 2.0 CS runtime."""

import argparse
import hashlib
import json
import math
import shutil
import subprocess
import uuid
import xml.etree.ElementTree as ET
import zipfile
from pathlib import Path

import build_lite_direct_worker

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT / "development/prototypes"
REACTIONS = [
    "transmission.transmissionMount.t[2]",
    "driveline.chassisFrame.t[2]",
    "driveline.leftHalfshaft.mount.t[2]",
    "driveline.rightHalfshaft.mount.t[2]",
]
DIL = (
    [f"chassis.chassisFrame.r_0[{i}]" for i in range(1, 4)]
    + [f"chassis.chassisFrame.R.T[{i},{j}]" for i in (1, 3) for j in range(1, 4)]
    + [f"chassis.core.velocity[{i}]" for i in range(1, 4)]
    + ["yawVel", "handwheelTorque"]
    + [f"chassis.tire{i}.wheelModel.hubAxis.w" for i in range(1, 5)]
    + [f"chassis.tire{i}.cpFrame.R.T[1,{j}]" for i in range(1, 5) for j in range(1, 4)]
    + ["handwheelAngle", "motor.w"]
    + [f"chassis.chassisReferencePosition[{i}]" for i in range(1, 4)]
)


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def inactive_parameters(variables):
    """Identify settings bound only to absent conditional components."""
    inactive = {}
    for switch, names, reason in [
        (
            "driveline.useFrontInboardBrakes",
            ["driveline.frontBrakeHalfshaft.inertia", "driveline.frontBrakeHalfshaft.stiffness"],
            "Front inboard brake shafts are absent",
        ),
        (
            "brakes.usePedal",
            ["brakes.pedalFullTravel", "brakes.pedalStiffness", "brakes.pedalDamping"],
            "This vehicle accepts a VCU brake command and has no physical pedal",
        ),
    ]:
        if variables[switch].find("Boolean").get("start") == "false":
            inactive.update({"pVehicle." + n: reason for n in names})
    # ClutchLSD uses preload and locking fractions. The two bias ratios enter
    # the separate TorqueBiasing architecture and validation assertions only.
    if variables["differentialArchitecture"].find("Integer").get("start") == "2":
        for side in ("drive", "coast"):
            inactive["pVehicle.driveline.differential." + side + "TorqueBiasRatio"] = (
                "The clutch LSD uses drive and coast locking fractions"
            )
    # The fixed-radius wheels use RoadGround for normal contact. Their separate
    # radial spring belongs to the vertical wheel variants. Rim dimensions only
    # affect the MultiBody visualizer. Neither is a driver FMU calibration.
    for axle, corners in [("frontAxle", (1, 2)), ("rearAxle", (3, 4))]:
        prefix = "pVehicle.chassis." + axle + ".tire.wheel."
        rigid = all(
            variables[f"chassis.tire{i}.useWheelCompliance"].find("Boolean").get("start") == "false"
            for i in corners
        )
        fixed = all(f"chassis.tire{i}.wheelModel.fixedRadius.L" in variables for i in corners)
        for name in variables:
            if rigid and name.startswith(prefix + "compliance."):
                inactive[name] = "Wheel-stack compliance is disabled"
            if fixed and name.startswith(prefix + "vertical."):
                inactive[name] = "Fixed-radius wheels use the RoadGround normal contact law"
            if name in (prefix + "geometry.rimWidth", prefix + "geometry.rimR0"):
                inactive[name] = "Rim dimensions only affect the wheel visualizer"
    rear = "pVehicle.chassis.rearAxle.steering.cFactor"
    if rear in variables:
        inactive[rear] = "Only the front axle has a steering rack"
    if variables["vcu.enableRegenerativeBraking"].find("Boolean").get("start") == "false":
        for field in ("regenTorqueLimit", "regenBrakeBlend"):
            inactive["pVehicle.controller." + field] = "The VCU has regenerative braking disabled"
    # The complete record remains shared with the MBD vehicle. Only expose
    # inputs to the current driving equations or the selected output set.
    for name in variables:
        if name.startswith("pVehicle.battery.SOE_table["):
            inactive[name] = "State of energy is a battery diagnostic outside the driver output set"
        elif name.startswith(
            ("pVehicle.battery.I_dis_cell_max_table[", "pVehicle.battery.I_chg_cell_max_table[")
        ) or name in ("pVehicle.battery.V_cell_min", "pVehicle.battery.V_cell_max"):
            inactive[name] = (
                "Pack current and voltage limits feed battery diagnostics only in this assembly"
            )
        elif name in {
            "pVehicle.motor." + n
            for n in (
                "Vdc_max",
                "rpm_fullLoad_ref",
                "rpm_max_cont",
                "rpm_max_peak",
                "rpm_noLoad_ref",
            )
        }:
            inactive[name] = (
                "Motor datasheet reference outside the torque and power envelope equations"
            )
        elif name.startswith(("pVehicle.motor.mountOffset[", "pVehicle.driveline.mountOffset[")):
            inactive[name] = (
                "Rigid support carries pure reaction torque with scalar rotors and outboard brakes"
            )
        elif name.startswith(("pVehicle.chassis.frontAxle.", "pVehicle.chassis.rearAxle.")):
            if name.endswith(".tire.force.setup.FZMAX"):
                inactive[name] = "Upper load reference for the tire fit"
            elif name.endswith(".tire.force.mzCombined.LVYKA"):
                inactive[name] = (
                    "The combined moment reads fyPure.LVYKA from the lateral force calibration"
                )
            elif name.endswith(".stabilizer.leftBarEnd[2]"):
                inactive[name] = (
                    "Translation along the stabilizer axis leaves the arm trajectory unchanged"
                )
    return inactive


def calibration(recipe, variables, params, inactive):
    """Expand a nested recipe to the editable scalar names in this export."""
    if recipe.get("pInitialization"):
        raise ValueError("The direct FMU does not support custom initialization records")
    result = {}

    def visit(name, value, indices=()):
        if isinstance(value, dict):
            if indices:
                raise ValueError("Arrays of records require a new export")
            for key, child in value.items():
                visit(name + "." + key, child)
        elif isinstance(value, list):
            if not value:
                raise ValueError("Empty calibration array " + name)
            for i, child in enumerate(value, 1):
                visit(name, child, indices + (i,))
            if not indices:
                expected = {key for key in params if key.startswith(name + "[")}
                if not expected or not expected.issubset(result):
                    raise ValueError("Incomplete calibration array " + name)
        else:
            if indices:
                name += "[" + ",".join(map(str, indices)) + "]"
            if name in inactive:
                # A complete bar endpoint still supplies all three coordinates.
                # Require its redundant axial component to match the source.
                if (
                    name.endswith(".stabilizer.leftBarEnd[2]")
                    and type(value) in (int, float)
                    and value == float(variables[name].find("Real").get("start"))
                ):
                    return
                raise ValueError(name + ": " + inactive[name])
            if (
                name not in params
                or not isinstance(value, (float, int))
                or isinstance(value, bool)
                or not math.isfinite(value)
            ):
                raise ValueError("Unsupported calibration " + name)
            field = variables[name].find("Real")
            if not float(field.get("min", "-inf")) <= value <= float(field.get("max", "inf")):
                raise ValueError("Out of range " + name)
            result[name] = float(value)

    visit("pVehicle", recipe.get("pVehicle", {}))
    return result


def build(
    package,
    screen,
    output,
    command_jacobian=False,
    recipe=None,
    model_sources=None,
    state_scales=None,
    low_speed_relaxation=False,
):
    package, screen, output = package.resolve(), screen.resolve(), output.resolve()
    if output.exists():
        raise FileExistsError(output)
    for parent in (ROOT / "BobLib", package, screen):
        if output.is_relative_to(parent):
            raise ValueError("Choose a separate output directory")
    root = output / "archive"
    resources = root / "resources"
    binary = root / "binaries/linux64"
    work = package / "_build"
    variables = {
        v.get("name"): v for v in ET.parse(work / "model_init.xml").findall(".//ScalarVariable")
    }
    params = ["initialVel"] + [
        n
        for n, v in variables.items()
        if n.startswith("pVehicle.")
        and v.get("isValueChangeable") == "true"
        and v.get("isProtected") != "true"
        and v.find("Real") is not None
    ]
    inactive = inactive_parameters(variables)
    params = [n for n in params if n not in inactive]
    overrides = calibration(recipe or {}, variables, params, inactive)
    output.mkdir(parents=True, exist_ok=False)
    resources.mkdir(parents=True)
    binary.mkdir(parents=True)
    config = f"#define VEHICLE_PARAMETERS 1\n#define PARAM_COUNT {len(params)}\n"
    names = ",".join(map(json.dumps, params))
    worker = output / "native"
    build_lite_direct_worker.build(
        package,
        screen,
        worker,
        DIL + REACTIONS + ["vehicleSpeed", "velX", "velY", "roll"],
        config + "static const char *param_names[PARAM_COUNT]={" + names + "};\n",
    )
    m = json.loads((worker / "worker.json").read_text())
    if m["input_names"] != ["acceleratorPedalCommand", "brakePedalCommand", "steeringAngleCommand"]:
        raise ValueError("Unexpected native command layout")
    report = json.loads((screen / "report.json").read_text())
    if (
        report["solver"] != "cvode"
        or report["rate_hz"] != 240
        or report["cvode_relative_tolerance"] != 3e-8
    ):
        raise ValueError("Unexpected solver calibration")
    if report["source_hashes"]["stepper.so"] != m["stepper_sha256"]:
        raise ValueError("Changed solver binary")
    outputs = m["raw_output_names"]
    guid = "{" + str(uuid.uuid4()) + "}"
    model = ET.Element(
        "fmiModelDescription",
        fmiVersion="2.0",
        modelName="BobLib.LiteDirect",
        guid=guid,
        generationTool="BobLib Lite Direct",
        numberOfEventIndicators="0",
        variableNamingConvention="flat",
    )
    ET.SubElement(
        model,
        "CoSimulation",
        modelIdentifier="LiteDirect",
        canHandleVariableCommunicationStepSize="true",
        canInterpolateInputs="true",
        canBeInstantiatedOnlyOncePerProcess="false",
    )
    ET.SubElement(
        model, "DefaultExperiment", startTime="0", stepSize=str(1 / 120), tolerance="3e-8"
    )
    entries = ET.SubElement(model, "ModelVariables")
    for i, name in enumerate(m["input_names"] + params + outputs):
        node = variables[name]
        kind = "input" if i < 3 else "parameter" if i < 3 + len(params) else "output"
        var = ET.SubElement(
            entries,
            "ScalarVariable",
            name=name,
            valueReference=str(i),
            causality=kind,
            variability="fixed" if kind == "parameter" else "continuous",
        )
        real = node.find("Real")
        if kind == "parameter":
            var.set("initial", "exact")
        if kind == "output":
            var.set("initial", "calculated")
        attrs = {k: real.get(k) for k in ("min", "max") if real.get(k) is not None}
        if kind != "output":
            attrs["start"] = "0" if kind == "input" else real.attrib["start"]
        if name in overrides:
            attrs["start"] = repr(overrides[name])
        ET.SubElement(var, "Real", **attrs)
    structure = ET.SubElement(model, "ModelStructure")
    for group in ("Outputs", "InitialUnknowns"):
        block = ET.SubElement(structure, group)
        for i in range(len(outputs)):
            ET.SubElement(block, "Unknown", index=str(4 + len(params) + i))
    ET.indent(model)
    ET.ElementTree(model).write(
        root / "modelDescription.xml", encoding="utf-8", xml_declaration=True
    )
    config += f'#define MODEL_GUID "{guid}"\n#define OUTPUT_BASE {3 + len(params)}\n'
    config += f"#define RESPONSE_COUNT {m['response_count']}\n#define OUTPUT_COUNT {len(outputs)}\n"
    for tag, attr, default in [
        ("defaults", "start", None),
        ("min", "min", "-INFINITY"),
        ("max", "max", "INFINITY"),
    ]:
        values = [variables[n].find("Real").get(attr, default) for n in params]
        if tag == "defaults":
            config += "static const double param_native[PARAM_COUNT]={" + ",".join(values) + "};\n"
            values = [
                repr(overrides[n]) if n in overrides else v
                for n, v in zip(params, values, strict=False)
            ]
        config += f"static const double param_{tag}[PARAM_COUNT]={{" + ",".join(values) + "};\n"
    (output / "fmu_config.h").write_text(config)
    subprocess.run(
        [
            "cc",
            "-std=c11",
            "-O3",
            "-Wall",
            "-Werror",
            "-shared",
            "-fPIC",
            "-pthread",
            "-Wl,-z,defs",
            "-I/usr/include/omc/FMI2",
            "-I" + str(output),
            str(SRC / "lite_direct_fmi.c"),
            str(SRC / "lite_worker_client.c"),
            "-lm",
            "-o",
            str(binary / "LiteDirect.so"),
        ],
        check=True,
    )
    for path in (worker / "worker", screen / "stepper.so", work / "bridge.so"):
        target = resources / path.name
        shutil.copy2(path, target)
        subprocess.run(["patchelf", "--set-rpath", "$ORIGIN", str(target)], check=True)
    if sha(screen / "stepper_config.h") != report["source_hashes"]["stepper_config.h"]:
        raise ValueError("Changed solver header")
    options = []
    if state_scales:
        states = sorted(
            (node for node in variables.values() if node.get("classType") == "rSta"),
            key=lambda node: int(node.get("classIndex")),
        )
        names = [node.get("name") for node in states]
        if (
            len(names) != report["states"]
            or set(state_scales) - set(names)
            or any(not math.isfinite(v) or v <= 0 for v in state_scales.values())
        ):
            raise ValueError("Invalid solver state scales")
        options = [
            "-DCVODE_STATE_SCALES={" + ",".join(str(state_scales.get(n, 0.1)) for n in names) + "}"
        ]
        velocity = [names.index(f"chassis.core.velocity[{i}]") for i in range(1, 4)]
        options.append("-DCVODE_BODY_VELOCITY={" + ",".join(map(str, velocity)) + "}")
        if low_speed_relaxation:
            options.append("-DCVODE_SPIN_YAW=" + str(names.index("chassis.core.omega[3]")))
    subprocess.run(
        [
            "cc",
            "-std=c11",
            "-O3",
            "-march=native",
            "-ffp-contract=off",
            "-shared",
            "-fPIC",
            *options,
            f"-DCVODE_COMMAND_JACOBIAN={int(command_jacobian)}",
            "-I" + str(screen),
            str(SRC / "lite_direct_cvode.c"),
            "-L" + str(resources),
            "-l:bridge.so",
            "-Wl,-rpath,$ORIGIN",
            "-Wl,-z,defs",
            "-lm",
            "-lsundials_cvode",
            "-lsundials_nvecserial",
            "-lsundials_sunmatrixdense",
            "-lsundials_sunlinsoldense",
            "-lsundials_core",
            "-lmpi",
            "-o",
            str(resources / "stepper.so"),
        ],
        check=True,
    )
    for name in ("model_init.xml", "model_info.json", "model_JacLSJac1.bin"):
        shutil.copy2(work / name, resources / name)
    dependencies = subprocess.check_output(["ldd", str(worker / "worker")], text=True)
    for line in dependencies.splitlines():
        parts = line.split()
        if (
            len(parts) > 2
            and parts[1] == "=>"
            and ("/omc/" in parts[2] or parts[0].startswith("libsundials_"))
        ):
            shutil.copy2(parts[2], resources / parts[0])
    manifest = dict(
        guid=guid,
        backend="direct-fmu",
        qualified=False,
        low_speed_relaxation=low_speed_relaxation,
        inactive_parameters=inactive,
        recipe_calibration=overrides,
        command_jacobian=command_jacobian,
        scope="Flat road EV with outboard brakes, scalar rotor inertias and clutch LSD",
        model_sources_sha256=model_sources,
        state_scales=state_scales,
        maximum_interval=1 / 120,
        spin_braking_scale=50 if low_speed_relaxation and state_scales else None,
        braking_scale=(50 if low_speed_relaxation else 10) if state_scales else None,
        nonlinear_convergence_coefficient=0.3,
        source_sha256={
            p.name: sha(p)
            for p in (
                Path(__file__),
                Path(build_lite_direct_worker.__file__),
                SRC / "lite_direct_worker.c",
                SRC / "lite_direct_cvode.c",
                SRC / "lite_clutch.h",
                SRC / "lite_worker_client.c",
                SRC / "lite_direct_fmi.c",
                screen / "stepper_config.h",
                package / "system.json",
            )
        },
        packaged_sha256={str(p.relative_to(root)): sha(p) for p in root.rglob("*") if p.is_file()},
    )
    (resources / "boblib-build.json").write_text(json.dumps(manifest, indent=2) + "\n")
    archive = output / "LiteDirect.fmu"
    with zipfile.ZipFile(archive, "x", zipfile.ZIP_DEFLATED) as z:
        for path in sorted(root.rglob("*")):
            if path.is_file():
                z.write(path, path.relative_to(root))
    from fmpy.validation import validate_fmu

    issues = validate_fmu(str(archive))
    result = dict(
        calibration=overrides,
        command_jacobian=command_jacobian,
        archive_sha256=sha(archive),
        guid=guid,
        parameters=len(params),
        outputs=len(outputs),
        model_sha256=m["bridge_sha256"],
        stepper_sha256=sha(resources / "stepper.so"),
        schema_issues=issues,
        platform="linux64 native CPU, system glibc, MPI, BLAS and LAPACK",
        qualified=False,
    )
    (output / "build.json").write_text(json.dumps(result, indent=2) + "\n")
    print(result)
    if issues:
        raise RuntimeError("FMI validation failed")
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ("package", "screen", "output"):
        parser.add_argument(key, type=Path)
    parser.add_argument("--command-jacobian", type=int, choices=range(5), default=0)
    build(**vars(parser.parse_args()))
