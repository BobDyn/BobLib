"""Rebuild the supported direct EV from BobLib and the BobLib DAE exporter."""

import hashlib
import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
LITE = Path(__file__).resolve().parent / "lite"
DEFAULT_EXPORTER = ROOT / "Tools/export_dae_system.py"

# One radian per second near zero speed for the spinning elements. The solver
# multiplies these scales by its relative tolerance to form absolute tolerances.
ROTATION_SCALES = {f"chassis.tire{i}.wheelModel.hubAxis.w": 1.0 for i in range(1, 5)}
ROTATION_SCALES.update({"motor.rotor.w": 1.0, "driveline.differential.clutch.w_rel": 1.0})


def screen(package, output):
    """Generate the solver layout from this translation and exercise a launch."""
    import screen_native_lite_dae

    result = screen_native_lite_dae.run(
        package,
        output,
        duration=2,
        rate=240,
        accelerator=0.3,
        brake=0,
        steering=0,
        overrides={"initialVel": 0.0},
        solver="cvode",
        native_cpu=True,
        localize_clutch=True,
        localize_shaft=True,
        increment_unknowns=True,
        eliminate_electrical=True,
        direct_rhs=True,
        cvode_tolerance=3e-8,
        cvode_jacobian_frequency=500,
        cvode_reuse_evaluations=True,
        cvode_fast_sliding_roots=True,
        cvode_root_slice=True,
    )
    if not result["completed"] or (result["states"], result["algebraics"]) != (49, 72):
        raise ValueError("Unsupported direct vehicle layout or incomplete launch")


def translate(work, exporter, low_speed_relaxation=False):
    """Keep each intermediate build available for inspecting compiler failures."""
    model = work / "model"
    header = model / "source/BobLib/Resources/Include/BobLibCornerGeometry.h"
    stages = [
        (
            "model",
            "build_lite_dae_trial",
            [
                model,
                "--exporter",
                exporter,
                "--tabulated-geometry",
                "--constant-efficiency-gear",
                "--compact-differential-capacity",
                "--preserve-brake-band",
            ],
        ),
        (
            "optimized",
            "optimize_lite_dae_trial",
            [
                model / "vehicle_dae",
                work / "optimized",
                "--direct-kernels",
                "--direct-motor",
                "--native-cpu",
            ],
        ),
        ("electrical", "add_lite_electrical_slice", [work / "optimized", work / "electrical"]),
        (
            "corner",
            "build_lite_corner_context_trial",
            [work / "electrical", header, work / "corner"],
        ),
    ]
    if low_speed_relaxation:
        stages[0][2].append("--low-speed-relaxation")
    previous = work / "corner"
    for name, script in [
        ("mechanical", "add_lite_mechanical_slice"),
        ("driveline", "add_lite_driveline_projection"),
        ("chassis", "add_lite_chassis_projection"),
        ("rhs", "build_lite_direct_rhs"),
        ("bracket", "build_lite_electrical_bracket"),
        ("bridge", "build_lite_direct_bridge_optimized"),
        ("direct", "build_lite_direct_driveline3"),
    ]:
        stages.append((name, script, [previous, work / name]))
        previous = work / name
    for i, (name, script, args) in enumerate(stages, 1):
        print(f"Building direct vehicle ({i}/{len(stages)}) {name}", flush=True)
        subprocess.run([sys.executable, LITE / (script + ".py"), *args], check=True)
    return previous


def build(output, config, exporter=None, *, low_speed_relaxation=False):
    sys.path.insert(0, str(LITE))
    from build_lite_direct_fmu import build as package_direct

    exporter = (exporter or DEFAULT_EXPORTER).resolve()
    for path in (
        exporter,
        exporter.parent / "native/dae_bridge.c",
        exporter.parent / "native/dae_system.py",
    ):
        if not path.is_file():
            raise ValueError(f"Missing BobLib DAE export source {path}. Set LITE_DAE_EXPORTER.")
    output = output.resolve()
    if output.exists() or output.is_relative_to(ROOT / "BobLib"):
        raise ValueError("Choose a new output directory outside BobLib")
    if config.get("pInitialization"):
        raise ValueError("The direct FMU does not support custom initialization records")
    work = output.with_name(output.name + ".native")
    work.mkdir(parents=True, exist_ok=False)
    package = translate(work, exporter, low_speed_relaxation)
    screen(package, work / "launch")
    sources = json.loads((work / "model/sources.json").read_text())
    sources = {k: v for k, v in sources.items() if "__pycache__" not in k}
    sources["Tools/build_lite_direct.py"] = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    return package_direct(
        package,
        work / "launch",
        output,
        command_jacobian=3,
        recipe=config,
        model_sources=sources,
        state_scales=ROTATION_SCALES,
        low_speed_relaxation=low_speed_relaxation,
    )
