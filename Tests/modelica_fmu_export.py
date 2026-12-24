#!/usr/bin/env python3
from __future__ import annotations

import argparse
import contextlib
import hashlib
import importlib.util
import json
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import zipfile
from pathlib import Path


def _load_runtime():
    """Load fmu_runtime from this checkout.

    BobSim and lhre load this file by its path, and one process can load the
    exporters of several checkouts. A plain import would give all of them the
    runtime of the first one.
    """
    path = Path(__file__).resolve().parents[1] / "Tools/fmu_runtime.py"
    name = "boblib_fmu_runtime_" + hashlib.sha256(str(path).encode()).hexdigest()[:16]
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module  # dataclasses look their module up here
    spec.loader.exec_module(module)
    return module


fmu_runtime = _load_runtime()

MODELICA_VERSION = "4.1.0"
VEHICLE_INTERFACES_VERSION = "2.0.2"
OMC_COMMAND_LINE_OPTIONS = (
    "--matchingAlgorithm=PFPlusExt "
    "--indexReductionMethod=dynamicStateSelection "
    "-d=initialization,NLSanalyticJacobian,disableStartCalc "
    "--maxSizeLinearTearing=5000 "
    "--generateDynamicJacobian=none"
)
# Without a solver flag, the co-simulation FMU integrates with explicit Euler
# at the communication step.
FMI_COMMAND_LINE_OPTIONS = "--fmiFlags=s:cvode"
FMU_NAME = "VehicleFMI"
LITE_FMU_NAME = "VehicleFMICompact"


def export_model(name: str) -> str:
    """The standard FMI vehicle ``name`` for batch runs: no MultiBody animation geometry."""
    return (
        f"model {name} "
        f"extends BobLib.Experiments.Standards.{name}(headless = true); "
        f"end {name};"
    )


EXPORT_MODEL = export_model(FMU_NAME)
DEFAULT_TIMEOUT_S = 3600
def default_package_root() -> Path:
    cwd = Path.cwd()
    candidates = [
        cwd / "BobLib",
        cwd / "_0_Utils/external/BobLib/BobLib",
    ]
    for candidate in candidates:
        if (candidate / "package.mo").is_file():
            return candidate
    raise FileNotFoundError(
        "Could not locate BobLib/package.mo. Pass --package-root explicitly."
    )


def render_mos(package_root: Path, work_dir: Path, name: str, model: str) -> str:
    model_string = model.replace("\\", "\\\\").replace('"', '\\"')
    return f"""
clear();
setCommandLineOptions("{OMC_COMMAND_LINE_OPTIONS}");
setCommandLineOptions("{FMI_COMMAND_LINE_OPTIONS}");
loadModel(Modelica, {{"{MODELICA_VERSION}"}});
loadModel(VehicleInterfaces, {{"{VEHICLE_INTERFACES_VERSION}"}});
loadFile("{package_root.as_posix()}/package.mo");
loadString("{model_string}");
cd("{work_dir.as_posix()}");
writeFile("compiler.txt", getCompiler());
buildModelFMU(
  {name},
  version="2.0",
  fmuType="me_cs",
  fileNamePrefix="{name}",
  platforms=fill("", 0));
getErrorString();
""".strip() + "\n"


def _kill_process_group(process: subprocess.Popen[str]) -> None:
    # macOS reports EPERM when every process left in the group is a zombie.
    with contextlib.suppress(ProcessLookupError, PermissionError):
        os.killpg(process.pid, signal.SIGKILL)


def run_command(command: list[str], *, cwd: Path, timeout_s: int) -> str:
    # In its own session, the command and every job it starts (make, the
    # compilers) share one process group, so a timeout can stop all of them.
    with subprocess.Popen(
        command,
        cwd=cwd,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        start_new_session=True,
    ) as process:
        try:
            output, _ = process.communicate(timeout=timeout_s)
        except subprocess.TimeoutExpired as exc:
            _kill_process_group(process)
            try:
                output, _ = process.communicate(timeout=10)
            except subprocess.TimeoutExpired as drain:
                # A process outside the group still holds the pipe.
                process.wait()
                output = drain.output or ""
                if isinstance(output, bytes):
                    output = output.decode("utf-8", errors="replace")
            raise RuntimeError(
                f"{' '.join(command)} timed out after {timeout_s} seconds:\n{output}"
            ) from exc
        except BaseException:
            # For example Ctrl+C, which the new session no longer receives.
            _kill_process_group(process)
            process.wait()
            raise
    if process.returncode != 0:
        raise RuntimeError(f"{' '.join(command)} failed:\n{output}")
    return output


def zip_fmu(unpacked: Path, fmu_path: Path) -> None:
    # zipfile stores the files that symlinks such as libsundials_cvode.so.5
    # point to. CMake's create_fmu target stores the links themselves, which
    # importers that unzip with Python cannot load.
    fmu_path.parent.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(
        fmu_path, "w", zipfile.ZIP_DEFLATED, strict_timestamps=False
    ) as archive:
        for path in sorted(unpacked.rglob("*")):
            if path.is_file():
                archive.write(path, path.relative_to(unpacked).as_posix())


def export_fmu(
    package_root: Path,
    output_dir: Path,
    *,
    timeout_s: int,
    name: str = FMU_NAME,
    model: str = EXPORT_MODEL,
) -> Path:
    """Export the top-level Modelica class ``name``, defined by ``model``, to output_dir."""
    if os.name == "nt":
        # On Windows, buildModelFMU compiles with OpenModelica's own MSYS
        # toolchain, which this export does not set up.
        raise RuntimeError("The FMU export does not support Windows yet")
    omc = shutil.which("omc")
    if omc is None:
        raise RuntimeError("OpenModelica omc is not installed")
    cmake = shutil.which("cmake")
    if cmake is None:
        raise RuntimeError("CMake is not installed")

    with tempfile.TemporaryDirectory(prefix="boblib_fmu_export_") as raw_dir:
        work_dir = Path(raw_dir)
        mos_path = work_dir / "export.mos"
        mos_path.write_text(render_mos(package_root, work_dir, name, model), encoding="utf-8")
        output = run_command([omc, str(mos_path)], cwd=work_dir, timeout_s=timeout_s)
        # omc exits 0 when a script call fails, so check what it wrote instead.
        source_fmu = work_dir / f"{name}.fmu"
        compiler_file = work_dir / "compiler.txt"
        for path in (source_fmu, compiler_file):
            if not path.is_file():
                raise RuntimeError(f"omc did not write {path}:\n{output}")
        compiler = compiler_file.read_text(encoding="utf-8").strip()

        # OpenModelica writes a source FMU with a CMake project. Configuring it and
        # building its install target puts the binaries into the unpacked FMU;
        # buildModelFMU runs the same two steps on Linux.
        unpacked = work_dir / "unpacked"
        with zipfile.ZipFile(source_fmu) as archive:
            archive.extractall(unpacked)
        flags_file = unpacked / "resources" / f"{name}_flags.json"
        flags = json.loads(flags_file.read_text(encoding="utf-8")) if flags_file.is_file() else {}
        if flags.get("s") != "cvode":
            raise RuntimeError(f"omc did not apply {FMI_COMMAND_LINE_OPTIONS}:\n{output}")
        fmu_runtime.prepare_sources(unpacked / "sources", name, package_root.parent)
        build_dir = work_dir / "build"
        run_command(
            [
                cmake,
                "-S",
                str(unpacked / "sources"),
                "-B",
                str(build_dir),
                f"-DCMAKE_C_COMPILER={compiler}",
            ],
            cwd=work_dir,
            timeout_s=timeout_s,
        )
        run_command(
            [
                cmake,
                "--build",
                str(build_dir),
                "--parallel",
                str(os.cpu_count() or 1),
                "--target",
                "install",
            ],
            cwd=work_dir,
            timeout_s=timeout_s,
        )
        built_fmu = work_dir / "compiled" / f"{name}.fmu"
        zip_fmu(unpacked, built_fmu)

        output_dir.mkdir(parents=True, exist_ok=True)
        fmu_path = output_dir / f"{name}.fmu"
        shutil.copyfile(built_fmu, fmu_path)
    return fmu_path


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Export BobLib.Experiments.Standards.VehicleFMI as an FMI 2.0 FMU."
    )
    parser.add_argument(
        "--package-root",
        type=Path,
        default=None,
        help="Path to the BobLib package directory containing package.mo.",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=Path("build"),
        help="Directory that receives VehicleFMI.fmu.",
    )
    parser.add_argument(
        "--timeout-s",
        type=int,
        default=DEFAULT_TIMEOUT_S,
        help="Timeout in seconds for each OpenModelica and CMake step.",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    package_root = args.package_root or default_package_root()
    package_root = package_root.resolve()

    if not (package_root / "package.mo").is_file():
        raise FileNotFoundError(f"package.mo not found under {package_root}")

    fmu_path = export_fmu(package_root, args.output_dir.resolve(), timeout_s=args.timeout_s)
    print(f"Wrote {fmu_path}")


if __name__ == "__main__":
    main()
