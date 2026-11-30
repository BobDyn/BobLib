"""Build explicit, source-locked experimental OpenModelica runtime corrections.

This developer tool never installs a library or changes the caller's environment.
Use the resulting library only with the matching compiler/runtime installation.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import shutil
import subprocess
import sys
from pathlib import Path

PATCHES = Path(__file__).with_name("patches")


def digest(path: Path) -> str:
    """Return the SHA-256 identity of a source or runtime file."""
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def prepare_source(solver: str, source: Path, output: Path) -> dict:
    """Apply a reviewed patch to an exact source revision in a new directory.

    Parameters
    ----------
    solver : str
        IDA or CVODE policy name, in lower case.
    source : Path
        Unmodified OpenModelica solver C source.
    output : Path
        New build directory; existing directories are rejected.

    Returns
    -------
    dict
        Source, patch and policy identities for the build manifest.
    """
    catalog = json.loads((PATCHES / "manifest.json").read_text())
    policy = catalog["policies"][solver]
    if digest(source) != policy["source_sha256"]:
        raise ValueError("Unsupported runtime source; review the correction for this compiler revision")
    output.mkdir(parents=True, exist_ok=False)
    target = output / f"{solver}_solver.c"
    shutil.copyfile(source, target)
    patch = PATCHES / policy["patch"]
    result = subprocess.run(
        ["patch", "--batch", "--fuzz=0", "-p1", "-i", str(patch.resolve())],
        cwd=output, text=True, capture_output=True, check=True,
    )
    (output / "patch.log").write_text(result.stdout + result.stderr)
    if digest(target) != policy["patched_sha256"]:
        raise ValueError("Patched runtime identity differs from the reviewed candidate")
    return {
        "schema_version": 1, "qualification": catalog["qualification"],
        "solver": solver, "omc_version": catalog["omc_version"],
        "source_sha256": digest(source), "patched_sha256": digest(target),
        "patch_sha256": digest(patch),
    }


def build(solver: str, source: Path, output: Path, prefix: Path, compiler: str) -> dict:
    """Compile an isolated Linux runtime adapter and record its dependencies.

    Parameters
    ----------
    solver : str
        Lower-case solver policy name.
    source : Path
        Matching upstream solver source file.
    output : Path
        New output directory.
    prefix : Path
        Installation containing bin/omc, include/omc and lib/omc.
    compiler : str
        C compiler executable.

    Returns
    -------
    dict
        Build provenance and output identity. Successful compilation alone does
        not qualify a solver policy for a vehicle study.
    """
    if sys.platform != "linux":
        raise RuntimeError("Experimental runtime corrections currently support Linux only")
    prefix, output = prefix.resolve(), output.resolve()
    version = subprocess.check_output([str(prefix / "bin/omc"), "--version"], text=True).strip()
    expected = json.loads((PATCHES / "manifest.json").read_text())["omc_version"]
    if version != expected:
        raise ValueError(f"Unsupported OpenModelica installation: {version}; expected {expected}")
    record = prepare_source(solver, source, output)
    record["installation"] = prefix.as_posix()
    record["compiler_version"] = subprocess.check_output([compiler, "--version"], text=True)
    include = prefix / "include/omc"
    libraries = prefix / "lib/omc"
    # Installed public headers omit this generated build-configuration header.
    (output / "omc_config.h").write_text("#define WITH_SUNDIALS 1\n")
    library = output / f"{solver}_solver.so"
    command = [compiler, "-shared", "-fPIC", "-O2"]
    for directory in (output, include / "c", include / "c/simulation/solver",
                      include / "sundials", include / "suitesparse", include):
        command.append(f"-I{directory}")
    command += [str(output / f"{solver}_solver.c"), "-o", str(library),
                f"-L{libraries}", "-lSimulationRuntimeC", "-lOpenModelicaRuntimeC", "-lomcgc", "-lm"]
    record["command"] = command
    record["runtime_sha256"] = {
        name: digest(libraries / name)
        for name in ("libSimulationRuntimeC.so", "libOpenModelicaRuntimeC.so", "libomcgc.so")
    }
    result = subprocess.run(command, text=True, capture_output=True)
    (output / "build.log").write_text(result.stdout + result.stderr)
    record["status"] = "built" if result.returncode == 0 else "failed"
    if result.returncode == 0:
        record.update(library=library.as_posix(), library_sha256=digest(library))
    (output / "manifest.json").write_text(json.dumps(record, indent=2) + "\n")
    result.check_returncode()
    return record


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("solver", choices=("ida", "cvode"))
    parser.add_argument("--source", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--omc-prefix", type=Path, default=Path("/usr"))
    parser.add_argument("--cc", default="cc")
    args = parser.parse_args()
    print(json.dumps(build(args.solver, args.source, args.output, args.omc_prefix, args.cc), indent=2))


if __name__ == "__main__":
    main()
