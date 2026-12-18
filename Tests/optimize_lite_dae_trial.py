"""Apply guarded generated-code specializations to a copied native DAE package.

Source Modelica and calibration storage are unchanged. The scalar layout is
checked before generated initialization runs. Unsupported generated shapes fail
explicitly. This remains a research build, with every generated source hashed.
"""

import argparse
import hashlib
import importlib.util
import json
import shutil
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def optimize(
    package,
    output,
    direct_kernels=False,
    direct_motor=False,
    flatten_residual=False,
    native_cpu=False,
):
    package, output = Path(package).resolve(), Path(output).resolve()
    shutil.copytree(package, output)
    work = output / "_build"
    scripts = output / "_transforms"
    scripts.mkdir()
    modules = {}
    for name in (
        "specialize_scalar_indices",
        "direct_table_interpolation",
        "specialize_polynomial_access",
        "cache_parameter_assertions",
        "direct_vehicle_kernels",
        "direct_motor_interpolation",
    ):
        path = scripts / (name + ".py")
        shutil.copy2(ROOT / "development/prototypes" / path.name, path)
        spec = importlib.util.spec_from_file_location(name, path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        modules[name] = module
    counts = dict(
        scalar_files=0,
        tables=0,
        assertion_caches=0,
        polynomials=0,
        direct_kernels=0,
        direct_motor=0,
    )
    for path in work.glob("model*.c"):
        original = path.read_text()
        source = modules["specialize_scalar_indices"].transform(original)
        counts["scalar_files"] += source != original
        if "model_16dae" in path.name:
            if direct_kernels:
                source, count = modules["direct_vehicle_kernels"].transform(source)
                counts["direct_kernels"] += count
            if (
                "omc_BobLib_Utilities_Math_interpolateFixed(" in source
                and "index_alloc_real_array(" in source
            ):
                source, count = modules["direct_table_interpolation"].transform(source)
                counts["tables"] += count
            try:
                source, count = modules["cache_parameter_assertions"].transform(source)
                counts["assertion_caches"] += count
            except ValueError as error:
                if str(error) != "No parameter-only assertions found":
                    raise
        if path.name == "model_functions.c":
            source = modules["specialize_polynomial_access"].specialize(source)
            counts["polynomials"] += 1
            if direct_motor:
                source = modules["direct_motor_interpolation"].transform(source)
                counts["direct_motor"] += 1
        path.write_text(source)
    if direct_kernels and counts["direct_kernels"] != 2:
        raise ValueError("Expected exactly two supported vehicle kernels")
    if flatten_residual:
        path = work / "model_16dae.c"
        text = path.read_text()
        marker = "int model_evaluateDAEResiduals(DATA *data, threadData_t *threadData, int currentEvalStage)"
        if text.count(marker) != 1:
            raise ValueError("Unsupported residual function signature")
        path.write_text(text.replace(marker, "__attribute__((flatten))\n" + marker))
    counts["flatten_residual"] = flatten_residual
    if native_cpu:
        path = work / "bridge.makefile"
        text = path.read_text()
        if text.count(" -O2 ") != 2:
            raise ValueError("Unsupported bridge optimization flags")
        path.write_text(text.replace(" -O2 ", " -O3 -march=native "))
    bridge = work / "bridge.c"
    source = bridge.read_text()
    marker = "    if (!status) status=initialization("
    if source.count(marker) != 1:
        raise ValueError("Unsupported bridge initialization")
    guard = ""
    for index, count in modules["specialize_scalar_indices"].MAPS.items():
        guard += (
            f"    if (!status) for(size_t i=0;i<=md.{count};i++)\n"
            f"      if(si.{index}[i]!=i) return -30;\n"
        )
    bridge.write_text(source.replace(marker, guard + marker))
    with (output / "optimization-build.log").open("w") as log:
        subprocess.run(
            ["make", "-f", "bridge.makefile", "-j2", "bridge.so"],
            cwd=work,
            stdout=log,
            stderr=subprocess.STDOUT,
            check=True,
        )
    metadata = json.loads((output / "system.json").read_text())
    metadata["generated_optimizations"] = counts
    metadata["native_cpu_optimization"] = native_cpu
    if native_cpu:
        metadata["compiler_target_options"] = subprocess.check_output(
            ["cc", "-march=native", "-Q", "--help=target"], text=True
        )
    metadata["parent_package"] = str(package)
    metadata["parent_metadata_sha256"] = hashlib.sha256(
        (package / "system.json").read_bytes()
    ).hexdigest()
    for name in metadata["sha256"]:
        metadata["sha256"][name] = hashlib.sha256((work / name).read_bytes()).hexdigest()
    metadata["generated_source_sha256"] = {
        str(p.relative_to(output)): hashlib.sha256(p.read_bytes()).hexdigest()
        for p in sorted(output.rglob("*"))
        if p.suffix in (".c", ".h", ".py")
    }
    (output / "system.json").write_text(json.dumps(metadata, indent=2) + "\n")
    print(counts)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("package", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--direct-kernels", action="store_true")
    parser.add_argument("--direct-motor", action="store_true")
    parser.add_argument("--flatten-residual", action="store_true")
    parser.add_argument("--native-cpu", action="store_true")
    optimize(**vars(parser.parse_args()))
