"""Compile the direct solver bridge with the generated equations' optimization.

Isolated research package using O3, native CPU and LTO with contraction disabled.
No fast-math, model changes or tolerance changes.
"""

import argparse
import hashlib
import json
import shutil
import subprocess
from pathlib import Path


def build(package, output):
    package, output = package.resolve(), output.resolve()
    makefile = (package / "_build/bridge.makefile").read_text()
    if makefile.count("model_functions.o: CFLAGS +=") != 1:
        raise ValueError("Unrecognized parent compiler configuration")
    shutil.copytree(package, output)
    work = output / "_build"
    (work / "bridge.makefile").write_text(
        makefile.replace("model_functions.o: CFLAGS +=", "model_functions.o bridge.o: CFLAGS +=")
    )
    # Rebuild every object governed by the modified target-specific flags.
    for pattern in ("bridge.o", "bridge.so"):
        for path in work.glob(pattern):
            path.unlink()
    with (output / "bridge-optimization-build.log").open("w") as log:
        subprocess.run(
            ["make", "-f", "bridge.makefile", "-j2", "bridge.so"],
            cwd=work,
            stdout=log,
            stderr=subprocess.STDOUT,
            check=True,
        )
    metadata = json.loads((output / "system.json").read_text())
    metadata["direct_bridge_optimization"] = dict(
        parent=str(package),
        optimization="O3",
        native_cpu=True,
        lto=True,
        contraction=False,
        fast_math=False,
        qualified=False,
    )
    for name in metadata["sha256"]:
        metadata["sha256"][name] = hashlib.sha256((work / name).read_bytes()).hexdigest()
    shutil.copy2(__file__, output / Path(__file__).name)
    metadata["generated_source_sha256"] = {
        str(p.relative_to(output)): hashlib.sha256(p.read_bytes()).hexdigest()
        for p in output.rglob("*")
        if p.suffix in (".c", ".h", ".py")
    }
    (output / "system.json").write_text(json.dumps(metadata, indent=2) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("package", "output"):
        parser.add_argument(name, type=Path)
    build(**vars(parser.parse_args()))
