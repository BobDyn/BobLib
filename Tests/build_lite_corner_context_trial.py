"""Build an isolated exact corner-query cache experiment from a frozen package."""

import argparse
import hashlib
import importlib.util
import json
import shutil
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def build(package, header, output):
    package, header, output = package.resolve(), header.resolve(), output.resolve()
    prototype = ROOT / "development/prototypes/cache_corner_context_queries.py"
    spec = importlib.util.spec_from_file_location("context_queries", prototype)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    transformed = module.transform(header.read_text())
    shutil.copytree(package, output)
    work = output / "_build"
    (work / "BobLibCornerGeometry.h").write_text(transformed)
    # Force all translation units to see the same context layout and local header.
    includes = work / "model_includes.h"
    source = includes.read_text()
    expected = '#include "BobLibCornerGeometry.h"'
    if source.count(expected) != 1:
        raise ValueError("Unrecognized generated corner header include")
    includes.write_text(
        source.replace(expected, '#include "' + str(work / "BobLibCornerGeometry.h") + '"')
    )
    for path in work.glob("*.o"):
        path.unlink()
    with (output / "context-build.log").open("w") as stream:
        subprocess.run(
            ["make", "-f", "bridge.makefile", "-j2", "bridge.so"],
            cwd=work,
            stdout=stream,
            stderr=subprocess.STDOUT,
            check=True,
        )
    shutil.copy2(__file__, output / Path(__file__).name)
    shutil.copy2(prototype, output / prototype.name)
    metadata = json.loads((output / "system.json").read_text())
    metadata["corner_query_cache"] = dict(
        slots=8,
        parent=str(package),
        source_header=str(header),
        source_header_sha256=hashlib.sha256(header.read_bytes()).hexdigest(),
        parent_metadata_sha256=hashlib.sha256((package / "system.json").read_bytes()).hexdigest(),
        scope=__doc__,
    )
    for name in metadata["sha256"]:
        metadata["sha256"][name] = hashlib.sha256((work / name).read_bytes()).hexdigest()
    metadata["generated_source_sha256"] = {
        str(p.relative_to(output)): hashlib.sha256(p.read_bytes()).hexdigest()
        for p in sorted(output.rglob("*"))
        if p.suffix in (".c", ".h", ".py")
    }
    (output / "system.json").write_text(json.dumps(metadata, indent=2) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("package", "header", "output"):
        parser.add_argument(name, type=Path)
    build(**vars(parser.parse_args()))
