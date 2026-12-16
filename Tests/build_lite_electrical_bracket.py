"""Give the existing bracketed electrical solve enough iterations to converge.

The current law, bracket, stopping tolerance and interpolation are unchanged.
This isolated experiment tests robustness and timing before production use.
"""

import argparse
import hashlib
import json
import re
import shutil
import subprocess
from pathlib import Path


def build(package, output):
    package, output = package.resolve(), output.resolve()
    source = (package / "_build/bridge.c").read_text()
    body = re.search(r"static int bob_electrical_guess_inner\(.*?\n\}", source, re.S)[0]
    old = "for(int iteration=0;iteration<64;iteration++)"
    if body.count(old) != 1 or "if(fabs(fc)<1e-7) return 0;" not in body:
        raise ValueError("Unrecognized electrical root solver")
    source = source.replace(body, body.replace(old, old.replace("<64", "<160")), 1)
    shutil.copytree(package, output)
    work = output / "_build"
    (work / "bridge.c").write_text(source)
    with (output / "electrical-bracket-build.log").open("w") as log:
        subprocess.run(
            ["make", "-f", "bridge.makefile", "-j2", "bridge.so"],
            cwd=work,
            stdout=log,
            stderr=subprocess.STDOUT,
            check=True,
        )
    metadata = json.loads((output / "system.json").read_text())
    metadata["electrical_bracket_iterations"] = dict(
        parent=str(package),
        maximum=160,
        previous_maximum=64,
        residual_tolerance=1e-7,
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
