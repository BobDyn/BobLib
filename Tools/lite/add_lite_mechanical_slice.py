"""Expose generated wheel acceleration and MF52 force equations for local solves."""

import argparse
import hashlib
import json
import re
import shutil
import subprocess
from pathlib import Path

from audit_lite_mechanical_boundary import audit


def build(package, output):
    package, output = package.resolve(), output.resolve()
    report = audit(package)
    work = package / "_build"
    sources = "\n".join(p.read_text() for p in sorted(work.glob("model_16dae*.c")))
    ordered = list(dict.fromkeys(i for c in report["corners"].values() for i in c["equations"]))
    targets = [n for c in report["corners"].values() for n in c["targets"]]
    references = []
    for target in targets:
        matches = set(
            re.findall(r"\(data->[^()\n]+/\* " + re.escape(target) + r" [^*]*\*/\)", sources)
        )
        if len(matches) != 1:
            raise ValueError("Ambiguous target storage " + target)
        references.append(matches.pop().replace("data->", "(&d)->"))
    declarations = "\n".join(
        f"extern void model_eqFunction_{i}(DATA*,threadData_t*);" for i in ordered
    )
    reader = (
        "void bob_mechanical_read(double *out) {\n"
        + "".join(f"  out[{i}]={v};\n" for i, v in enumerate(references))
        + "}\n"
    )
    fast = list(dict.fromkeys(i for c in report["corners"].values() for i in c["fast_equations"]))
    fast_setters = []
    for i, name in enumerate(report["fast_states"]):
        matches = set(
            re.findall(r"\(data->[^()\n]+/\* " + re.escape(name) + r" [^*]*\*/\)", sources)
        )
        if len(matches) != 1:
            raise ValueError("Ambiguous fast state " + name)
        fast_setters.append(f"  {matches.pop().replace('data->', '(&d)->')}=x[{i}];")
    inner = (
        "int bob_mechanical_fast(const double*x,double*r) {\n"
        + "\n".join(fast_setters)
        + """
  int status=-1;
  BOB_TRY_TOP()
    threadData->localRoots[LOCAL_ROOT_SIMULATION_DATA]=&d;
"""
        + "\n".join(f"model_eqFunction_{i}(&d,threadData);" for i in fast)
        + """
    status=0;
  BOB_CATCH_TOP(return -1);
  bob_mechanical_read(r);
  return status;
}
"""
    )
    coefficient_fast = list(
        dict.fromkeys(
            i for c in report["corners"].values() for i in c["coefficient_fast_equations"]
        )
    )
    coefficient_inner = inner.replace(
        "bob_mechanical_fast(", "bob_mechanical_coefficients_fast(", 1
    )
    for index in set(fast) - set(coefficient_fast):
        coefficient_inner = coefficient_inner.replace(
            f"model_eqFunction_{index}(&d,threadData);", ""
        )
    original = (work / "bridge.c").read_text()
    callback = re.search(r"int bob_res\(.*?\n\}", original, re.S)[0].replace(
        "bob_res(", "bob_mechanical_slice(", 1
    )
    evaluate = (
        "status=si.daeModeData->evaluateDAEResiduals(&d,threadData,EVAL_DYNAMIC | EVAL_ALGEBRAIC);"
    )
    assert callback.count(evaluate) == 1
    callback = callback.replace(
        evaluate,
        "\n".join(f"model_eqFunction_{i}(&d,threadData);" for i in ordered) + "\n    status=0;",
    )
    callback = callback.replace(
        "memcpy(r,si.daeModeData->residualVars,bob_nr()*sizeof(double));", "bob_mechanical_read(r);"
    )
    shutil.copytree(package, output)
    work = output / "_build"
    (work / "bridge.c").write_text(
        original + "\n" + declarations + "\n" + reader + callback + "\n" + inner + coefficient_inner
    )
    with (output / "mechanical-build.log").open("w") as log:
        subprocess.run(
            ["make", "-f", "bridge.makefile", "-j2", "bridge.so"],
            cwd=work,
            stdout=log,
            stderr=subprocess.STDOUT,
            check=True,
        )
    metadata = json.loads((output / "system.json").read_text())
    metadata["mechanical_slice"] = dict(
        targets=targets,
        equations=ordered,
        fast_equations=fast,
        fast_states=report["fast_states"],
        audit=report,
    )
    for name in metadata["sha256"]:
        metadata["sha256"][name] = hashlib.sha256((work / name).read_bytes()).hexdigest()
    for name in ("add_lite_mechanical_slice.py", "audit_lite_mechanical_boundary.py"):
        shutil.copy2(Path(__file__).with_name(name), output / name)
    metadata["generated_source_sha256"] = {
        str(p.relative_to(output)): hashlib.sha256(p.read_bytes()).hexdigest()
        for p in sorted(output.rglob("*"))
        if p.suffix in (".c", ".h", ".py")
    }
    (output / "system.json").write_text(json.dumps(metadata, indent=2) + "\n")
    print(
        json.dumps(
            dict(
                equations=len(ordered),
                outputs=len(targets),
                fast_equations=len(fast),
                coefficient_fast_equations=len(coefficient_fast),
            )
        )
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("package", "output"):
        parser.add_argument(name, type=Path)
    build(**vars(parser.parse_args()))
