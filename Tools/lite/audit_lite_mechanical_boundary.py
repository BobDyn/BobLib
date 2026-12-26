"""Identify exact generated dependencies for a coupled wheel-stage solve.

This read-only audit reports algebraic coupling that a local solve must preserve.
It does not assume that tire load or chassis acceleration can be held constant.
"""

import argparse
import hashlib
import json
import re
import xml.etree.ElementTree as ET
from pathlib import Path


def audit(package):
    work = package / "_build"
    info = json.loads((work / "model_info.json").read_text())
    sources = "\n".join(p.read_text() for p in sorted(work.glob("model_16dae*.c")))
    equations = [dict(e) for e in info["equations"] if e.get("section") == "residuals"]
    for e in equations:
        if e["tag"] not in ("algorithm", "assign"):
            continue
        match = re.search(
            r"void model_eqFunction_"
            + str(e["eqIndex"])
            + r"\(DATA \*data, threadData_t \*threadData\)\s*\{(.*?)\n\}",
            sources,
            re.S,
        )
        if not match:
            raise ValueError(f"Missing algorithm {e['eqIndex']}")
        body = re.sub(r"(\(data->[^\n]*?\[\d+\])\) (/[*] [^*]*[*]/)", r"\1 \2)", match[1])
        assignment = r"\(data->(?:localData\[0\]->realVars|simulationInfo->daeModeData->auxiliaryVars)\[\d+\]\s*/\* (\S+) [^*]*\*/\)\s*="
        outputs = r"&\(data->(?:localData\[0\]->realVars|simulationInfo->daeModeData->auxiliaryVars)\[\d+\]\s*/\* (\S+) [^*]*\*/\)"
        e["defines"] = sorted(set(re.findall(assignment, body) + re.findall(outputs, body)))
        rhs = re.sub(outputs, "", re.sub(assignment, "=", body))
        e["uses"] = sorted(
            set(e.get("uses", []))
            | set(
                re.findall(
                    r"/\* (\S+) (?:variable|PARAM|DISCRETE|STATE[^ ]*|DAE_AUX_VAR)[^*]*\*/", rhs
                )
            )
        )
    producers = {}
    for e in equations:
        if e["tag"] == "when":
            continue
        for name in e.get("defines", []):
            if name in producers:
                raise ValueError("Ambiguous producer " + name)
            producers[name] = e
    parameter_defined = {
        n
        for e in info["equations"]
        if e.get("section") == "parameter"
        for n in e.get("defines", [])
    }
    inputs = {
        v.get("name")
        for v in ET.parse(work / "model_init.xml").findall(".//ScalarVariable")
        if v.get("causality") == "input"
    }
    alg = re.search(r"const int algIndexes\[\d+\] = \{([^}]+)\}", sources)
    algebraic_indexes = set(map(int, alg[1].split(",")))
    fast_states = sorted(
        n
        for n, v in info["variables"].items()
        if v.get("kind") == "state"
        and (
            ".slipModel." in n
            or ".hubAxis." in n
            or n.startswith("driveline.")
            or n in ("motor.rotor.phi", "motor.rotor.w")
        )
    )
    groups = {}
    for corner in range(1, 5):
        prefix = f"chassis.tire{corner}"
        targets = [prefix + ".wheelModel.inertia.a", prefix + ".Fx", prefix + ".Fy", prefix + ".Mz"]
        targets += [
            prefix + ".slipModel." + name
            for name in ("Vsx", "Vy", "Vx_abs_eff", "sigma_kappa", "sigma_alpha")
        ]
        visited, active, leaves, ordered = set(), set(), set(), []

        def visit(name, visited=visited, active=active, ordered=ordered, leaves=leaves):
            if name not in producers:
                leaves.add(name)
                return
            e = producers[name]
            index = e["eqIndex"]
            if index in visited:
                return
            if index in active:
                raise ValueError("Cyclic dependency " + name)
            if e["tag"] not in ("assign", "algorithm"):
                raise ValueError("Unsupported equation " + str(index))
            active.add(index)
            for dependency in e.get("uses", []):
                visit(dependency)
            active.remove(index)
            visited.add(index)
            ordered.append(index)

        reaction_targets = (
            [f"driveline.{side}Halfshaft.mount.t[2]"]
            if (side := {3: "left", 4: "right"}.get(corner))
            else []
        )
        for target in targets + reaction_targets:
            if target not in producers:
                raise ValueError("Missing target " + target)
            visit(target)
        unresolved = [
            n
            for n in sorted(leaves)
            if n != "time"
            and n not in parameter_defined
            and n not in inputs
            and info["variables"].get(n, {}).get("kind")
            not in ("state", "derivative", "parameter", "constant", "external object")
            and info["variables"].get(n, {}).get("index") not in algebraic_indexes
        ]
        if unresolved:
            raise ValueError("Unresolved dependencies: " + str(unresolved))
        dynamic = {
            n: info["variables"].get(n, {}).get("kind", "unknown")
            for n in sorted(leaves)
            if n not in parameter_defined
            and info["variables"].get(n, {}).get("kind")
            not in ("parameter", "constant", "external object")
        }
        dependent = set(fast_states)
        fast_equations = []
        by_index = {e["eqIndex"]: e for e in equations}
        for index in ordered:
            equation = by_index[index]
            if dependent.intersection(equation.get("uses", [])):
                fast_equations.append(index)
                dependent.update(equation.get("defines", []))
        all_ordered = ordered[:]
        visited.clear()
        active.clear()
        ordered.clear()
        for target in targets[4:]:
            visit(target)
        coefficient_fast = [i for i in ordered if i in fast_equations]
        groups[str(corner)] = dict(
            targets=targets,
            reaction_targets=reaction_targets,
            equations=all_ordered,
            fast_equations=fast_equations,
            coefficient_fast_equations=coefficient_fast,
            dynamic_leaves=dynamic,
            leaves=sorted(leaves),
        )
    return dict(
        package=str(package.resolve()),
        dependency_audit_complete=True,
        limitation="Dependency closure is structural. Numerical parity must be checked before using a generated local evaluator.",
        model_info_sha256=hashlib.sha256((work / "model_info.json").read_bytes()).hexdigest(),
        scope=__doc__,
        corners=groups,
        fast_states=fast_states,
        full_vehicle_integrated=False,
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("package", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    report = audit(args.package)
    with args.output.open("x") as stream:
        json.dump(report, stream, indent=2)
        stream.write("\n")
    for corner, group in report["corners"].items():
        print(corner, len(group["equations"]), group["dynamic_leaves"])
