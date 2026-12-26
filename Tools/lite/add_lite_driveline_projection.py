"""Research condensation for the retained scalar-inertia, outboard-brake export."""

import argparse
import ast
import hashlib
import json
import re
import shutil
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path


def build(package, output):
    package, output = package.resolve(), output.resolve()
    work = package / "_build"
    metadata = json.loads((package / "system.json").read_text())
    mechanical = metadata["mechanical_slice"]
    info = json.loads((work / "model_info.json").read_text())
    balances = {
        n: e.get("equation", [])
        for e in info["equations"]
        if e.get("section") == "residuals"
        for n in e.get("defines", [])
        if n.startswith("$DAEres")
    }
    # OMC permutes residuals within the coupled driveline when tire
    # expressions change. Match the balances and retain the friction solve order.
    block = {i: balances[f"$DAEres{i}"][0] for i in range(46, 83)}

    def unique(predicate, description):
        rows = [i for i, expression in block.items() if predicate(expression)]
        if len(rows) != 1:
            raise ValueError(f"Expected one {description} balance, got {rows}")
        return rows[0]

    for side in ("left", "right"):
        shaft = f"driveline.{side}Halfshaft"
        expected = f"{shaft}Torque + driveline.differential.T_{side}_drive - {shaft}.rotor.J * {shaft}.rotor.a"
        unique(expected.__eq__, side + " halfshaft")
    for expected in (
        "motor.rotor.flange_b.tau + motor.motor.tau_act - motor.rotor.J * motor.rotor.a",
        "driveline.diffLockTorque + driveline.differential.gearing.shaft_right.tau + driveline.differential.T_right_drive",
        "(-0.5) * driveline.differential.T_in - driveline.differential.gearing.shaft_right.tau",
    ):
        unique(expected.__eq__, expected)
    pattern = re.compile(r"2\.0 \* driveline\.diffInputRotor\.a - (\$cseb\d+)")
    carrier = pattern.fullmatch(block[unique(pattern.fullmatch, "carrier acceleration")])
    expected = "driveline.rightHalfshaft.rotor.a + driveline.leftHalfshaft.rotor.a - " + carrier[1]
    unique(expected.__eq__, "average shaft acceleration")

    def local(target, prefix=""):
        return unique(
            lambda expr: expr.startswith(prefix) and expr.endswith(" - " + target), target
        )

    gear = "transmission.gear.gear."
    diff = "driveline.differential."
    friction = [local(gear + name) for name in ("tauLossMax", "tauLossMin", "tauLoss")]
    friction.append(local(gear + "a_a", "(if " + gear + "locked"))
    friction.extend(
        local(diff + name)
        for name in (
            "capacity",
            "clutch.fn",
            "clutch.tau0",
            "clutch.tau0_max",
            "clutch.table_signs[1]",
            "clutch.mu",
            "clutch.table_signs[2]",
        )
    )
    friction.extend(
        [
            local("driveline.diffLockTorque", "(if " + diff + "locked"),
            local(diff + "clutch.a_relfric", "(if " + diff + "locked"),
        ]
    )
    if len(set(friction)) != 13:
        raise ValueError("Overlapping gear or differential balances")
    # Reuse the independently checked algebraic expressions, preserving their
    # named calibration reads rather than freezing values into generated code.
    tree = ast.parse(Path(__file__).with_name("check_lite_driveline_condensation.py").read_text())
    function = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == "condense")
    assignments = {
        n.targets[0].id: n.value
        for n in function.body
        if isinstance(n, ast.Assign) and isinstance(n.targets[0], ast.Name)
    }
    inputs = ast.literal_eval(assignments["names"])
    outputs = [ast.literal_eval(k) for k in assignments["assignments"].keys]
    outputs[outputs.index("$cseb5710")] = carrier[1]
    expressions = [ast.unparse(v) for v in assignments["assignments"].values]
    variables = {
        n.get("name"): n.attrib
        for n in ET.parse(work / "model_init.xml").findall(".//ScalarVariable")
    }
    reads = []
    for name in inputs:
        sign = 1
        visited = set()
        while variables[name].get("alias", "noAlias") != "noAlias":
            if name in visited:
                raise ValueError("Alias cycle")
            visited.add(name)
            if variables[name]["alias"] == "negatedAlias":
                sign = -sign
            name = variables[name]["aliasVariable"]
        kind = {"rSta": 0, "rDer": 0, "rAlg": 0, "rPar": 1}[variables[name]["classType"]]
        reads.append((name, kind, sign))
    code = "static int condense_driveline(double *z) {\n"
    code += " static int ready,fields[13],columns[24],output_fields[24];\n"
    code += " if(!ready) {\n"
    for i, (name, kind, _sign) in enumerate(reads):
        code += f" fields[{i}]=bob_find({json.dumps(name)},{kind});if(fields[{i}]<0)return -40;\n"
    for i, name in enumerate(outputs):
        code += f" columns[{i}]=-1;output_fields[{i}]=bob_find({json.dumps(name)},0);\n"
        code += f" for(int j=0;j<bob_nz();j++)if(!strcmp(bob_name(bob_nx()+j),{json.dumps(name)}))columns[{i}]=j;\n"
        code += f" if(columns[{i}]<0 || output_fields[{i}]<0)return -41;\n"
    code += " ready=1;\n }\n"
    local_names = (
        "jl",
        "jr",
        "jc",
        "jm",
        "gf",
        "gt",
        "left",
        "right",
        "motor",
        "loss",
        "lock",
        "mount_left",
        "mount_right",
    )
    for i, (local, (_, kind, sign)) in enumerate(zip(local_names, reads, strict=False)):
        code += f" double {local}={sign}*bob_read(fields[{i}],{kind});\n"
    code += """
 double gear=gf*gt,mass_sum=jl+jr,mass_difference=jr-jl;
 double a=mass_sum+jc+jm*gear*gear,b=.5*mass_difference,c=mass_difference,d=.5*mass_sum;
 double det=a*d-b*c,q=gear*(motor-loss)+left+right,v=right-left-2*lock;
 if(!(det>0) || !(gf>0) || !(gt>0))return -42;
 double mean=(d*q-b*v)/det,relative=(a*v-c*q)/det;
 double motor_acceleration=gear*mean;
 double differential_input=mass_sum*mean+.5*mass_difference*relative-left-right;
 double rotor_input=differential_input+jc*mean;
 double transmission_input=motor-jm*motor_acceleration;
 double transmission_output=-rotor_input/gf;
 double values[24]={EXPRESSIONS};
 for(int i=0;i<24;i++) {
   if(!isfinite(values[i]))return -43;
   z[columns[i]]=values[i];d_unused_placeholder
 }
 return 0;
}
""".replace("EXPRESSIONS", ",".join(expressions)).replace(
        "d_unused_placeholder", "d.localData[0]->realVars[output_fields[i]]=values[i];"
    )
    # Avoid shadowing the generated global DATA d.
    code = (
        code.replace("c=mass_difference,d=.5*mass_sum", "c=mass_difference,diagonal=.5*mass_sum")
        .replace("det=a*d-b*c", "det=a*diagonal-b*c")
        .replace("mean=(d*q-b*v)", "mean=(diagonal*q-b*v)")
    )
    bridge = (work / "bridge.c").read_text()
    original = re.search(r"int bob_res_electrical\(.*?\n\}", bridge, re.S)[0]
    bridge = bridge.replace(
        original, original.replace("bob_res_electrical(", "bob_res_electrical_uncondensed(", 1)
    )
    declarations = "\n".join(
        f"extern void model_eqFunction_{i}(DATA*,threadData_t*);" for i in mechanical["equations"]
    )
    calls = "\n".join(f"    model_eqFunction_{i}(&d,threadData);" for i in mechanical["equations"])
    callback = original.replace(
        "    status=bob_electrical_guess_inner(threadData,projected);",
        calls
        + "\n    status=condense_driveline(projected);\n    if(!status) status=bob_electrical_guess_inner(threadData,projected);",
    )
    source = (work / "model_16dae.c").read_text()
    start = source.index("int model_evaluateDAEResiduals(")
    end = source.index("\n}", start) + 2
    body = (
        source[start:end]
        .split("{", 1)[1]
        .replace("currentEvalStage", "(EVAL_DYNAMIC | EVAL_ALGEBRAIC)")
    )
    for index in mechanical["equations"]:
        pattern = rf"model_eqFunction_{index}\(data, threadData\);"
        if len(re.findall(pattern, body)) != 1:
            raise ValueError("Missing reusable equation")
        body = re.sub(pattern, "/* Prepared mechanical equation. */", body)
    entry = "model_evaluateCondensedDrivelineResiduals"
    specialized = "\nint " + entry + "(DATA *data, threadData_t *threadData)\n{" + body + "\n"
    callback = callback.replace(
        "si.daeModeData->evaluateDAEResiduals(&d,threadData,EVAL_DYNAMIC | EVAL_ALGEBRAIC)",
        entry + "(&d,threadData)",
    )
    shutil.copytree(package, output)
    work = output / "_build"
    (work / "model_16dae.c").write_text(source + specialized)
    (work / "bridge.c").write_text(
        bridge
        + "\n"
        + declarations
        + "\nint "
        + entry
        + "(DATA*,threadData_t*);\n"
        + code
        + callback
        + "\n"
    )
    with (output / "driveline-build.log").open("w") as log:
        subprocess.run(
            ["make", "-f", "bridge.makefile", "-j2", "bridge.so"],
            cwd=work,
            stdout=log,
            stderr=subprocess.STDOUT,
            check=True,
        )
    rows = sorted(set(block) - set(friction))
    metadata["friction_rows"] = friction
    metadata["driveline_projection"] = dict(
        targets=outputs, rows=rows, parent=str(package), scope=__doc__
    )
    metadata["electrical_predictor"]["targets"] += outputs
    metadata["electrical_predictor"]["rows"] += rows
    for name in metadata["sha256"]:
        metadata["sha256"][name] = hashlib.sha256((work / name).read_bytes()).hexdigest()
    shutil.copy2(__file__, output / Path(__file__).name)
    shutil.copy2(
        Path(__file__).with_name("check_lite_driveline_condensation.py"),
        output / "check_lite_driveline_condensation.py",
    )
    metadata["generated_source_sha256"] = {
        str(p.relative_to(output)): hashlib.sha256(p.read_bytes()).hexdigest()
        for p in sorted(output.rglob("*"))
        if p.suffix in (".c", ".h", ".py")
    }
    (output / "system.json").write_text(json.dumps(metadata, indent=2) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("package", "output"):
        parser.add_argument(name, type=Path)
    build(**vars(parser.parse_args()))
