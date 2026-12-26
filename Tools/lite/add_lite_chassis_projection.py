"""Eliminate the frozen chassis mass and steering-reaction block directly."""

import argparse
import hashlib
import json
import re
import shutil
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

from check_lite_chassis_condensation import BODIES, TARGETS


def build(package, output):
    package = package.resolve()
    output = output.resolve()
    work = package / "_build"
    xml = {v.get("name"): v for v in ET.parse(work / "model_init.xml").findall(".//ScalarVariable")}
    flags = [v for n, v in xml.items() if n.endswith("includeRotorEffects")]
    if not flags or any(
        v.find("Boolean") is None or v.find("Boolean").get("start") != "false" for v in flags
    ):
        raise ValueError("Scalar rotor configuration required")
    groups = {
        "mass": [f"chassis.core.massMatrix[{i},{j}]" for i in range(1, 13) for j in range(1, 13)],
        "bias": [f"chassis.core.bias[{i}]" for i in range(1, 13)],
        "force": [f"chassis.core.force[{b},{i}]" for b in BODIES for i in range(1, 4)],
        "moment": [f"chassis.core.moment[{b},{i}]" for b in BODIES for i in range(1, 4)],
        "position": [f"chassis.core.data.position[{b},{i}]" for b in BODIES for i in range(1, 4)],
        "linear": [
            f"chassis.core.data.linearJacobian[{b},{i},{j}]"
            for b in BODIES
            for i in range(1, 4)
            for j in range(1, 7)
        ],
        "angular": [
            f"chassis.core.data.angularJacobian[{b},{i},{j}]"
            for b in BODIES
            for i in range(1, 4)
            for j in range(1, 7)
        ],
        "extra": [
            "chassis.steeringGear.ratio",
            "chassis.core.rackAcceleration",
            "chassis.chassisFrame.t[1]",
        ],
        "generalized": [f"chassis.core.generalizedForce[{i}]" for i in range(1, 6)],
    }
    names = sum(groups.values(), [])
    reads = []
    for name in names:
        sign = 1
        seen = set()
        while xml[name].get("alias", "noAlias") != "noAlias":
            if name in seen:
                raise ValueError("Alias cycle")
            seen.add(name)
            if xml[name].get("alias") == "negatedAlias":
                sign = -sign
            name = xml[name].get("aliasVariable")
        kind = {"rSta": 0, "rDer": 0, "rAlg": 0, "rPar": 1}[xml[name].get("classType")]
        reads.append((name, kind, sign))
    code = "static int condense_chassis(double *z) {\n"
    code += f" static int ready,fields[{len(names)}],columns[21],outputs[21];\n if(!ready) {{\n"
    for i, (name, kind, _sign) in enumerate(reads):
        code += f" fields[{i}]=bob_find({json.dumps(name)},{kind});if(fields[{i}]<0)return -85;\n"
    for i, name in enumerate(TARGETS):
        code += f" columns[{i}]=-1;outputs[{i}]=bob_find({json.dumps(name)},0);\n"
        code += f" for(int j=0;j<bob_nz();j++)if(!strcmp(bob_name(bob_nx()+j),{json.dumps(name)}))columns[{i}]=j;\n"
        code += f" if(columns[{i}]<0||outputs[{i}]<0)return -86;\n"
    code += " ready=1;\n }\n"
    offset = 0
    for group, group_names in groups.items():
        code += (
            f" double {group}[{len(group_names)}]={{"
            + ",".join(
                f"{sign}*bob_read(fields[{i}],{kind})"
                for i, (_, kind, sign) in enumerate(
                    reads[offset : offset + len(group_names)], offset
                )
            )
            + "};\n"
        )
        offset += len(group_names)
    code += """
 double gear=extra[0],rack_acceleration=extra[1],mount=extra[2];
 if(fabs(gear)<1e-12)return -87;
 for(int j=0;j<6;j++)if(fabs(angular[j])>1e-12)return -88;
 moment[0]=mount;
 double external[12]={0};
 for(int b=0;b<5;b++)for(int i=0;i<3;i++) {
   external[i]+=force[3*b+i];
   int j=(i+1)%3,k=(i+2)%3;
   external[3+i]+=position[3*b+j]*force[3*b+k]-position[3*b+k]*force[3*b+j]+moment[3*b+i];
   for(int q=0;q<6;q++)external[6+q]+=linear[(3*b+i)*6+q]*force[3*b+i]+angular[(3*b+i)*6+q]*moment[3*b+i];
 }
 double a[121],acceleration[11];
 for(int i=0;i<11;i++) {
   acceleration[i]=(i>=6?generalized[i-6]:0)+external[i]-bias[i]-mass[12*i+11]*rack_acceleration;
   for(int j=0;j<11;j++)a[11*i+j]=mass[12*i+j]-(i==3?mass[132+j]/gear:0);
 }
 acceleration[3]+=(mass[143]*rack_acceleration+bias[11]-external[11])/gear;
 for(int k=0;k<11;k++) {
   int p=k;for(int i=k+1;i<11;i++)if(fabs(a[11*i+k])>fabs(a[11*p+k]))p=i;
   if(fabs(a[11*p+k])<1e-14)return -89;
   if(p!=k) {double t=acceleration[p];acceleration[p]=acceleration[k];acceleration[k]=t;for(int j=k;j<11;j++){t=a[11*p+j];a[11*p+j]=a[11*k+j];a[11*k+j]=t;}}
   for(int i=k+1;i<11;i++){double v=a[11*i+k]/a[11*k+k];for(int j=k+1;j<11;j++)a[11*i+j]-=v*a[11*k+j];acceleration[i]-=v*acceleration[k];}
 }
 for(int i=10;i>=0;i--){for(int j=i+1;j<11;j++)acceleration[i]-=a[11*i+j]*acceleration[j];acceleration[i]/=a[11*i+i];}
 double rack_force=mass[143]*rack_acceleration+bias[11]-external[11];
 for(int j=0;j<11;j++)rack_force+=mass[132+j]*acceleration[j];
 double handwheel=-rack_force/gear;external[3]+=rack_force/gear;
 double values[21];memcpy(values,acceleration,sizeof(acceleration));
 values[11]=external[3];for(int i=0;i<6;i++)values[12+i]=external[6+i];
 values[18]=mount-handwheel;values[19]=rack_force;values[20]=handwheel;
 for(int i=0;i<21;i++){if(!isfinite(values[i]))return -90;z[columns[i]]=values[i];d.localData[0]->realVars[outputs[i]]=values[i];}
 return 0;
}
"""
    info = json.loads((work / "model_info.json").read_text())
    equations = {e["eqIndex"]: e for e in info["equations"] if e.get("section") == "residuals"}
    sources = "\n".join(p.read_text() for p in sorted(work.glob("model_16dae*.c")))
    main = (work / "model_16dae.c").read_text()
    start = main.index("int model_evaluateDAEResiduals(")
    end = main.index("\n}", start) + 2
    ordered = list(
        map(int, re.findall(r"model_eqFunction_(\d+)\(data, threadData\);", main[start:end]))
    )
    changed = set(TARGETS)
    affected = []
    for index in ordered:
        e = equations[index]
        body = re.search(
            r"void model_eqFunction_"
            + str(index)
            + r"\(DATA \*data, threadData_t \*threadData\)\s*\{(.*?)\n\}",
            sources,
            re.S,
        )[1]
        used = set(e.get("uses", [])) | set(
            re.findall(r"/\* (\S+) (?:variable|STATE|DAE_AUX_VAR|DUMMY_DER)[^*]*\*/", body)
        )
        if not changed.intersection(used):
            continue
        affected.append(index)
        changed.update(e.get("defines", []))
    bridge = (work / "bridge.c").read_text()
    original = re.search(r"int bob_res_electrical\(.*?\n\}", bridge, re.S)[0]
    insertion = (
        "\n    if(!status) status=condense_chassis(projected);\n    if(!status) {\n"
        + "".join(f"      model_eqFunction_{i}(&d,threadData);\n" for i in affected)
        + "    }\n"
    )
    callback = original.replace(
        "  BOB_CATCH_TOP(return -1);", insertion + "  BOB_CATCH_TOP(return -1);"
    )
    declarations = "static int condense_chassis(double*);\n" + "".join(
        f"extern void model_eqFunction_{i}(DATA*,threadData_t*);\n" for i in affected
    )
    # DATA is declared by the existing bridge includes, so add prototypes just
    # before the callback rather than ahead of the include directives.
    bridge = bridge.replace(original, declarations + callback) + "\n" + code
    shutil.copytree(package, output)
    work = output / "_build"
    (work / "bridge.c").write_text(bridge)
    with (output / "chassis-build.log").open("w") as log:
        subprocess.run(
            ["make", "-f", "bridge.makefile", "-j2", "bridge.so"],
            cwd=work,
            stdout=log,
            stderr=subprocess.STDOUT,
            check=True,
        )
    metadata = json.loads((output / "system.json").read_text())
    metadata["chassis_projection"] = dict(
        targets=TARGETS,
        rows=list(range(89, 110)),
        affected_equations=affected,
        parent=str(package),
        scope=__doc__,
        validated=False,
    )
    metadata["electrical_predictor"]["targets"] += TARGETS
    metadata["electrical_predictor"]["rows"] += list(range(89, 110))
    for name in metadata["sha256"]:
        metadata["sha256"][name] = hashlib.sha256((work / name).read_bytes()).hexdigest()
    shutil.copy2(__file__, output / Path(__file__).name)
    shutil.copy2(
        Path(__file__).with_name("check_lite_chassis_condensation.py"),
        output / "check_lite_chassis_condensation.py",
    )
    metadata["generated_source_sha256"] = {
        str(p.relative_to(output)): hashlib.sha256(p.read_bytes()).hexdigest()
        for p in sorted(output.rglob("*"))
        if p.suffix in (".c", ".h", ".py")
    }
    (output / "system.json").write_text(json.dumps(metadata, indent=2) + "\n")
    print("affected equations", len(affected))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("package", "output"):
        parser.add_argument(name, type=Path)
    build(**vars(parser.parse_args()))
