"""Reduce the implicit-clutch local solve from thirteen unknowns to three.

Sequentially reconstruct explicit friction quantities from the original
generated residuals. Retain the native-mode solver and independent full residual.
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
    work = package / "_build"
    metadata = json.loads((package / "system.json").read_text())
    names = metadata["direct_rhs"]["local_names"]
    equations = {
        int(n[7:]): e
        for e in json.loads((work / "model_info.json").read_text())["equations"]
        for n in e.get("defines", [])
        if n.startswith("$DAEres")
    }
    sequential = []
    for index in (0, 1, 4, 5, 6, 7, 8, 10, 9):
        matches = [
            row
            for row in metadata["direct_rhs"]["local_rows"]
            if equations[row]["equation"][0].endswith(" - " + names[index])
        ]
        if len(matches) != 1:
            raise ValueError("Missing or ambiguous friction equation for " + names[index])
        row = matches[0]
        sequential.append((row, index))
        expression = equations[row]["equation"][0]
        if (
            not expression.endswith(" - " + names[index])
            or len(re.findall(re.escape(names[index]) + r"(?![A-Za-z0-9_])", expression)) != 1
        ):
            raise ValueError("Unrecognized explicit friction equation " + str(row))
    source = (work / "bridge.c").read_text()
    original = re.search(r"static int rhs_solve\(.*?\n\}", source, re.S)[0]
    code = """static int rhs_reduced_local(threadData_t*threadData,double*z,double*r) {
 static int columns[13],fields[13],acceleration=-1,ready;
 if(!ready){
"""
    for i, name in enumerate(names):
        code += f" fields[{i}]=bob_find({json.dumps(name)},0);columns[{i}]=-1;\n"
        code += f" for(int j=0;j<bob_nz();j++)if(!strcmp(bob_name(bob_nx()+j),{json.dumps(name)}))columns[{i}]=j;\n"
        code += f" if(fields[{i}]<0||columns[{i}]<0)return -120;\n"
    code += """ acceleration=bob_find("driveline.differential.clutch.a_relfric",0);
 if(acceleration<0)return -120;ready=1;}
 for(int i=0;i<13;i++)d.localData[0]->realVars[fields[i]]=z[columns[i]];
 int status=condense_driveline(z);if(status)return status;
"""
    for row, index in sequential:
        code += f" model_eqFunction_{equations[row]['eqIndex']}(&d,threadData);\n"
        code += f" z[columns[{index}]]+=si.daeModeData->residualVars[{row}];d.localData[0]->realVars[fields[{index}]]=z[columns[{index}]];\n"
    code += """ z[columns[11]]=direct_clutch_mode?0:z[columns[12]];
 d.localData[0]->realVars[fields[11]]=z[columns[11]];
"""
    for i, row in enumerate(metadata["direct_rhs"]["local_rows"][2:4]):
        code += f" model_eqFunction_{equations[row]['eqIndex']}(&d,threadData);r[{i}]=si.daeModeData->residualVars[{row}];\n"
    code += """ r[2]=direct_clutch_mode?direct_clutch_mode*z[columns[6]]-z[columns[12]]:bob_read(acceleration,0);
 for(int i=0;i<3;i++)if(!isfinite(r[i]))return -121;
 return 0;
}
static int rhs_reduced_solve(threadData_t*threadData,double*z,int*iterations) {
 static int columns[3],ready;
 if(!ready){
"""
    for i, index in enumerate((2, 3, 12)):
        code += f" columns[{i}]=-1;for(int j=0;j<bob_nz();j++)if(!strcmp(bob_name(bob_nx()+j),{json.dumps(names[index])}))columns[{i}]=j;if(columns[{i}]<0)return -120;\n"
    code += """ ready=1;}
 *iterations=0;
 for(int it=0;it<16;it++){
  double r[3],a[9],step[3];int status=rhs_reduced_local(threadData,z,r);if(status)return status;
  double norm=0;for(int i=0;i<3;i++)norm=fmax(norm,fabs(r[i]));
  if(norm<1e-9)return 0;
  for(int j=0;j<3;j++){
   double original=z[columns[j]],h=1e-5*fmax(1,fabs(original)),trial[3];
   z[columns[j]]=original+h;status=rhs_reduced_local(threadData,z,trial);z[columns[j]]=original;if(status)return status;
   for(int i=0;i<3;i++)a[i*3+j]=(trial[i]-r[i])/h;
  }
  for(int i=0;i<3;i++)step[i]=-r[i];status=rhs_lu(3,a,step);if(status)return status;
  for(int i=0;i<3;i++)z[columns[i]]+=step[i];(*iterations)++;
 }
 return -122;
}
"""
    replacement = original.replace(
        "{\n",
        "{\n if(direct_clutch_mode!=2)return rhs_reduced_solve(threadData,z,iterations);\n",
        1,
    )
    shutil.copytree(package, output)
    target = output / "_build"
    (target / "bridge.c").write_text(source.replace(original, code + replacement, 1))
    with (output / "driveline3-build.log").open("w") as log:
        subprocess.run(
            ["make", "-f", "bridge.makefile", "-j2", "bridge.so"],
            cwd=target,
            stdout=log,
            stderr=subprocess.STDOUT,
            check=True,
        )
    metadata["direct_driveline3"] = dict(
        parent=str(package),
        unknowns=[names[i] for i in (2, 3, 12)],
        sequential_rows=[r for r, _ in sequential],
        native_mode_unchanged=True,
        qualified=False,
    )
    for name in metadata["sha256"]:
        metadata["sha256"][name] = hashlib.sha256((target / name).read_bytes()).hexdigest()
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
