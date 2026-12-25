"""Build a frozen-mode direct derivative prototype from validated local blocks.

Research native ABI only. No event integration or FMU qualification is implied.
"""

import argparse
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
    if not all(k in metadata for k in ("chassis_projection", "driveline_projection")):
        raise ValueError("Both independently validated mechanical blocks are required")
    source = "\n".join(p.read_text() for p in work.glob("model_16dae*.c"))
    functions = {
        int(n): body
        for n, body in re.findall(
            r"void model_eqFunction_(\d+)\(DATA \*data, threadData_t \*threadData\)\s*\{(.*?)\n\}",
            source,
            re.S,
        )
    }
    info = json.loads((work / "model_info.json").read_text())
    equations = {
        int(name[7:]): e["eqIndex"]
        for e in info["equations"]
        if e.get("section") == "residuals"
        for name in e.get("defines", [])
        if name.startswith("$DAEres")
    }
    variables = {
        v.get("name"): v for v in ET.parse(work / "model_init.xml").findall(".//ScalarVariable")
    }
    # The bridge uses the compiler state ordering, which is the rSta real index.
    states = sorted(
        (v for v in variables.values() if v.get("classType") == "rSta"),
        key=lambda v: int(v.get("classIndex")),
    )
    state_names = [v.get("name") for v in states]
    if len(states) != 49:
        raise ValueError("Unexpected frozen state layout")
    derivative_rows = {}
    for row, function in equations.items():
        body = functions[function]
        entries = re.findall(r"realVars\[(\d+)\] /\* (der\(.+?\)) STATE_DER \*/", body)
        if entries:
            derivative_rows[row] = [
                (state_names.index(name[4:-1]), int(field)) for field, name in entries
            ]
    if len(derivative_rows) != 49:
        raise ValueError("Expected 49 derivative balances")
    removed = set(metadata["electrical_predictor"]["rows"])
    local_rows = metadata["friction_rows"]
    if len(local_rows) != 13 or set(local_rows) != set(equations) - removed - set(derivative_rows):
        raise ValueError("Unexpected local friction equations")
    # Select unknowns explicitly from the validated source layout, not all rAlg fields.
    local_names = [
        "transmission.gear.gear." + n for n in ("tauLossMax", "tauLossMin", "tauLoss", "sa")
    ]
    local_names += [
        "driveline.differential." + n
        for n in (
            "capacity",
            "clutch.fn",
            "clutch.tau0",
            "clutch.tau0_max",
            "clutch.table_signs[1]",
            "clutch.mu",
            "clutch.table_signs[2]",
            "clutch.sa",
        )
    ]
    local_names += ["driveline.diffLockTorque"]
    # Connected components of the derivative/row graph give 46 scalar solves
    # and one three-dimensional Euler-angle solve in this export.
    pending = set(derivative_rows)
    blocks = []
    while pending:
        rows = {min(pending)}
        cols = {c for r in rows for c, _ in derivative_rows[r]}
        while True:
            extra = {r for r in pending if cols.intersection(c for c, _ in derivative_rows[r])}
            newcols = {c for r in rows | extra for c, _ in derivative_rows[r]}
            if newcols == cols and extra <= rows:
                break
            rows |= extra
            cols = newcols
        pending -= rows
        if len(rows) != len(cols):
            raise ValueError("Non-square derivative block")
        blocks.append((sorted(rows), sorted(cols)))
    fields = {col: field for entries in derivative_rows.values() for col, field in entries}
    balances = {
        int(name[7:]): e["equation"][0]
        for e in info["equations"]
        if e.get("section") == "residuals"
        for name in e.get("defines", [])
        if name.startswith("$DAEres")
    }

    def access(row, name):
        body = functions[equations[row]]
        pattern = (
            r"(data->(?:localData\[0\]->realVars|simulationInfo->realParameter|simulationInfo->daeModeData->auxiliaryVars)\[\d+\])\)? /\* "
            + re.escape(name)
            + r" "
        )
        matches = set(re.findall(pattern, body))
        if len(matches) != 1:
            raise ValueError("Ambiguous coefficient field " + name)
        return next(iter(matches)).replace("data->", "d.")

    def coefficient(row, col):
        name = state_names[col]
        derivative = "der(" + name + ")"
        expression = balances[row]
        if not any(c == col for c, _ in derivative_rows[row]):
            return "0"
        if row in (15, 17):
            field = "battery.battery.tau1" if row == 15 else "motor.motor.pMotor.tau_tau"
            if not expression.endswith(" - " + derivative + " * " + field):
                raise ValueError("Unrecognized lag coefficient")
            return "-(" + access(row, field) + ")"
        if row in (31, 32, 33):
            expected = {
                31: "chassis.core.orientation.T[2,1] * der(chassis.core.angles[1]) + {aux} * der(chassis.core.angles[2]) - chassis.core.omega[2]",
                32: "chassis.core.orientation.T[1,1] * der(chassis.core.angles[1]) + {aux} * der(chassis.core.angles[2]) - chassis.core.omega[1]",
                33: "chassis.core.orientation.T[3,1] * der(chassis.core.angles[1]) + der(chassis.core.angles[3]) - chassis.core.omega[3]",
            }
            aux = re.findall(r"\$cse\d+", expression)
            if len(aux) != int(row != 33) or expression != expected[row].format(
                aux=aux[0] if aux else ""
            ):
                raise ValueError("Unrecognized orientation coefficient")
            if name == "chassis.core.angles[3]":
                return "1"
            field = (
                {
                    31: "chassis.core.orientation.T[2,1]",
                    32: "chassis.core.orientation.T[1,1]",
                    33: "chassis.core.orientation.T[3,1]",
                }[row]
                if name.endswith("[1]")
                else aux[0]
            )
            return access(row, field)
        if row == 16:
            expected = "if noEvent(battery.battery.SOC_state <= 0.0) and noEvent(battery.battery.i_soc > 0.0) then der(battery.battery.SOC_state) else if noEvent(battery.battery.SOC_state >= 1.0) and noEvent(battery.battery.i_soc < 0.0) then der(battery.battery.SOC_state) else der(battery.battery.SOC_state) + battery.battery.i_soc / battery.battery.Q_pack"
            if expression != expected:
                raise ValueError("Unrecognized SOC derivative")
            return "1"
        if expression.count(derivative) != 1:
            raise ValueError("Repeated derivative")
        before, after = expression.split(derivative)
        if not (not after or after.startswith((" - ", " + "))):
            raise ValueError("Unrecognized derivative multiplier")
        if not before:
            return "1"
        if before.endswith(" - "):
            return "-1"
        raise ValueError("Unrecognized derivative coefficient at row " + str(row))

    producers = {
        name: e
        for e in info["equations"]
        if e.get("section") == "residuals"
        for name in e.get("defines", [])
    }
    kinematic_equations = set()

    def include(name):
        equation = producers.get(name)
        if equation is None or equation["eqIndex"] in kinematic_equations:
            return
        kinematic_equations.add(equation["eqIndex"])
        for dependency in equation.get("uses", []):
            include(dependency)

    for row in range(28, 34):
        include("$DAEres" + str(row))
    main = (work / "model_16dae.c").read_text()
    start = main.index("int model_evaluateDAEResiduals(")
    end = main.index("\n}", start) + 2
    ordered = [
        int(n) for n in re.findall(r"model_eqFunction_(\d+)\(data, threadData\);", main[start:end])
    ]
    selected = [n for n in ordered if n in kinematic_equations]
    if set(selected) != kinematic_equations:
        raise ValueError("Incomplete kinematic preparation")
    code = "\n/* Direct RHS research entry point. Native discrete modes are held fixed. */\n"
    for function in sorted(set(equations.values()) | kinematic_equations):
        code += f"extern void model_eqFunction_{function}(DATA*,threadData_t*);\n"
    bridge = (work / "bridge.c").read_text()
    prepare = re.search(r"int bob_res\(.*?\n\}", bridge, re.S)[0]
    prepare = prepare.replace("int bob_res(", "static int rhs_prepare_kinematics(", 1)
    evaluator = (
        "status=si.daeModeData->evaluateDAEResiduals(&d,threadData,EVAL_DYNAMIC | EVAL_ALGEBRAIC);"
    )
    if prepare.count(evaluator) != 1:
        raise ValueError("Unrecognized residual callback")
    prepare = prepare.replace(
        evaluator,
        "".join(f"model_eqFunction_{n}(&d,threadData);\n" for n in selected) + "status=0;",
    )
    code += prepare + "\n"
    code += """
static int direct_clutch_mode=2; /* 2 preserves the native frozen mode. */
static int rhs_lu(int n,double *a,double *b) {
 for(int k=0;k<n;k++) {
  int p=k;for(int i=k+1;i<n;i++)if(fabs(a[i*n+k])>fabs(a[p*n+k]))p=i;
  if(fabs(a[p*n+k])<1e-13)return -101;
  if(p!=k){double t=b[p];b[p]=b[k];b[k]=t;for(int j=k;j<n;j++){t=a[p*n+j];a[p*n+j]=a[k*n+j];a[k*n+j]=t;}}
  for(int i=k+1;i<n;i++){double v=a[i*n+k]/a[k*n+k];for(int j=k+1;j<n;j++)a[i*n+j]-=v*a[k*n+j];b[i]-=v*b[k];}
 }
 for(int i=n-1;i>=0;i--){for(int j=i+1;j<n;j++)b[i]-=a[i*n+j]*b[j];b[i]/=a[i*n+i];}
 return 0;
}
static int rhs_local(threadData_t *threadData,double *z,double *r) {
 static int ready,columns[13],fields[13];
 if(!ready){
"""
    for i, name in enumerate(local_names):
        code += f" fields[{i}]=bob_find({json.dumps(name)},0);columns[{i}]=-1;\n"
        code += f" for(int j=0;j<bob_nz();j++)if(!strcmp(bob_name(bob_nx()+j),{json.dumps(name)}))columns[{i}]=j;\n"
        code += f" if(columns[{i}]<0||fields[{i}]<0)return -102;\n"
    code += " ready=1;}\n for(int i=0;i<13;i++)d.localData[0]->realVars[fields[i]]=z[columns[i]];\n"
    code += " int status=condense_driveline(z);if(status)return status;\n"
    for i, row in enumerate(local_rows):
        code += f" model_eqFunction_{equations[row]}(&d,threadData);r[{i}]=si.daeModeData->residualVars[{row}];\n"
    code += """
 if(direct_clutch_mode!=2) {
  static int acceleration=-1;
  if(acceleration<0)acceleration=bob_find("driveline.differential.clutch.a_relfric",0);
  if(acceleration<0)return -108;
  double sa=z[columns[11]],torque=z[columns[12]],sliding=z[columns[6]];
  r[11]=direct_clutch_mode?direct_clutch_mode*sliding-torque:sa-torque;
  r[12]=direct_clutch_mode?sa:bob_read(acceleration,0);
 }
 return 0;
}
"""
    code += "static int bob_direct_rhs_pass(double t,const double*x,const double*seed,const double*u,const double*guess,double*dx,double*z,int*iterations) {\n"
    code += " double residual[121];int status=bob_res_electrical(t,x,guess,seed,u,residual,z);if(status)return status;\n"
    code += " static int columns[13],ready;if(!ready){\n"
    for i, name in enumerate(local_names):
        code += f" columns[{i}]=-1;for(int j=0;j<bob_nz();j++)if(!strcmp(bob_name(bob_nx()+j),{json.dumps(name)}))columns[{i}]=j;if(columns[{i}]<0)return -103;\n"
    code += """ ready=1;}
 *iterations=0;
 BOB_TRY_TOP()
  int converged=0;
  for(int it=0;it<16;it++){
   double r[13],a[169],step[13];status=rhs_local(threadData,z,r);if(status)break;
   double norm=0;for(int i=0;i<13;i++)norm=fmax(norm,fabs(r[i]));
   if(norm<1e-9){converged=1;break;}
   for(int j=0;j<13;j++){
    double original=z[columns[j]],h=1e-5*fmax(1,fabs(original)),trial[13];
    z[columns[j]]=original+h;status=rhs_local(threadData,z,trial);z[columns[j]]=original;if(status)break;
    for(int i=0;i<13;i++)a[i*13+j]=(trial[i]-r[i])/h;
   }
   if(status)break;
   for(int i=0;i<13;i++)step[i]=-r[i];status=rhs_lu(13,a,step);if(status)break;
   for(int i=0;i<13;i++)z[columns[i]]+=step[i];(*iterations)++;
  }
  if(!status&&!converged)status=-104;
 BOB_CATCH_TOP(return -105);
 if(status)return status;
 double copy[72];memcpy(copy,z,sizeof(copy));
 status=bob_res_electrical(t,x,guess,copy,u,residual,z);if(status)return status;
 BOB_TRY_TOP()
"""
    for field in sorted(set(fields.values())):
        code += f" d.localData[0]->realVars[{field}]=0;\n"
    kinematic_code = []
    for rows, cols in blocks:
        block_start = len(code)
        n = len(rows)
        code += f" {{double a[{n * n}],b[{n}],base[{n}];\n"
        for i, row in enumerate(rows):
            code += f" model_eqFunction_{equations[row]}(&d,threadData);base[{i}]=si.daeModeData->residualVars[{row}];b[{i}]=-base[{i}];\n"
        for j, col in enumerate(cols):
            for i, row in enumerate(rows):
                code += f" a[{i * n + j}]={coefficient(row, col)};\n"
        code += f" if(!status)status=rhs_lu({n},a,b);\n"
        for i, col in enumerate(cols):
            code += f" dx[{col}]=b[{i}];\n"
        code += " }\n"
        if set(rows) <= set(range(28, 34)):
            kinematic_code.append(code[block_start:].replace("dx[", "guess["))
    code += " BOB_CATCH_TOP(return -106);\n return status;\n}\n"
    code += """
static int bob_direct_rhs_impl(double t,const double*x,const double*seed,const double*u,double*dx,double*z,int*iterations) {
 double guess[49]={0},residual[121];*iterations=0;
 int status=rhs_prepare_kinematics(t,x,guess,seed,u,residual);if(status)return status;
 BOB_TRY_TOP()
"""
    code += "".join(kinematic_code)
    code += """
 BOB_CATCH_TOP(return -107);
 if(status)return status;
 status=bob_direct_rhs_pass(t,x,seed,u,guess,dx,z,iterations);
 if(!status) {
"""
    for col, field in sorted(fields.items()):
        code += f" d.localData[0]->realVars[{field}]=dx[{col}];\n"
    code += """
 }
 return status;
}
"""
    code += """
int bob_direct_rhs(double t,const double*x,const double*seed,const double*u,double*dx,double*z,int*iterations) {
 direct_clutch_mode=2;
 return bob_direct_rhs_impl(t,x,seed,u,dx,z,iterations);
}
int bob_direct_rhs_mode(double t,const double*x,const double*seed,const double*u,int mode,double*dx,double*z,int*iterations) {
 if(mode < -1 || mode > 1)return -109;
 direct_clutch_mode=mode;
 int status=bob_direct_rhs_impl(t,x,seed,u,dx,z,iterations);
 direct_clutch_mode=2;
 return status;
}
"""
    # Fuse local friction closure into the already prepared mechanical pass.
    # This keeps the generated equation order and removes the first complete
    # evaluation that previously preceded the local Newton solve.
    direct_pass = re.search(r"static int bob_direct_rhs_pass\(.*?\n\}", code, re.S)[0]
    begin = direct_pass.index(" static int columns[13],ready;")
    end = direct_pass.index(" double copy[72];")
    solve_body = (
        direct_pass[begin:end]
        .replace(" BOB_TRY_TOP()", "")
        .replace(" BOB_CATCH_TOP(return -105);", "")
    )
    solve_function = (
        "static int rhs_solve(threadData_t *threadData,double*z,int*iterations) {\n int status=0;\n"
        + solve_body
        + " return 0;\n}\n"
    )
    combined = re.search(r"int bob_res_electrical\(.*?\n\}", bridge, re.S)[0]
    combined = combined.replace("int bob_res_electrical(", "static int rhs_residual_solved(", 1)
    combined = combined.replace("double *projected) {", "double *projected,int*iterations) {", 1)
    if combined.count("status=condense_driveline(projected);") != 1:
        raise ValueError("Unrecognized mechanical preparation boundary")
    combined = combined.replace(
        "status=condense_driveline(projected);",
        "status=rhs_solve(threadData,projected,iterations);",
    )
    remainder = direct_pass[direct_pass.index(" BOB_TRY_TOP()", end) :]
    signature = direct_pass[: direct_pass.index(" {") + 2]
    fused = (
        signature
        + "\n double residual[121];int status=rhs_residual_solved(t,x,guess,seed,u,residual,z,iterations);if(status)return status;\n"
        + remainder
    )
    code = code.replace(direct_pass, solve_function + combined + "\n" + fused)
    drive_body = re.search(
        r"static int condense_driveline\(double \*z\) \{(.*?)\n\}", bridge, re.S
    )[1]
    drive_inputs = re.findall(
        r'(?<![A-Za-z_])fields\[\d+\]=bob_find\("([^"]+)",([01])\)', drive_body
    )
    if len(drive_inputs) != 13:
        raise ValueError("Unrecognized mechanical input boundary")
    root_equations = set()

    def include_root(name):
        e = producers.get(name)
        if e is None or e["eqIndex"] in root_equations:
            return
        root_equations.add(e["eqIndex"])
        body = functions[e["eqIndex"]]
        reads = set(e.get("uses", [])) | set(
            re.findall(
                r"/\* ([^*\n]*?) (?:variable|DUMMY_(?:STATE|DER)|STATE\(|STATE_DER|DAE_AUX_VAR)",
                body,
            )
        )
        for dependency in reads:
            include_root(dependency)

    for name, kind in drive_inputs:
        if kind == "0":
            include_root(name)
    selected_root = [n for n in ordered if n in root_equations]
    if set(selected_root) != root_equations:
        raise ValueError("Incomplete root preparation")
    root_prepare = re.search(r"int bob_res\(.*?\n\}", bridge, re.S)[0]
    root_prepare = root_prepare.replace("int bob_res(", "static int rhs_prepare_clutch(", 1)
    root_prepare = root_prepare.replace("double*r) {", "double*r,double*projected) {", 1)
    root_prepare = root_prepare.replace(
        "  int status=-1;",
        "  memcpy(projected,z,bob_nz()*sizeof(double));int iterations=0;\n  int status=-1;",
        1,
    )
    root_prepare = root_prepare.replace(
        evaluator,
        "".join(f"model_eqFunction_{n}(&d,threadData);\n" for n in selected_root)
        + "status=rhs_solve(threadData,projected,&iterations);",
    )
    code += (
        "".join(f"extern void model_eqFunction_{n}(DATA*,threadData_t*);\n" for n in selected_root)
        + root_prepare
        + "\n"
    )
    code += """
int bob_direct_clutch_margin(double t,const double*x,const double*seed,const double*u,double*margin) {
 double guess[49]={0},residual[121],projected[72];
 int status=rhs_prepare_kinematics(t,x,guess,seed,u,residual);if(status)return status;
 BOB_TRY_TOP()
"""
    code += "".join(kinematic_code)
    code += """
 BOB_CATCH_TOP(return -110);
 if(status)return status;
 direct_clutch_mode=0;
 status=rhs_prepare_clutch(t,x,guess,seed,u,residual,projected);
 direct_clutch_mode=2;
 if(status)return status;
 static int capacity=-1,torque=-1;
 if(capacity<0)capacity=bob_find("driveline.differential.clutch.tau0_max",0);
 if(torque<0)torque=bob_find("driveline.diffLockTorque",0);
 if(capacity<0||torque<0)return -111;
 /* CLUTCH_BAND in lite_clutch.h. */
 *margin=1.001*bob_read(capacity,0)-fabs(bob_read(torque,0));
 return isfinite(*margin)?0:-112;
}
"""
    # The direct path reconstructs the algebraic and derivative balances after
    # preparing their inputs. Avoid evaluating residual rows and downstream
    # chassis equations with the stale algebraic seed first.
    prerequisite = re.search(r"int model_evaluateCondensedDrivelineResiduals\(.*?\n\}", main, re.S)[
        0
    ]
    prerequisite = prerequisite.replace(
        "model_evaluateCondensedDrivelineResiduals(", "model_evaluateDirectPrerequisites(", 1
    )
    redundant = set(equations.values()) | set(metadata["chassis_projection"]["affected_equations"])
    removed = []
    for index in sorted(redundant):
        call = f"model_eqFunction_{index}(data, threadData);"
        if call in prerequisite:
            prerequisite = prerequisite.replace(call, "/* Deferred until the local solve. */")
            removed.append(index)
    code = code.replace(
        "model_evaluateCondensedDrivelineResiduals(&d,threadData)",
        "model_evaluateDirectPrerequisites(&d,threadData)",
    )
    code = "extern int model_evaluateDirectPrerequisites(DATA*,threadData_t*);\n" + code
    shutil.copytree(package, output)
    target = output / "_build"
    with (target / "model_16dae.c").open("a") as f:
        f.write("\n" + prerequisite + "\n")
    with (target / "bridge.c").open("a") as f:
        f.write(code)
    with (output / "direct-build.log").open("w") as f:
        subprocess.run(
            ["make", "-f", "bridge.makefile", "-j2", "bridge.so"],
            cwd=target,
            stdout=f,
            stderr=subprocess.STDOUT,
            check=True,
        )
    metadata["direct_rhs"] = dict(
        scope=__doc__,
        parent=str(package),
        local_rows=local_rows,
        local_names=local_names,
        kinematic_equations=selected,
        analytic_derivative_coefficients=True,
        fused_local_solve=True,
        observations_synchronized=True,
        root_equations=selected_root,
        deferred_equations=removed,
        derivative_blocks=[
            dict(rows=r, states=[state_names[c] for c in cols]) for r, cols in blocks
        ],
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
    print("Deferred equations:", len(removed))
    print("Root preparation:", len(selected_root), "equations")
    print(
        "Direct RHS:",
        len(local_rows),
        "local unknowns, derivative block sizes",
        [len(r) for r, c in blocks],
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("package", "output"):
        parser.add_argument(name, type=Path)
    build(**vars(parser.parse_args()))
