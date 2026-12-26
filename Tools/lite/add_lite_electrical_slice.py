"""Add a guarded electrical-block predictor using existing generated equations."""

import argparse
import hashlib
import json
import re
import shutil
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

from lite_dae_electrical import electrical_targets


def build(package, output, profile_runtime=False):
    package, output = package.resolve(), output.resolve()
    shutil.copytree(package, output)
    work = output / "_build"
    info = json.loads((work / "model_info.json").read_text())
    sources = "\n".join(p.read_text() for p in work.glob("model_16dae*.c"))
    equations = [e for e in info["equations"] if e.get("section") == "residuals"]
    # OMC omits defines/uses for algorithm sections in this JSON format.
    # Recover scalar assignments from the generated C instead of treating
    # their outputs as frozen leaves of the dependency graph.
    for equation in equations:
        if equation["tag"] != "algorithm":
            continue
        match = re.search(
            r"void model_eqFunction_"
            + str(equation["eqIndex"])
            + r"\(DATA \*data, threadData_t \*threadData\)\s*\{(.*?)\n\}",
            sources,
            re.S,
        )
        if not match:
            continue
        body = match[1]
        assignment = r"\(data->(?:localData\[0\]->realVars|simulationInfo->daeModeData->auxiliaryVars)\[\d+\]\s*/\* (\S+) [^*]*\*/\)\s*="
        equation["defines"] = re.findall(assignment, body)
        rhs = re.sub(assignment, "=", body)
        equation["uses"] = sorted(
            set(
                re.findall(
                    r"/\* (\S+) (?:variable|PARAM|DISCRETE|STATE[^ ]*|DAE_AUX_VAR)[^*]*\*/", rhs
                )
            )
        )
    when_outputs = set().union(
        *(set(e.get("defines", [])) for e in equations if e["tag"] == "when")
    )
    parameter_outputs = set().union(
        *(set(e.get("defines", [])) for e in info["equations"] if e.get("section") == "parameter")
    )
    inputs = {
        node.get("name")
        for node in ET.parse(work / "model_init.xml").findall(".//ScalarVariable")
        if node.get("causality") == "input"
    }
    indexes = re.search(r"const int algIndexes\[\d+\] = \{([^}]+)\}", sources)
    if not indexes:
        raise ValueError("Missing generated DAE algebraic index array")
    algebraic_indexes = set(map(int, indexes[1].split(",")))
    producers = {}
    for equation in equations:
        if equation["tag"] == "when":
            continue
        for name in equation.get("defines", []):
            if name in producers:
                raise ValueError(f"Ambiguous generated producer: {name}")
            producers[name] = equation
    targets = electrical_targets(
        e["equation"][0]
        for e in equations
        if len(e.get("equation", [])) == 1
        and any(n.startswith("$DAEres") for n in e.get("defines", []))
    )
    rows = []
    closures = []
    for target in targets:
        if target == "battery.v":
            expected = "battery.battery.v_oc_pack - battery.v - battery.battery.v_rc - battery.i * battery.battery.R0_pack"
            matches = [e for e in equations if e.get("equation") == [expected]]
        elif target == "battery.i":
            expected = "inverter.inverter.P_dc_cmd - battery.i * inverter.inverter.V_abs"
            matches = [e for e in equations if e.get("equation") == [expected]]
        else:
            matches = [
                e
                for e in equations
                if len(e.get("equation", [])) == 1
                and e["equation"][0].endswith(" - " + target)
                and any(n.startswith("$DAEres") for n in e.get("defines", []))
            ]
        if len(matches) != 1:
            raise ValueError(f"Unrecognized electrical residual: {target}")
        root = matches[0]
        rows.append(int(root["defines"][0].removeprefix("$DAEres")))
        visited = set()
        active = set()
        ordered = []

        def visit(equation, visited=visited, active=active, ordered=ordered):
            index = equation["eqIndex"]
            if index in visited or equation["tag"] == "when":
                return
            if index in active:
                raise ValueError("Cyclic generated equation dependencies")
            if equation["tag"] not in ("assign", "algorithm"):
                raise ValueError(f"Unsupported dependency equation: {index}")
            active.add(index)
            for name in equation.get("uses", []):
                if name in producers:
                    visit(producers[name])
                else:
                    variable = info["variables"].get(name, {})
                    if (
                        name != "time"
                        and name not in when_outputs
                        and name not in parameter_outputs
                        and name not in inputs
                        and variable.get("kind")
                        not in ("parameter", "constant", "state", "derivative", "input")
                        and variable.get("index") not in algebraic_indexes
                    ):
                        raise ValueError(f"Unresolved generated dependency: {name}")
            active.remove(index)
            visited.add(index)
            ordered.append(index)

        visit(root)
        closures.append(ordered)
    used = sorted(set(sum(closures, [])))
    by_index = {e["eqIndex"]: e for e in equations}
    dynamic = {}

    def depends_on_electrical(index):
        if index not in dynamic:
            dynamic[index] = any(
                name in targets
                or (name in producers and depends_on_electrical(producers[name]["eqIndex"]))
                for name in by_index[index].get("uses", [])
            )
        return dynamic[index]

    ordered_unique = list(dict.fromkeys(sum(closures, [])))
    fixed = [index for index in ordered_unique if not depends_on_electrical(index)]
    dynamic_closures = [
        [index for index in closure if depends_on_electrical(index)] for closure in closures
    ]
    for index in used:
        if (
            len(
                re.findall(
                    r"void model_eqFunction_"
                    + str(index)
                    + r"\(DATA \*data, threadData_t \*threadData\)\s*\{",
                    sources,
                )
            )
            != 1
        ):
            raise ValueError(f"Generated function unavailable: {index}")
    declarations = "\n".join(
        f"extern void model_eqFunction_{i}(DATA*,threadData_t*);" for i in used
    )
    slices = []
    for i, (row, closure) in enumerate(zip(rows[:-1], dynamic_closures[:-1], strict=False)):
        calls = "\n".join(f"      model_eqFunction_{index}(&d,threadData);" for index in closure)
        slices.append(f"""{calls}
      {{
        double delta=si.daeModeData->residualVars[{row}];
        if(!isfinite(delta)) return -4;
        z[columns[{i}]]+=delta;
        d.localData[0]->realVars[fields[{i}]]=z[columns[{i}]];
      }}""")
    code = f"""
/* Research algebraic predictor. Called after bob_res has loaded the trial.
   Native mode and physical state remain fixed. The full residual is checked
   by the caller after this initialization. */
{declarations}
static int bob_electrical_current(threadData_t *threadData,double *z,const int *columns,
                                  const int *fields,double current,double *residual) {{
  z[columns[13]]=current;
  d.localData[0]->realVars[fields[13]]=current;
{"".join(slices)}
  if(!(z[columns[3]]>0)) return -3;
  {"".join(f"model_eqFunction_{index}(&d,threadData);" for index in dynamic_closures[-1])}
  *residual=si.daeModeData->residualVars[{rows[-1]}];
  return isfinite(*residual)?0:-4;
}}
static int bob_electrical_guess_inner(threadData_t *threadData,double *z) {{
  static int ready,columns[{len(targets)}],fields[{len(targets)}];
  static const char *names[]={{{",".join(json.dumps(n) for n in targets)}}};
  if(!ready) {{
    for(int i=0;i<{len(targets)};i++) {{
      columns[i]=-1;fields[i]=bob_find(names[i],0);
      for(int j=0;j<bob_nz();j++) if(!strcmp(bob_name(bob_nx()+j),names[i])) columns[i]=j;
      if(columns[i]<0 || fields[i]<0) return -1;
    }}
    ready=1;
  }}
  /* State, command and calibration dependencies stay fixed within this root solve. */
  {"".join(f"model_eqFunction_{index}(&d,threadData);" for index in fixed)}
  double a=0,fa,b,fb;
  int status=bob_electrical_current(threadData,z,columns,fields,a,&fa);
  if(status) return status;
  if(fabs(fa)<1e-7) return 0;
  b=copysign(fmax(1,2*fabs(fa)/z[columns[4]]),fa);
  int bracketed=0;
  for(int expand=0;expand<32;expand++) {{
    status=bob_electrical_current(threadData,z,columns,fields,b,&fb);
    if(status) return status;
    if(fa*fb<=0) {{bracketed=1;break;}}
    b*=2;
  }}
  if(!bracketed) return -5;
  for(int iteration=0;iteration<64;iteration++) {{
    double fraction=fa/(fa-fb);
    if(iteration%3==2) fraction=.5;
    double c=a+fmax(.001,fmin(.999,fraction))*(b-a),fc;
    status=bob_electrical_current(threadData,z,columns,fields,c,&fc);
    if(status) return status;
    if(fabs(fc)<1e-7) return 0;
    if(fa*fc>0) {{a=c;fa=fc;}} else {{b=c;fb=fc;}}
  }}
  return -6;
}}
int bob_electrical_guess(double *z) {{
  int status=0;
  BOB_TRY_TOP()
    status=bob_electrical_guess_inner(threadData,z);
  BOB_CATCH_TOP(status=-2);
  return status;
}}
"""
    bridge = work / "bridge.c"
    original = bridge.read_text()
    start = original.index("int bob_res(")
    end = original.index("  int status=-1;", start)
    loader = original[start:end].replace("int bob_res(", "int bob_res_electrical(", 1)
    if loader.count("double*r)") != 1:
        raise ValueError("Unrecognized native residual loader")
    loader = loader.replace("double*r)", "double*r,double *projected)", 1)
    projected = (
        loader
        + """
  memcpy(projected,z,bob_nz()*sizeof(double));
  int status=-1;
  BOB_TRY_TOP()
    threadData->localRoots[LOCAL_ROOT_SIMULATION_DATA]=&d;
    d.callback->input_function(&d,threadData);
    status=bob_electrical_guess_inner(threadData,projected);
    if(!status) status=si.daeModeData->evaluateDAEResiduals(&d,threadData,EVAL_DYNAMIC | EVAL_ALGEBRAIC);
  BOB_CATCH_TOP(return -1);
  memcpy(r,si.daeModeData->residualVars,bob_nr()*sizeof(double));
  return status;
}
"""
    )
    if profile_runtime:
        prelude = """#ifndef _POSIX_C_SOURCE
#define _POSIX_C_SOURCE 200809L
#endif
#include <time.h>
static double electrical_profile[4];
static double electrical_now(void) {
  struct timespec t;
  clock_gettime(CLOCK_MONOTONIC,&t);
  return t.tv_sec+1e-9*t.tv_nsec;
}
void bob_electrical_profile(double *out) {
  for(int i=0;i<4;i++) out[i]=electrical_profile[i];
}
"""
        projected = projected.replace(
            "    status=bob_electrical_guess_inner(threadData,projected);",
            "    double root_start=electrical_now();\n"
            "    status=bob_electrical_guess_inner(threadData,projected);\n"
            "    electrical_profile[0]+=electrical_now()-root_start;electrical_profile[2]++;\n"
            "    double residual_start=electrical_now();",
        )
        projected = projected.replace(
            "  BOB_CATCH_TOP(return -1);",
            "    electrical_profile[1]+=electrical_now()-residual_start;\n"
            "  BOB_CATCH_TOP(return -1);",
        )
        code = code.replace(
            "  z[columns[13]]=current;", "  electrical_profile[3]++;\n  z[columns[13]]=current;"
        )
        original = prelude + original
    bridge.write_text(original + code + projected)
    with (output / "electrical-build.log").open("w") as log:
        subprocess.run(
            ["make", "-f", "bridge.makefile", "-j2", "bridge.so"],
            cwd=work,
            stdout=log,
            stderr=subprocess.STDOUT,
            check=True,
        )
    shutil.copy2(__file__, output / Path(__file__).name)
    metadata = json.loads((output / "system.json").read_text())
    metadata["parent_package"] = str(package)
    metadata["parent_metadata_sha256"] = hashlib.sha256(
        (package / "system.json").read_bytes()
    ).hexdigest()
    metadata["electrical_predictor"] = dict(
        targets=targets,
        rows=rows,
        closures=closures,
        profile_runtime=profile_runtime,
        fixed_equations=fixed,
        dynamic_closures=dynamic_closures,
        scope="Bracketed scalar current solve using original generated equations at fixed trial state and native mode",
    )
    for name in metadata["sha256"]:
        metadata["sha256"][name] = hashlib.sha256((work / name).read_bytes()).hexdigest()
    metadata["generated_source_sha256"] = {
        str(p.relative_to(output)): hashlib.sha256(p.read_bytes()).hexdigest()
        for p in sorted(output.rglob("*"))
        if p.suffix in (".c", ".h", ".py")
    }
    (output / "system.json").write_text(json.dumps(metadata, indent=2) + "\n")
    print(json.dumps(metadata["electrical_predictor"], indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("package", "output"):
        parser.add_argument(name, type=Path)
    parser.add_argument("--profile-runtime", action="store_true")
    build(**vars(parser.parse_args()))
