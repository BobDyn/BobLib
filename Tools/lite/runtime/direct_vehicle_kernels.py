"""Lower two recognized generated vehicle wrappers to their existing C kernels.

Fixed array temporaries use stack storage and outputs write directly to the
same native variable slots. Equations and runtime parameter reads are retained.
Unknown generated statements and shapes fail closed.
"""

import re


def arguments(text):
    depth = 0
    start = 0
    result = []
    for i, char in enumerate(text):
        if char in "([{":
            depth += 1
        elif char in ")]}":
            depth -= 1
        elif char == "," and depth == 0:
            result.append(text[start:i].strip())
            start = i + 1
    if depth:
        raise ValueError("Unbalanced generated expression")
    return result + [text[start:].strip()]


def transform(source):
    count = 0

    def equation(match):
        nonlocal count
        body = match[2]
        kind = next(
            (
                name
                for name in ("nativeVehicleKinematics", "vehicleTerms")
                if "omc_BobLib_Chassis_Internal_Lite_" + name + "(" in body
            ),
            None,
        )
        if kind is None:
            return match[0]
        body = re.sub(r"/\*.*?\*/", "", body, flags=re.S)
        arrays, records, lines = {}, {}, []
        for line in body.splitlines():
            stripped = line.strip()
            if not stripped:
                continue
            if re.fullmatch(
                r"(?:real_array|BobLib_Chassis_Internal_Lite_VehicleData) tmp\d+;", stripped
            ):
                continue
            call = re.fullmatch(
                r"(real_array_create|array_alloc_scalar_real_array|array_alloc_real_array|BobLib_Chassis_Internal_Lite_VehicleData_wrap_vars)\((.*)\);",
                stripped,
            )
            if call:
                args = arguments(call[2])
                if call[1].endswith("_wrap_vars"):
                    if len(args) != 13 or args[0] != "threadData":
                        raise ValueError("Vehicle record shape changed")
                    records[args[1]] = args[2:]
                    continue
                name = args[0].removeprefix("&")
                if name in arrays:
                    raise ValueError("Reassigned temporary")
                if call[1] == "real_array_create":
                    dims = [int(v.removeprefix("(_index_t)")) for v in args[3:]]
                    if len(dims) != int(args[2]):
                        raise ValueError("Array rank mismatch")
                    arrays[name] = (args[1], dims)
                elif call[1] == "array_alloc_scalar_real_array":
                    if len(args) - 2 != int(args[1]):
                        raise ValueError("Scalar array shape mismatch")
                    lines.append(
                        f"  double {name}_values[{args[1]}]={{" + ",".join(args[2:]) + "};"
                    )
                    arrays[name] = (name + "_values", [int(args[1])])
                else:
                    children = [arrays[v] for v in args[2:]]
                    if len(children) != int(args[1]) or any(
                        v[1] != children[0][1] for v in children
                    ):
                        raise ValueError("Array concatenation shape mismatch")
                    size = 1
                    for dim in children[0][1]:
                        size *= dim
                    lines.append(f"  double {name}_values[{len(children) * size}];")
                    for i, (pointer, _) in enumerate(children):
                        lines.append(
                            f"  memcpy({name}_values+{i * size},{pointer},{size}*sizeof(double));"
                        )
                    arrays[name] = (name + "_values", [len(children), *children[0][1]])
                continue
            if stripped.startswith("real_array_copy_data(omc_BobLib_Chassis_Internal_Lite_"):
                copy = arguments(stripped[len("real_array_copy_data(") : -2])
                prefix = "omc_BobLib_Chassis_Internal_Lite_" + kind + "("
                if len(copy) != 2 or not copy[0].startswith(prefix):
                    raise ValueError("Unexpected output copy")
                args = arguments(copy[0][len(prefix) : -1])
                if args[0] != "threadData":
                    raise ValueError("Missing thread context")
                if kind == "nativeVehicleKinematics":
                    if len(args) != 20:
                        raise ValueError("Kinematic signature changed")
                    names = args[1:10] + [copy[1]] + [v.removeprefix("&") for v in args[10:]]
                    shapes = [
                        [3],
                        [3],
                        [9],
                        [9, 3, 3],
                        [2, 8, 3],
                        [2, 4, 3],
                        [2, 3],
                        [6],
                        [6],
                        [17],
                        [17, 3, 3],
                        [17, 3],
                        [17, 3, 3],
                        [17, 3, 6],
                        [17, 3, 6],
                        [17, 3],
                        [17, 3],
                        [17, 3],
                        [17, 3],
                        [4, 3],
                    ]
                    function = "BobLib_liteVehicleKinematics("
                else:
                    if len(args) != 7:
                        raise ValueError("Vehicle terms signature changed")
                    data = records[args[1]]
                    names = (
                        [data[i] for i in (0, 1, 3, 2, 4, 5, 6, 7, 8, 9)]
                        + args[2:6]
                        + [copy[1], args[6].removeprefix("&")]
                    )
                    shapes = [
                        [17],
                        [17, 3, 3],
                        [17, 3, 3],
                        [17, 3],
                        [17, 3, 6],
                        [17, 3, 6],
                        [17, 3],
                        [17, 3],
                        [17, 3],
                        [17, 3],
                        [3],
                        [3],
                        [17, 3],
                        [17, 3],
                        [12, 12],
                        [12],
                    ]
                    function = "BobLib_assembleRelativeBodies(17,6,"
                if [arrays[n][1] for n in names] != shapes:
                    raise ValueError("Native kernel shape mismatch")
                lines.append("  " + function + ",".join(arrays[n][0] for n in names) + ");")
                continue
            # Preserve generated output initialization and bookkeeping only.
            if (
                stripped.startswith(("const int equationIndexes[", "threadData->lastEquationSolved ="))
                or re.fullmatch(
                    r"\(data->localData\[0\]->realVars\[\d+\]\s*\) = .*\.start.data\)\)\[0\];",
                    stripped,
                )
            ):
                lines.append(line)
            else:
                raise ValueError("Unsupported kernel statement: " + stripped[:120])
        count += 1
        return match[1] + "\n" + "\n".join(lines) + match[3]

    result = re.sub(
        r"(void \w+_eqFunction_\d+\(DATA \*data, threadData_t \*threadData\)\n\{)(.*?)(\n\})",
        equation,
        source,
        flags=re.S,
    )
    if count:
        result = '#include "model_includes.h"\n' + result
    return result, count
