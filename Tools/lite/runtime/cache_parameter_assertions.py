"""Reuse successful parameter-only generated assertions with full value keys."""

import re
from pathlib import Path


def transform(source):
    if "BOB_PARAMETER_ASSERT_CACHE" in source:
        raise ValueError("Parameter assertion cache already installed")
    count = 0

    def patch(m):
        nonlocal count
        body = m[2]
        if "assert" not in body or re.search(r"(?:real|integer|boolean|string)Vars", body):
            return m[0]
        # Diagnostic formatting may mention initialization and time. Conditions
        # depending on either must be evaluated on every invocation.
        conditions = re.sub(
            r"^\s*(?:infoStreamPrintWithEquationIndexes|omc_assert_warning|omc_assert_withEquationIndexes)\([^\n]*\);\s*$",
            "",
            body,
            flags=re.M,
        )
        if re.search(r"\binitial\s*\(|\btimeValue\b|\b(?:sample|terminal)\s*\(", conditions):
            return m[0]
        keys = {
            kind: set(map(int, re.findall(kind + r"Parameter\[(\d+)\]", body)))
            for kind in ["real", "integer", "boolean"]
        }
        if not any(keys.values()) or "stringParameter" in body:
            return m[0]
        if len(re.findall(r"(?:real|integer|boolean)Parameter\[", body)) != sum(
            len(re.findall(kind + r"Parameter\[\d+\]", body)) for kind in keys
        ):
            return m[0]
        for line in body.splitlines():
            if "_array_create(" not in line or "Parameter" not in line:
                continue
            ref = re.search(r"(real|integer|boolean)Parameter\[(\d+)\]", line)
            dims = list(map(int, re.findall(r"\(_index_t\)(\d+)", line)))
            if ref is None or not dims:
                return m[0]
            size = 1
            for dim in dims:
                size *= dim
            if size > 4096:
                return m[0]
            keys[ref[1]].update(range(int(ref[2]), int(ref[2]) + size))
        ranges = []
        for kind, indices in keys.items():
            for index in sorted(indices):
                if ranges and ranges[-1][0] == kind and ranges[-1][1] + ranges[-1][2] == index:
                    k, a, n = ranges[-1]
                    ranges[-1] = (k, a, n + 1)
                else:
                    ranges.append((kind, index, 1))
        declaration = "\n  /* BOB_PARAMETER_ASSERT_CACHE: invalidate on every referenced value. */\n  static _Thread_local int bob_assert_valid;\n"
        check = []
        copies = []
        for i, (kind, start, size) in enumerate(ranges):
            name = f"bob_assert_key{i}"
            expr = f"data->simulationInfo->{kind}Parameter+{start}"
            declaration += f"  static _Thread_local modelica_{kind} {name}[{size}];\n"
            check.append(f"!memcmp({name},{expr},sizeof({name}))")
            copies.append(f"    memcpy({name},{expr},sizeof({name}));\n")
        equation = re.search(r"_eqFunction_(\d+)\(", m[1])[1]
        declaration += (
            "  if(bob_assert_valid && "
            + " && ".join(check)
            + f") {{threadData->lastEquationSolved={equation};return;}}\n  bob_assert_valid=0;\n"
        )
        suffix = (
            "\n  if(!data->simulationInfo->needToReThrow) {\n"
            + "".join(copies)
            + "    bob_assert_valid=1;\n  }"
        )
        count += 1
        return m[1] + declaration + body + suffix + m[3]

    result = re.sub(
        r"(void \w+_eqFunction_\d+\(DATA \*data, threadData_t \*threadData\)\n\{)(.*?)(\n\})",
        patch,
        source,
        flags=re.S,
    )
    if not count:
        raise ValueError("No parameter-only assertions found")
    return result, count


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    args = parser.parse_args()
    source, count = transform(args.source.read_text())
    args.source.write_text(source)
    print(f"Cached {count} parameter-only assertions")
