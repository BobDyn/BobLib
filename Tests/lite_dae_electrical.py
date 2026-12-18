"""Recognize the exported battery and inverter block for endpoint initialization."""

import re


def electrical_targets(expressions):
    """Resolve OMC common subexpressions by their producing balances."""
    expressions = list(expressions)

    def intermediate(prefix):
        matches = [expr.rsplit(" - ", 1)[-1] for expr in expressions if expr.startswith(prefix)]
        if len(matches) != 1 or not re.fullmatch(r"\$cse\d+", matches[0]):
            raise ValueError(f"Unrecognized electrical intermediate for {prefix}")
        return matches[0]

    resistance = intermediate("max(battery.battery.R0_cell, battery.battery.R_eps) - ")
    limit = intermediate("min(inverter.inverter.pInverter.P_dc_max_mot, inverter.inverter.V_abs * ")
    available = intermediate(f"max(0.0, {limit} - inverter.inverter.P_standby_active) - ")
    return [
        "battery.battery.R0_cell",
        resistance,
        "battery.battery.R0_pack",
        "battery.v",
        "inverter.inverter.V_abs",
        limit,
        available,
        "inverter.inverter.P_mot_from_dc",
        "inverter.P_mot_max_active",
        "inverter.inverter.P_regen_dc_sink",
        "inverter.P_reg_max_active",
        "inverter.P_out",
        "inverter.inverter.P_dc_cmd",
        "battery.i",
    ]


def predictor_header(system, package):
    source = "\n".join(p.read_text() for p in (package / "_build").glob("model_16dae*.c"))
    equations = dict(
        (int(row), expression) for row, expression in re.findall(r"\$DAEres(\d+) = (.*)", source)
    )
    names = electrical_targets(equations.values())
    rows = []
    for name in names:
        if name == "battery.v":
            expected = "battery.battery.v_oc_pack - battery.v - battery.battery.v_rc - battery.i * battery.battery.R0_pack"
            matches = [row for row, expression in equations.items() if expression == expected]
        elif name == "battery.i":
            expected = "inverter.inverter.P_dc_cmd - battery.i * inverter.inverter.V_abs"
            matches = [row for row, expression in equations.items() if expression == expected]
        else:
            matches = [
                row for row, expression in equations.items() if expression.endswith(" - " + name)
            ]
        if len(matches) != 1:
            raise ValueError(f"Unrecognized electrical balance for {name}")
        rows.append(matches[0])
    for key in ("driveline_projection", "chassis_projection"):
        extra = system.metadata.get(key, {})
        names += extra.get("targets", [])
        rows += extra.get("rows", [])
    if len(set(names)) != len(names) or len(set(rows)) != len(rows):
        raise ValueError("Overlapping algebraic projection blocks")
    columns = [system.nx + list(system.algebraic_names).index(name) for name in names]
    header = f"#define ELECTRICAL_COUNT {len(rows)}\n"
    for name, values in [("electrical_rows", rows), ("electrical_columns", columns)]:
        header += "static const int " + name + "[]={" + ",".join(map(str, values)) + "};\n"
    header += f"#define ELECTRICAL_VOLTAGE_COLUMN {columns[4]}\n"
    return header
