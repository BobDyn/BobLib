"""List the strongest measured response or exclusion for each driver setting."""

import tool_paths  # noqa: F401

# isort: split
import argparse
import csv
import json
import xml.etree.ElementTree as ET
import zipfile
from pathlib import Path

from build_lite_direct_fmu import sha


def report(directory, destination):
    archive = directory / "LiteDirect.fmu"
    sweep = directory / "sensitivity.json"
    baseline = json.loads(sweep.read_text())
    conditional = json.loads((directory / "conditional.json").read_text())
    if (
        baseline["archive_sha256"] != sha(archive)
        or conditional["archive_sha256"] != sha(archive)
        or conditional["sweep_sha256"] != sha(sweep)
    ):
        raise ValueError("The sweep and paired tests must use the same archive")
    with zipfile.ZipFile(archive) as source:
        xml = ET.fromstring(source.read("modelDescription.xml"))
        excluded = json.loads(source.read("resources/boblib-build.json"))["inactive_parameters"]
    defaults = {
        v.get("name"): v.find("Real").get("start")
        for v in xml.findall("ModelVariables/ScalarVariable")
        if v.get("causality") == "parameter"
    }
    rows = {}
    for test in baseline["probes"]:
        for name, value in test["changes"].items():
            if name in rows or name in excluded:
                raise ValueError("Duplicate or excluded setting " + name)
            siblings = sorted(set(test["changes"]) - {name})
            rows[name] = dict(
                parameter=name,
                default=defaults[name],
                status=test["status"],
                scenario="drive-brake-steer",
                changed_with=", ".join(siblings),
                reference_value=defaults[name],
                tested_value=value,
                output=test.get("output"),
                peak_change=test.get("peak"),
                reason=test.get("error"),
            )
    if rows.keys() != defaults.keys():
        raise ValueError("Missing parameter measurements")
    for case, test in conditional["cases"].items():
        for name, change in test["changes"].items():
            row = rows[name]
            if change["peak"] > (row["peak_change"] or 0):
                row.update(
                    scenario=case,
                    reference_value=test["settings"].get(name, defaults[name]),
                    tested_value=change["value"],
                    output=change["output"],
                    peak_change=change["peak"],
                    changed_with="",
                    status="observed" if change["peak"] > 1e-6 else "unresolved",
                )
    if (
        sorted(k for k, v in rows.items() if v["status"] == "unresolved")
        != conditional["unresolved"]
    ):
        raise ValueError("Different unresolved parameter set")
    for name, reason in excluded.items():
        rows[name] = dict(parameter=name, status="excluded", reason=reason)
    with destination.open("w", newline="") as stream:
        writer = csv.DictWriter(
            stream, fieldnames=next(iter(rows.values())).keys(), lineterminator="\n"
        )
        writer.writeheader()
        writer.writerows(rows[k] for k in sorted(rows))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("destination", type=Path)
    report(**vars(parser.parse_args()))
