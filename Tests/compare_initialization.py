"""Compare each initialized variable of a fixture with a checkout of the parent commit."""

from __future__ import annotations

import argparse
import csv
import math
import tempfile
from pathlib import Path

import modelica_initialization_checks as init

ROOT = Path(__file__).resolve().parents[1]
BASELINE = "Tests/modelica_initialization_baseline.csv"
RTOL, ATOL = 1e-9, 1e-8  # As in test_modelica_initialization.py


def initialize(
    checkout: Path, model: str, timeout_s: int
) -> tuple[init.InitializationMetrics, dict[str, float]]:
    with tempfile.TemporaryDirectory() as work:
        script = init.render_mos(checkout / "BobLib", Path(work), model, "init")
        init.run_omc(script, model, timeout_s=timeout_s)
        result = Path(work) / "init_res.csv"
        with result.open(newline="", encoding="utf-8") as handle:
            row = next(csv.DictReader(handle))
        values = {}
        for name, text in row.items():
            if name == "time":
                continue
            try:
                values[name] = float(text)
            except (TypeError, ValueError):
                continue
        return init.metrics_from_result(model, result), values


def same(a: float, b: float) -> bool:
    return (math.isnan(a) and math.isnan(b)) or math.isclose(a, b, rel_tol=RTOL, abs_tol=ATOL)


def report(model: str, before: dict[str, float], after: dict[str, float]) -> None:
    changed = sorted(n for n in before.keys() & after.keys() if not same(before[n], after[n]))
    added = sorted(after.keys() - before.keys())
    removed = sorted(before.keys() - after.keys())
    print(f"\n{model}: {len(before.keys() & after.keys())} shared, {len(changed)} changed, "
          f"{len(added)} added, {len(removed)} removed")
    for name in changed:
        print(f"  changed {name}: {before[name]:.17g} -> {after[name]:.17g}")
    for name in added:
        print(f"  added   {name} = {after[name]:.17g}")
    for name in removed:
        print(f"  removed {name} = {before[name]:.17g}")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("parent", type=Path, help="checkout of the commit before the change")
    parser.add_argument("models", nargs="+", help="fixture names")
    parser.add_argument("--timeout-s", type=int, default=init.DEFAULT_TIMEOUT_S)
    parser.add_argument("--write", action="store_true", help="replace only these baseline rows")
    args = parser.parse_args()
    parent = args.parent.resolve()
    recorded = init.read_baseline(parent / BASELINE)
    rows = init.read_baseline(ROOT / BASELINE)

    for model in args.models:
        before: dict[str, float] = {}
        if model in recorded:
            metrics, before = initialize(parent, model, args.timeout_s)
            try:
                init.assert_matches_baseline(metrics, recorded[model], rtol=RTOL, atol=ATOL)
            except AssertionError as exc:
                parser.exit(1, f"The parent does not match its own baseline row. {exc}\n")
        rows[model], after = initialize(ROOT, model, args.timeout_s)
        report(model, before, after)

    if args.write:
        catalog = set(init.test_fixture_models(ROOT / "BobLib"))
        init.write_baseline(ROOT / BASELINE, [r for name, r in rows.items() if name in catalog])


if __name__ == "__main__":
    main()
