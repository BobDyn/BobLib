"""Run independent velocity slices with bounded native-process concurrency."""

from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path

from plot_native_ymd import plot


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("package", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--speeds", nargs="+", type=float, default=[10, 15, 20, 25])
    parser.add_argument("--workers", type=int, default=2)
    parser.add_argument("--jacobian-cache", action="store_true")
    args = parser.parse_args()
    import math

    if (
        args.workers < 1
        or args.workers > 8
        or any(not math.isfinite(s) or s <= 0 for s in args.speeds)
        or len(set(args.speeds)) != len(args.speeds)
    ):
        parser.error("Use distinct positive finite speeds and 1–8 workers")
    args.output.mkdir(parents=True, exist_ok=False)
    env = dict(os.environ, OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1")

    def run(speed):
        directory = args.output / f"v{speed:g}"
        command = [
            sys.executable,
            str(Path(__file__).resolve().parents[1] / "Tools/native/native_ymd.py"),
            str(args.package),
            str(directory),
            "--speed",
            str(speed),
        ]
        if args.jacobian_cache:
            command.append("--jacobian-cache")
        started = time.perf_counter()
        peak = 0
        with (args.output / f"v{speed:g}.log").open("w") as log:
            proc = subprocess.Popen(command, env=env, stdout=log, stderr=subprocess.STDOUT)
            timeout = False
            while proc.poll() is None:
                try:
                    for line in Path(f"/proc/{proc.pid}/status").read_text().splitlines():
                        if line.startswith("VmRSS:"):
                            peak = max(peak, int(line.split()[1]))
                except FileNotFoundError:
                    pass
                if time.perf_counter() - started > 300:
                    proc.kill()
                    proc.wait()
                    timeout = True
                time.sleep(0.1)
        result = dict(
            speed=speed,
            process_wall_s=time.perf_counter() - started,
            peak_rss_MiB=peak / 1024,
            exit_code=proc.returncode,
            timed_out=timeout,
            command=command,
        )
        path = directory / "report.json"
        if path.exists():
            report = json.loads(path.read_text())
            rows = report["cases"]
            result.update(
                requested=117,
                attempted=len(rows),
                accepted=sum(c["accepted"] for c in rows),
                solve_wall_s=report["wall_s"],
            )
        print(json.dumps(result), flush=True)
        return result

    started = time.perf_counter()
    results = []
    with ThreadPoolExecutor(max_workers=args.workers) as pool:
        for future in as_completed([pool.submit(run, speed) for speed in args.speeds]):
            results.append(future.result())
    wall = time.perf_counter() - started
    for result in results:
        if result.get("accepted", 0):
            plot(args.output / f"v{result['speed']:g}")
    results.sort(key=lambda r: r["speed"])
    report = dict(
        wall_s=wall,
        workers=args.workers,
        slices=results,
        scope="Batch includes process startup and result writes; excludes plotting and one-time compilation. Each native process uses one numerical thread.",
    )
    (args.output / "report.json").write_text(json.dumps(report, indent=2))
    options = "".join(
        f'<option value="v{r["speed"]:g}/index.html">{r["speed"]:g} m/s — {r.get("accepted", 0)}/117 accepted — {r["process_wall_s"]:.1f} s</option>'
        for r in results
        if r.get("accepted", 0)
    )
    first = next(
        (f"v{r['speed']:g}/index.html" for r in results if r.get("accepted", 0)), "about:blank"
    )
    page = f'''<!doctype html><html><meta charset="utf-8"><title>YMD velocity sweep</title><style>body{{font:16px system-ui;margin:20px}}iframe{{width:100%;height:1200px;border:0}}select{{font:inherit;padding:8px}}</style><h1>YMD velocity sweep</h1><p>{len(results)} speed slices · {args.workers} workers · {wall:.1f} s batch. <a href="report.json">Timing and memory report</a></p><label>Speed <select onchange="document.getElementById('slice').src=this.value">{options}</select></label><iframe id="slice" src="{first}"></iframe></html>'''
    (args.output / "index.html").write_text(page)
    print("BATCH", wall, flush=True)
    return 0 if all(r.get("accepted") == 117 and r["exit_code"] == 0 for r in results) else 1


if __name__ == "__main__":
    sys.exit(main())
