#!/usr/bin/env python3
"""Run isolated native MBD maneuver sweeps and export an offline Plotly report."""

from __future__ import annotations

import argparse
import concurrent.futures
import hashlib
import html
import json
import math
import subprocess
import sys
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import plotly.graph_objects as go
from benchmark_response_solvers import audit, environment
from plotly.colors import qualitative
from plotly.subplots import make_subplots


def harmonic(t, y, frequency, *, detrend=False):
    """Fit a fundamental and offset; optionally remove a known secular trend."""
    w = 2 * np.pi * frequency
    columns = [np.sin(w * t), np.cos(w * t), np.ones(len(t))]
    if detrend:
        columns.append(t - t.mean())
    x = np.column_stack(columns)
    c = np.linalg.lstsq(x, y, rcond=None)[0]
    amplitude = float(np.hypot(*c[:2]))
    return dict(
        amplitude=amplitude,
        phase=float(np.degrees(np.arctan2(c[1], c[0]))),
        offset=float(c[2]),
        drift_per_cycle=float(c[3] / frequency) if detrend else None,
        distortion=float(np.sqrt(np.mean((y - x @ c) ** 2)) / max(amplitude / np.sqrt(2), 1e-12)),
    )


def analyze(path, case):
    raw = np.genfromtxt(path, delimiter=",", names=True)
    # Retain the post-event value for duplicate timestamps.
    _, reverse = np.unique(raw["time"][::-1], return_index=True)
    raw = raw[np.sort(len(raw) - 1 - reverse)]
    signals = ["frSteerCmd", "accY", "yawVel", "roll", "sideslip", "velX"]
    t = np.arange(raw["time"][0], raw["time"][-1], 0.002)
    data = {s: np.interp(t, raw["time"], raw[s]) for s in signals}
    result = dict(time=t[::5].tolist(), **{s: v[::5].tolist() for s, v in data.items()})
    metrics = {}
    if (
        case["kind"] == "sine"
        and case.get("solver_completed", False)
        and raw["time"][-1] >= case["stop"] - 0.01
    ):
        f = case["frequency"]
        end = 1 + case["cycles"] / f
        for signal in signals[:5]:
            fits = []
            for cycle in range(3, 0, -1):
                cycle_time = np.linspace(
                    end - cycle / f, end - (cycle - 1) / f, 1024, endpoint=False
                )
                cycle_values = np.interp(cycle_time, raw["time"], raw[signal])
                fits.append(harmonic(cycle_time, cycle_values, f))
            amplitudes = np.array([v["amplitude"] for v in fits])
            phases = np.unwrap(np.radians([v["phase"] for v in fits]))
            variation = float(np.ptp(amplitudes) / max(amplitudes.mean(), 1e-12))
            phase_span = float(np.degrees(np.ptp(phases)))
            drift = float(np.ptp([v["offset"] for v in fits]) / max(amplitudes.mean(), 1e-12))
            metrics[signal] = dict(
                **fits[-1],
                amplitude_variation=variation,
                phase_span_deg=phase_span,
                relative_drift=drift,
                repeatable=bool(variation < 0.02 and phase_span < 2 and drift < 0.02),
            )
        reference = metrics["frSteerCmd"]
        for s in signals[1:5]:
            m = metrics[s]
            m["gain"] = m["amplitude"] / reference["amplitude"]
            m["phase_relative_deg"] = (m["phase"] - reference["phase"] + 180) % 360 - 180
    return result, metrics


def render(output, cases, duration, workers):
    figures = []
    cases.sort(key=lambda c: (c["kind"], c["amplitude_deg"], c.get("frequency", 0)))
    colors = {c["name"]: qualitative.Dark24[i % 24] for i, c in enumerate(cases)}
    for kind in ["step", "sine"]:
        fig = make_subplots(
            rows=3,
            cols=2,
            subplot_titles=[
                "Steering (deg)",
                "Lateral acceleration (m/s²)",
                "Yaw rate (rad/s)",
                "Roll (deg)",
                "Sideslip (deg)",
                "Forward speed (m/s)",
            ],
        )
        for case in cases:
            if case["kind"] != kind or not (output / case["name"] / "result.csv").exists():
                continue
            traces, metrics = analyze(output / case["name"] / "result.csv", case)
            case["frequency_response"] = metrics
            for i, s in enumerate(["frSteerCmd", "accY", "yawVel", "roll", "sideslip", "velX"]):
                factor = 180 / np.pi if s in ["frSteerCmd", "roll", "sideslip"] else 1
                fig.add_trace(
                    go.Scatter(
                        x=traces["time"],
                        y=np.array(traces[s]) * factor,
                        name=case["name"],
                        line=dict(color=colors[case["name"]]),
                        legendgroup=case["name"],
                        showlegend=i == 0,
                    ),
                    row=i // 2 + 1,
                    col=i % 2 + 1,
                )
        fig.update_xaxes(title_text="Time (s)")
        fig.update_layout(
            title=f"{kind.title()} responses · 15 m/s", height=1000, template="plotly_white"
        )
        figures.append(fig)
    fig = make_subplots(
        rows=2,
        cols=2,
        subplot_titles=[
            "Lateral acceleration gain ((m/s²)/rad)",
            "Yaw rate gain (1/s)",
            "Lateral acceleration phase (deg)",
            "Yaw rate phase (deg)",
        ],
    )
    for amplitude in sorted({c["amplitude_deg"] for c in cases if c["kind"] == "sine"}):
        group = sorted(
            [
                c
                for c in cases
                if c["kind"] == "sine"
                and c["amplitude_deg"] == amplitude
                and c.get("frequency_response")
            ],
            key=lambda c: c["frequency"],
        )
        for col, signal in enumerate(["accY", "yawVel"], 1):
            for row, key in [(1, "gain"), (2, "phase_relative_deg")]:
                fig.add_trace(
                    go.Scatter(
                        x=[c["frequency"] for c in group],
                        y=[c["frequency_response"][signal][key] for c in group],
                        mode="lines+markers",
                        name=f"{amplitude:g}°",
                        legendgroup=str(amplitude),
                        showlegend=col == 1 and row == 1,
                        marker=dict(
                            symbol=[
                                "circle" if c["frequency_response"][signal]["repeatable"] else "x"
                                for c in group
                            ],
                            size=10,
                        ),
                        text=[
                            f"{c['name']}: repeatable={c['frequency_response'][signal]['repeatable']}; residual/fundamental RMS={c['frequency_response'][signal]['distortion']:.3g}"
                            for c in group
                        ],
                    ),
                    row=row,
                    col=col,
                )
    fig.update_xaxes(type="log", title_text="Frequency (Hz)")
    fig.update_layout(
        title="Fundamental response to measured steering command · × = not cycle-converged",
        height=750,
        template="plotly_white",
    )
    figures.insert(0, fig)
    text = f"<h1>Native MBD steering sweep</h1><p>15 m/s; {len(cases)} cases; {workers} workers; batch {duration:.1f} s. Native DASSL, tolerance 1e-6, cached hybrid nonlinear solver. Steps have a 20 ms rise; sinusoids run for eight cycles after t=1 s. Gain uses steering command in radians, not road-wheel angle.</p><p>Cycle repeatability requires the final three cycles to agree within 2% amplitude, 2° phase, and 2% amplitude in cycle-mean variation. Crosses are provisional. Finite-amplitude fundamentals are not proof of a linear transfer function. Hover and click legends to inspect cases.</p>"
    text += "<table><tr><th>Case</th><th>Outcome</th><th>Wall time (s)</th><th>Peak RSS (MiB)</th><th>Raw data</th></tr>"
    for case in cases:
        name = html.escape(case["name"])
        text += f"<tr><td>{name}</td><td>{html.escape(case['termination_reason'])}</td><td>{case['wall_s']:.2f}</td><td>{case['peak_rss_MiB']:.1f}</td><td><a href='{name}/result.csv'>CSV</a></td></tr>"
    text += '</table><p><a href="report.json">Full numerical report and provenance</a></p>'
    text += "".join(
        f.to_html(full_html=False, include_plotlyjs=(i == 0)) for i, f in enumerate(figures)
    )
    (output / "index.html").write_text(
        '<!doctype html><html><meta charset="utf-8"><title>MBD response sweep</title><style>body{font:16px system-ui;max-width:1500px;margin:30px auto;padding:0 20px;color:#17212b}td,th{padding:5px 15px;text-align:left;border-bottom:1px solid #ddd}table{border-collapse:collapse}</style><body>'
        + text
        + "</body></html>"
    )


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--build-dir", type=Path, required=True)
    p.add_argument("--solver-cache", type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--workers", type=int, default=4)
    args = p.parse_args()
    if not 1 <= args.workers <= 8:
        p.error("workers must be 1–8")
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    build = args.build_dir.resolve()
    binary = build / "vehicle"
    variables = {
        v.get("name"): v for v in ET.parse(build / "vehicle_init.xml").findall(".//ScalarVariable")
    }
    env = environment(args.solver_cache)
    env.update(OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1")
    jobs = []
    for amplitude, frequencies in [(2, [0.25, 0.5, 0.75, 1, 1.5, 2, 3, 4]), (5, [0.5, 1, 2])]:
        for f in frequencies:
            jobs.append(
                dict(
                    name=f"sine-{amplitude}deg-{f:g}Hz",
                    kind="sine",
                    frequency=f,
                    cycles=8,
                    amplitude_deg=amplitude,
                    stop=1 + 8 / f + 0.001,
                    overrides={
                        "initialVel": 15,
                        "driver.useMode": 1,
                        "driver.steerStart": 1,
                        "driver.steerAmp": math.radians(amplitude),
                        "driver.steerFreq": f,
                    },
                )
            )
    for amplitude in [-10, -5, -2, 2, 5, 10]:
        jobs.append(
            dict(
                name=f"step-{amplitude}deg",
                kind="step",
                amplitude_deg=amplitude,
                stop=8,
                overrides={
                    "initialVel": 15,
                    "driver.useMode": 2,
                    "driver.steerStart": 1,
                    "driver.frRampSteerHeight": math.radians(amplitude),
                    "driver.stepDuration": 0.02,
                },
            )
        )
    for case in jobs:
        for key in case["overrides"]:
            if key not in variables or variables[key].get("isValueChangeable") != "true":
                raise ValueError(f"Override not available: {key}")

    def run(case):
        work = output / case["name"]
        work.mkdir(exist_ok=True)
        override = work / "overrides.txt"
        override.write_text("".join(f"{k}={v}\n" for k, v in case["overrides"].items()))
        command = [
            str(binary),
            f"-overrideFile={override}",
            f"-r={work / 'result.csv'}",
            "-startTime=0",
            f"-stopTime={case['stop']}",
            "-stepSize=0.002",
            "-s=dassl",
            "-tolerance=1e-6",
            "-jacobian=internalNumerical",
            "-nls=hybrid",
            "-lv=LOG_STATS",
            "-variableFilter=time|terminationStatus|frSteerCmd|accX|accY|Fz_.*|roll|sideslip|velX|yawVel",
        ]
        case["command"] = command
        started = time.monotonic()
        peak = 0
        with (work / "run.log").open("w") as log:
            proc = subprocess.Popen(
                command, cwd=build, env=env, stdout=log, stderr=subprocess.STDOUT
            )
            while proc.poll() is None:
                try:
                    status = Path(f"/proc/{proc.pid}/status").read_text()
                    for line in status.splitlines():
                        if line.startswith("VmRSS:"):
                            peak = max(peak, int(line.split()[1]))
                except FileNotFoundError:
                    pass
                if time.monotonic() - started > 480:
                    proc.kill()
                    proc.wait()
                    case["timed_out"] = True
                time.sleep(0.1)
            case["exit_code"] = proc.returncode
        case.update(wall_s=time.monotonic() - started, peak_rss_MiB=peak / 1024)
        case.update(audit(work, case))
        print(
            case["name"],
            round(case["wall_s"], 2),
            case["termination_reason"],
            f"{peak / 1024:.1f} MiB",
            flush=True,
        )
        (work / "case.json").write_text(json.dumps(case, indent=2))
        return case

    started = time.monotonic()
    # Pilot establishes per-process memory before launching the remaining workers.
    results = [run(jobs.pop(-3))]
    with concurrent.futures.ThreadPoolExecutor(max_workers=args.workers) as pool:
        for future in concurrent.futures.as_completed(
            [pool.submit(run, c) for c in sorted(jobs, key=lambda c: -c["stop"])]
        ):
            results.append(future.result())
    elapsed = time.monotonic() - started
    render(output, results, elapsed, args.workers)
    report = dict(
        wall_s=elapsed,
        workers=args.workers,
        binary_sha256=hashlib.sha256(binary.read_bytes()).hexdigest(),
        init_sha256=hashlib.sha256((build / "vehicle_init.xml").read_bytes()).hexdigest(),
        solver_cache=json.loads((args.solver_cache / "manifest.json").read_text()),
        cases=results,
    )
    (output / "report.json").write_text(json.dumps(report, indent=2))
    print("REPORT", output / "index.html", "BATCH", elapsed, flush=True)
    return 0 if all(c["solver_completed"] for c in results) else 1


if __name__ == "__main__":
    sys.exit(main())
