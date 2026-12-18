#!/usr/bin/env python3
"""Plot accepted YMD points; preserve gaps and show unresolved grid locations."""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import plotly.graph_objects as go
from plotly.subplots import make_subplots


def plot(directory):
    report = json.loads((directory / "report.json").read_text())
    rows = report["cases"]
    speed = report.get("speed", next(r["speed"] for r in rows if r["accepted"]))
    good = [r for r in rows if r["accepted"]]
    fig = make_subplots(
        rows=1,
        cols=2,
        subplot_titles=["Yaw moment vs lateral acceleration", "Steering / sideslip coverage"],
        column_widths=[0.73, 0.27],
        horizontal_spacing=0.09,
    )
    for group, sort, color, label in [
        ("beta_deg", "steering_deg", "#1976b9", "Constant sideslip"),
        ("steering_deg", "beta_deg", "#d45b32", "Constant steering"),
    ]:
        for i, value in enumerate(sorted({round(r[group], 9) for r in rows})):
            points = sorted(
                [r for r in rows if abs(r[group] - value) < 1e-8], key=lambda r: r[sort]
            )
            fig.add_trace(
                go.Scatter(
                    x=[r.get("ay") if r["accepted"] else None for r in points],
                    y=[r.get("yaw_moment_Nm") if r["accepted"] else None for r in points],
                    mode="lines+markers",
                    connectgaps=False,
                    line=dict(color=color, width=1.5),
                    marker=dict(size=4),
                    name=label,
                    legendgroup=group,
                    showlegend=i == 0,
                    text=[
                        f"β={r['beta_deg']:.3g}° · steering={r['steering_deg']:.3g}°<br>"
                        + (
                            f"pedal={r['pedal']:.4f} · {'locked' if r['locked'] else 'sliding'} differential<br>residual={r['residual_max']:.2g}"
                            if r["accepted"]
                            else "Unresolved"
                        )
                        for r in points
                    ],
                    hovertemplate="%{text}<br>ay=%{x:.3f} m/s²<br>Mz=%{y:.2f} N·m<extra></extra>",
                ),
                row=1,
                col=1,
            )
    for accepted, color, symbol in [(True, "#19855b", "circle"), (False, "#b82436", "x")]:
        points = [r for r in rows if r["accepted"] == accepted]
        fig.add_trace(
            go.Scatter(
                x=[r["beta_deg"] for r in points],
                y=[r["steering_deg"] for r in points],
                mode="markers",
                marker=dict(color=color, symbol=symbol, size=8),
                name="Accepted" if accepted else "Unresolved",
                text=[
                    r.get("error", "Friction / physical check rejected")
                    if not accepted
                    else f"ay={r['ay']:.3f}, Mz={r['yaw_moment_Nm']:.1f}"
                    for r in points
                ],
                hovertemplate="β=%{x}° · steering=%{y}°<br>%{text}<extra></extra>",
            ),
            row=1,
            col=2,
        )
    fig.add_hline(y=0, line_dash="dash", line_color="#555", row=1, col=1)
    fig.update_xaxes(title_text="Path lateral acceleration (m/s²)", row=1, col=1)
    fig.update_yaxes(title_text="Yaw moment demand, −holding torque (N·m)", row=1, col=1)
    fig.update_xaxes(title_text="Sideslip β (deg)", row=1, col=2)
    fig.update_yaxes(title_text="Steering command (deg)", row=1, col=2)
    fig.update_layout(
        title=f"Full MBD yaw-moment diagram · {speed:g} m/s",
        template="plotly_white",
        height=800,
        legend=dict(orientation="h", y=-0.18),
    )
    validation_link = (
        ' · <a href="validation.json">Local validation</a>'
        if (directory / "validation.json").exists()
        else ""
    )
    intro = f"""<h1>Yaw-moment diagram</h1><p>{len(good)}/{len(rows)} points accepted · {report["wall_s"]:.1f} s including initialization and recovery · one worker. Speed {speed:g} m/s, zero path-longitudinal acceleration. Steering is command angle, not road-wheel angle.</p>
<p>The exported Modelica DAE solves body pose, suspension, tire relaxation, wheel speeds, drivetrain and pedal demand at imposed sideslip and steering. A pure world-vertical holding torque maintains constant curvature. The vertical axis is its opposite; the zero line is free cornering. Positive moment is about world +Z. No reduced vehicle model or fixed yaw inertia is used.</p>
<p>Blue lines hold sideslip; orange lines hold steering. Missing solutions remain gaps and red crosses; they are not proven physical limits. Click the legend to isolate a family. This is a local, restrained-yaw map of one calibration, not a measured vehicle validation or a guarantee of transient reachability. Friction may admit multiple branches; the displayed map selects one admissible solution at each point.</p><p><a href="ymd.csv">Download CSV</a> · <a href="ymd.png">PNG plot</a> · <a href="report.json">Full results and export hashes</a>{validation_link}</p>"""
    (directory / "index.html").write_text(
        '<!doctype html><html><meta charset="utf-8"><title>MBD yaw-moment diagram</title><style>body{font:16px system-ui;margin:30px auto;padding:0 24px;max-width:1550px;color:#17212b}</style><body>'
        + intro
        + fig.to_html(full_html=False, include_plotlyjs=True)
        + "</body></html>"
    )
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    static, ax = plt.subplots(figsize=(10, 7))
    for key, order, color, label in [
        ("beta_deg", "steering_deg", "#1976b9", "Constant sideslip"),
        ("steering_deg", "beta_deg", "#d45b32", "Constant steering"),
    ]:
        for i, value in enumerate(sorted({round(c[key], 9) for c in rows})):
            group = sorted([c for c in rows if abs(c[key] - value) < 1e-8], key=lambda c: c[order])
            ax.plot(
                [c.get("ay", float("nan")) if c["accepted"] else float("nan") for c in group],
                [
                    c.get("yaw_moment_Nm", float("nan")) if c["accepted"] else float("nan")
                    for c in group
                ],
                ".-",
                color=color,
                lw=0.9,
                ms=3,
                label=label if i == 0 else None,
            )
    ax.axhline(0, color="gray", lw=0.8, ls="--")
    ax.set(
        xlabel="Path lateral acceleration (m/s²)",
        ylabel="Yaw moment demand (N·m)",
        title=f"Full MBD yaw-moment diagram · {speed:g} m/s",
    )
    ax.grid(alpha=0.2)
    ax.legend()
    static.tight_layout()
    static.savefig(directory / "ymd.png", dpi=150)
    plt.close(static)
    fields = [
        "beta_deg",
        "steering_deg",
        "accepted",
        "ay",
        "yaw_moment_Nm",
        "holding_torque_Nm",
        "pedal",
        "yaw_rate",
        "locked",
        "residual_max",
        "wall_s",
        "error",
    ]
    with (directory / "ymd.csv").open("w") as file:
        writer = csv.DictWriter(file, fieldnames=fields, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(rows)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    plot(parser.parse_args().directory)
