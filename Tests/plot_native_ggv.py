"""Export native GGV evidence without closing gaps or mixing older FMU results."""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import matplotlib
import numpy as np

matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import to_hex


def samples(report):
    rows = []
    for ray in report['rays']:
        speed = ray['speed']
        boundary = ray.get('boundary')
        feasible = [a for a in ray.get('attempts', [])
                    if a.get('accepted') and a.get('speed') == speed]
        if ray.get('best_feasible', {}).get('accepted'):
            feasible.append(ray['best_feasible'])
        best = max(feasible, key=lambda a: np.hypot(a['ax'], a['ay']), default={})
        point = boundary or best
        rows.append(dict(speed=speed, angle=ray['angle'], status=ray['status'],
                         resolved=boundary is not None, ax=point.get('ax'), ay=point.get('ay'),
                         radius=float(np.hypot(point['ax'],point['ay'])) if point else None,
                         residual_max=point.get('residual_max'),
                         wall_s=ray['process_wall_s']))
    return rows


def export(report_path, output, min_speed=None):
    report = json.loads(report_path.read_text())
    rows = samples(report)
    if min_speed is not None:
        rows = [row for row in rows if row['speed'] >= min_speed]
    if not rows:
        raise ValueError('No samples remain in the requested speed range')
    output.mkdir(parents=True, exist_ok=True)
    with (output/'ggv.csv').open('w') as stream:
        writer = csv.DictWriter(stream,fieldnames=list(rows[0]),lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)
    speeds = sorted({r['speed'] for r in rows})
    colors = plt.cm.viridis(np.linspace(.1,.9,len(speeds)))
    resolved = sum(r['resolved'] for r in rows)
    title = f'Native DAE GGV: {resolved}/{len(rows)} local endpoints'
    timing = f"Measured generation: {report['wall_s']/60:.2f} min · {report['workers']} workers · compilation excluded"
    if 'recovery_wall_s' in report:
        timing=(f"{report['fresh_wall_s']/60:.2f} min fresh + {report['recovery_wall_s']/60:.2f} min seeded recovery · "
                f"{report['workers']} workers\nAll endpoints re-solved natively; recovery uses prior continuous solutions as guesses")
    if min_speed is not None:
        timing += f'\nShowing speeds ≥ {min_speed:g} m/s; timings cover the original full sweep'
    if 'angular_refinement_wall_s' in report:
        timing += (f"\nLatest angular refinement: {report['angular_refinement_wall_s']/60:.2f} min · "
                   f"{report['angular_refinement_workers']} workers")
        if 'angular_refinement_total_wall_s' in report:
            timing += f"; cumulative refinement {report['angular_refinement_total_wall_s']/60:.2f} min"
    if 'targeted_repair_wall_s' in report:
        timing += (f"\nTargeted gap repair: {report['targeted_repair_wall_s']:.2f} s · "
                   f"{report['targeted_repair_workers']} workers; cold native solves")
    if 'gap_closure_wall_s' in report:
        timing += f"\nAdditional gap closure: {report['gap_closure_wall_s']:.2f} s across separate batches; transient validation separate"
    if 'transient_validation' in report:
        validation = report['transient_validation']
        timing += (f"\nShort native transients (≤0.1 s): {validation['numerically_reproduced']}/{validation['requested']} reproduced; "
                   f"{validation['accepted']} within limits, {validation['rpm_boundary_exits']} RPM-limit exits")
    fig = plt.figure(figsize=(14,7),layout='constrained')
    plane = fig.add_subplot(121)
    space = fig.add_subplot(122,projection='3d')
    for speed,color in zip(speeds,colors,strict=True):
        points = sorted((r for r in rows if r['speed']==speed),key=lambda r:r['angle'])
        plane.plot([],[],color=color,label=f'{speed:g} m/s')
        for point in points:
            if point['ax'] is None:
                continue
            marker = 'o' if point['status']=='verified_local_peak' else '^' if point['resolved'] else 'x'
            plane.scatter(point['ay'],point['ax'],color=color,marker=marker,s=22)
            space.scatter(point['ay'],point['ax'],speed,color=color,marker=marker,s=16)
        for a,b in zip(points,points[1:]+points[:1],strict=True):
            if a['resolved'] and b['resolved']:
                plane.plot([a['ay'],b['ay']],[a['ax'],b['ax']],color=color,lw=.9)
                space.plot([a['ay'],b['ay']],[a['ax'],b['ax']],[speed,speed],color=color,lw=.8)
    plane.set(xlabel='Lateral acceleration [m/s²]',ylabel='Longitudinal acceleration [m/s²]',
              title='Circles: audited peaks · triangles: operating bounds\n×: feasible interior point; boundary unresolved')
    plane.grid(alpha=.2)
    plane.axhline(0,color='.6',lw=.6)
    plane.axvline(0,color='.6',lw=.6)
    plane.set_aspect('equal',adjustable='datalim')
    plane.legend(fontsize=8,ncol=2)
    space.set(xlabel='Lateral [m/s²]',ylabel='Longitudinal [m/s²]',zlabel='Speed [m/s]',
              title=('Sampled boundaries; no surface interpolation' if resolved == len(rows)
                     else 'Gaps remain open; no surface fitted across missing points'))
    space.view_init(elev=24,azim=-55)
    fig.suptitle(title+'\n'+timing,fontsize=13)
    fig.savefig(output/'ggv.png',dpi=180)
    fig.savefig(output/'ggv.pdf')
    plt.close(fig)
    # Self-contained browser artifact; no network or external JavaScript required.
    import plotly.graph_objects as go
    chart = go.Figure()
    for speed,color in zip(speeds,colors,strict=True):
        points = sorted((r for r in rows if r['speed']==speed),key=lambda r:r['angle'])
        ordered = points+[points[0]]
        chart.add_trace(go.Scatter3d(
            x=[p['ay'] if p['resolved'] else None for p in ordered],
            y=[p['ax'] if p['resolved'] else None for p in ordered],
            z=[speed if p['resolved'] else None for p in ordered],
            mode='lines+markers',name=f'{speed:g} m/s',connectgaps=False,
            line=dict(color=to_hex(color),width=3),marker=dict(size=3,color=to_hex(color)),
            text=[p['status'] for p in ordered],
            hovertemplate='Ay %{x:.3f} m/s²<br>Ax %{y:.3f} m/s²<br>V %{z:g} m/s<br>%{text}<extra></extra>'))
        missing=[p for p in points if not p['resolved'] and p['ax'] is not None]
        chart.add_trace(go.Scatter3d(x=[p['ay'] for p in missing],y=[p['ax'] for p in missing],
            z=[speed]*len(missing),mode='markers',showlegend=False,name='Unresolved boundary',
            marker=dict(symbol='x',size=4,color=to_hex(color)),text=[p['status'] for p in missing],
            hovertemplate='Interior feasible point; boundary unresolved<br>Ay %{x:.3f}<br>Ax %{y:.3f}<br>V %{z:g}<br>%{text}<extra></extra>'))
    chart.update_layout(title=title+'<br><sup>'+timing.replace('\n','<br>')+'; crosses mark unresolved directions</sup>',
        scene=dict(xaxis_title='Lateral acceleration [m/s²]',yaxis_title='Longitudinal acceleration [m/s²]',
                   zaxis_title='Speed [m/s]'),height=850,template='plotly_white')
    chart.write_html(output/'ggv.html',include_plotlyjs=True,full_html=True)


if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('report',type=Path)
    parser.add_argument('output',type=Path)
    parser.add_argument('--min-speed',type=float,help='Minimum displayed/exported speed in m/s; raw report is unchanged')
    args=parser.parse_args()
    export(args.report,args.output,args.min_speed)
