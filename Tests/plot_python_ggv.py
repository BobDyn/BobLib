"""Plot sampled local GGV boundaries; leave unresolved directions visibly open."""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import matplotlib
import numpy as np

matplotlib.use('Agg')
import matplotlib.pyplot as plt


def plot(report_path, output):
    report = json.loads(report_path.read_text())
    output.mkdir(parents=True, exist_ok=True)
    rows = []
    for ray in report['rays']:
        boundary = ray.get('boundary') or {}
        feasible = [a for a in ray['attempts'] if a.get('accepted')]
        best = max(feasible, key=lambda a: np.hypot(a['ax'], a['ay'])) if feasible else {}
        rows.append(dict(speed=ray['speed'], angle_degrees=ray['angle_degrees'],
                         ax=boundary.get('ax'), ay=boundary.get('ay'),
                         radius=boundary.get('radius'),
                         verified=boundary.get('boundary_verified', False),
                         kind=boundary.get('boundary_kind', 'unresolved'), wall_s=ray['wall_s'],
                         feasible_ax=best.get('ax'), feasible_ay=best.get('ay')))
    with (output/'ggv.csv').open('w') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]), lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)
    speeds = sorted({r['speed'] for r in rows})
    angles = sorted(set(report['arguments']['angles']))
    successor = dict(zip(angles, angles[1:]+angles[:1], strict=True))
    fig = plt.figure(figsize=(13, 6), layout='constrained')
    ax = fig.add_subplot(121)
    three = fig.add_subplot(122, projection='3d')
    colors = plt.cm.viridis(np.linspace(.1, .9, len(speeds)))
    for speed, color in zip(speeds, colors, strict=True):
        points = sorted((r for r in rows if r['speed'] == speed), key=lambda r: r['angle_degrees'])
        good = [r for r in points if r['verified']]
        ax.scatter([r['ay'] for r in good], [r['ax'] for r in good], color=color,
                   s=18, label=f'{speed:g} m/s')
        three.scatter([r['ay'] for r in good], [r['ax'] for r in good],
                      [speed]*len(good), color=color, s=12)
        for first, second in zip(points, points[1:]+points[:1], strict=True):
            if (first['verified'] and second['verified']
                    and successor[first['angle_degrees']] == second['angle_degrees']):
                ax.plot([first['ay'], second['ay']], [first['ax'], second['ax']], color=color, lw=.8)
                three.plot([first['ay'], second['ay']], [first['ax'], second['ax']],
                           [speed, speed], color=color, lw=.6)
        bad = [r for r in points if not r['verified'] and r['feasible_ax'] is not None]
        ax.scatter([r['feasible_ay'] for r in bad], [r['feasible_ax'] for r in bad],
                   color=color, marker='x', s=25)
    ax.axhline(0, color='.7', lw=.6)
    ax.axvline(0, color='.7', lw=.6)
    ax.set(xlabel='Lateral acceleration [m/s²]', ylabel='Longitudinal acceleration [m/s²]',
           title='Local boundaries; × = feasible point, boundary unresolved')
    ax.set_aspect('equal', adjustable='datalim')
    ax.grid(alpha=.2)
    ax.legend(fontsize=8, ncol=2)
    three.set(xlabel='Lateral [m/s²]', ylabel='Longitudinal [m/s²]', zlabel='V [m/s]',
              title='Full compiled MBD · quasi-steady closure')
    three.view_init(elev=23, azim=-55)
    verified = sum(r['verified'] for r in rows)
    fig.suptitle(f'GGV feasibility: {verified}/{len(rows)} sampled directions verified locally\n'
                 'Flat reference friction · fixed SOC · no cold-start/global-stability claim', fontsize=12)
    fig.savefig(output/'ggv.png', dpi=180)
    fig.savefig(output/'ggv.pdf')
    plt.close(fig)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('report', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    plot(args.report, args.output)
