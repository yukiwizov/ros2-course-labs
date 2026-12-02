#!/usr/bin/env python3
"""Plot the recorded 2-D point-robot odometry trajectory for Lab 11/6."""
import csv
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def main():
    root = Path(sys.argv[1] if len(sys.argv) > 1 else '/tmp/patrol_evidence')
    source = root / 'patrol_trajectory.csv'
    with source.open(encoding='utf-8') as handle:
        rows = list(csv.DictReader(handle))
    if len(rows) < 10:
        raise SystemExit(f'not enough odometry samples: {len(rows)}')
    x = [float(row['x_m']) for row in rows]
    y = [float(row['y_m']) for row in rows]
    fig, ax = plt.subplots(figsize=(8, 6), constrained_layout=True)
    ax.plot(x, y, linewidth=2, label='Recorded odometry trajectory')
    ax.scatter([x[0]], [y[0]], marker='o', s=70, label='Start')
    ax.scatter([x[-1]], [y[-1]], marker='X', s=80, label='End')
    ax.scatter([0.35, 0.35], [0.0, 1.0], marker='s', s=65, label='Patrol waypoints')
    ax.annotate('Start', (x[0], y[0]), xytext=(8, 8), textcoords='offset points')
    ax.annotate('End', (x[-1], y[-1]), xytext=(8, 8), textcoords='offset points')
    ax.set_title('11/6 Patrol: 2-D point-robot odometry')
    ax.set_xlabel('x (m)')
    ax.set_ylabel('y (m)')
    ax.set_aspect('equal', adjustable='datalim')
    ax.grid(True, alpha=0.3)
    ax.legend(loc='best')
    fig.savefig(root / 'patrol_trajectory.png', dpi=180)
    print(f'Patrol trajectory image saved from {len(rows)} odometry samples.')


if __name__ == '__main__':
    main()
