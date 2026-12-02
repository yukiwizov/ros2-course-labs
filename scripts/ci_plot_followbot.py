#!/usr/bin/env python3
"""Plot the actual Gazebo odometry path recorded during Follow-bot tracking."""
import csv
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def main():
    root = Path(sys.argv[1] if len(sys.argv) > 1 else '/tmp/followbot_evidence')
    with (root / 'followbot_trajectory.csv').open(encoding='utf-8') as handle:
        rows = list(csv.DictReader(handle))
    if len(rows) < 10:
        raise SystemExit(f'not enough Gazebo odometry samples: {len(rows)}')
    x = [float(row['x']) for row in rows]
    y = [float(row['y']) for row in rows]
    fig, ax = plt.subplots(figsize=(8, 6), constrained_layout=True)
    ax.plot(x, y, linewidth=1.8, label='Gazebo odometry while tracking')
    ax.scatter([x[0]], [y[0]], marker='o', s=65, label='Start')
    ax.scatter([x[-1]], [y[-1]], marker='X', s=80, label='End')
    ax.set_title('11/27 Follow-bot: Gazebo odometry trajectory')
    ax.set_xlabel('x (m)')
    ax.set_ylabel('y (m)')
    ax.set_aspect('equal', adjustable='datalim')
    ax.grid(True, alpha=0.3)
    ax.legend(loc='best')
    fig.savefig(root / '05-followbot-trajectory.png', dpi=180)
    print(f'Follow-bot odometry trajectory plotted from {len(rows)} samples.')
    

if __name__ == '__main__':
    main()
