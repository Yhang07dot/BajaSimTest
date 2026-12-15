#!/usr/bin/env python3
"""Plot a localization validation without fitting away saved-map pose error."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path, help='Directory containing report.json and estimated_trajectory.npz')
    args = parser.parse_args()
    report = json.loads((args.run/'report.json').read_text())
    if 'localization' not in report:
        parser.error('This plot requires a saved-map localization report')
    data = np.load(args.run/'estimated_trajectory.npz')
    pairs, aligned, error = data['pairs'], data['aligned'], data['error']
    fig, axes = plt.subplots(1, 2, figsize=(12, 4.5), layout='constrained')
    axes[0].plot(pairs[:, 1], pairs[:, 2], label='Truth (evaluation only)', color='black', lw=2)
    axes[0].plot(aligned[:, 0], aligned[:, 1], label='Estimated, fixed training gauge', color='tab:blue', lw=1.2)
    axes[0].scatter(pairs[0, 1], pairs[0, 2], marker='o', s=25, label='Start')
    axes[0].scatter(pairs[-1, 1], pairs[-1, 2], marker='x', s=35, label='End')
    axes[0].set(xlabel='X (m)', ylabel='Y (m)', title='Trajectory; no alignment to this run')
    axes[0].set_aspect('equal', adjustable='datalim')
    axes[1].plot(pairs[:, 0], error, label='Position error')
    candidate_path=args.run/'candidate_trajectory.npz'
    if report.get('compare_amcl') and candidate_path.is_file():
        candidate=np.load(candidate_path)
        axes[0].plot(candidate['aligned'][:,0],candidate['aligned'][:,1],label='AMCL, same fixed training gauge',color='tab:orange',lw=1.2)
        axes[1].lines[0].set_label('slam_toolbox baseline')
        axes[1].plot(pairs[:,0],candidate['error'],label='AMCL candidate')
    limit = report['localization'].get('experimental_rmse_limit_m')
    if limit is not None:
        axes[1].axhline(limit, ls='--', color='gray', label='Experimental tail RMSE limit')
    axes[1].set(xlabel='Simulation time (s)', ylabel='Position error (m)',
                title=f"RMSE {report['position_evaluation']['rmse_m']:.3f} m; "
                      f"last 5 s {report['localization']['last_5s_rmse_m']:.3f} m")
    if report.get('compare_amcl') and 'candidate_evaluation' in report:
        axes[1].set_title(f"RMSE: baseline {report['position_evaluation']['rmse_m']:.3f} m; "
                         f"AMCL {report['candidate_evaluation']['rmse_m']:.3f} m")
    for ax in axes:
        ax.grid(alpha=.3)
        ax.legend(fontsize=8)
    lap = report.get('lap', {}).get('completed', False)
    fig.suptitle(f"Hinted saved-map localization | seed {report['seed']} | "
                 f"{len(pairs)} matched poses | completed lap: {lap}")
    target = args.run/'localization_summary.png'
    fig.savefig(target, dpi=150)
    print(target.resolve())


if __name__ == '__main__':
    main()
