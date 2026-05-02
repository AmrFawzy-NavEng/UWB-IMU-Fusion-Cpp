"""
Visualization for UWB/IMU Fusion demo output.
Reads nav_solution.csv and ground_truth.csv, generates publication-quality plots.

Usage:
    python plot_results.py
"""

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import os

script_dir = os.path.dirname(os.path.abspath(__file__))
build_dir = os.path.join(script_dir, '..', 'build')


def load_csv(name):
    for d in [build_dir, os.path.join(script_dir, '..')]:
        path = os.path.join(d, name)
        if os.path.exists(path):
            return np.genfromtxt(path, delimiter=',', names=True)
    raise FileNotFoundError(f"{name} not found in build/ or project root")


def main():
    nav = load_csv('nav_solution.csv')
    gt  = load_csv('ground_truth.csv')

    t = nav['time']

    fig, axes = plt.subplots(2, 2, figsize=(14, 10))
    fig.suptitle('UWB/IMU Tight Integration — 15-State EKF',
                 fontsize=14, fontweight='bold')

    # (a) 2D Trajectory
    ax = axes[0, 0]
    ax.plot(gt['px'], gt['py'], 'k-', linewidth=3, alpha=0.3, label='Ground Truth')
    ax.plot(nav['px'], nav['py'], 'b-', linewidth=1.5, label='EKF Estimate')
    ax.plot(nav['px'][0], nav['py'][0], 'go', ms=12, zorder=5, label='Start')
    ax.plot(nav['px'][-1], nav['py'][-1], 'rs', ms=12, zorder=5, label='End')
    ax.set_xlabel('X [m]')
    ax.set_ylabel('Y [m]')
    ax.set_title('(a) Trajectory (Top View)', fontweight='bold')
    ax.legend(fontsize=9)
    ax.set_aspect('equal')
    ax.grid(alpha=0.3)

    # (b) Position error over time
    ax = axes[0, 1]
    err_x = nav['px'] - gt['px'][:len(nav)]
    err_y = nav['py'] - gt['py'][:len(nav)]
    err_2d = np.sqrt(err_x**2 + err_y**2)
    ax.plot(t, err_2d, 'r-', linewidth=0.8, alpha=0.6)
    ax.axhline(np.mean(err_2d), color='blue', linestyle='--',
               label=f'Mean: {np.mean(err_2d):.3f} m')
    ax.fill_between(t, 0, err_2d, alpha=0.2, color='red')
    ax.set_xlabel('Time [s]')
    ax.set_ylabel('2D Position Error [m]')
    ax.set_title('(b) Positioning Accuracy', fontweight='bold')
    ax.legend(fontsize=10)
    ax.grid(alpha=0.3)

    # (c) Estimated uncertainty (1σ)
    ax = axes[1, 0]
    ax.plot(t, nav['pos_std_x'], 'b-', label='σ_x')
    ax.plot(t, nav['pos_std_y'], 'r-', label='σ_y')
    ax.set_xlabel('Time [s]')
    ax.set_ylabel('Position Std Dev [m]')
    ax.set_title('(c) EKF Uncertainty (1σ)', fontweight='bold')
    ax.legend(fontsize=10)
    ax.grid(alpha=0.3)

    # (d) Heading
    ax = axes[1, 1]
    ax.plot(t, nav['yaw'], 'g-', linewidth=1)
    ax.set_xlabel('Time [s]')
    ax.set_ylabel('Heading [deg]')
    ax.set_title('(d) Estimated Heading', fontweight='bold')
    ax.grid(alpha=0.3)

    plt.tight_layout(rect=[0, 0, 1, 0.95])
    out = os.path.join(script_dir, '..', 'examples', 'fusion_results.png')
    plt.savefig(out, dpi=150, bbox_inches='tight')
    print(f"Saved: {out}")


if __name__ == "__main__":
    main()
