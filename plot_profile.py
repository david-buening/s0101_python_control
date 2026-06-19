# plot_profile.py
# Visualizes motion profiles (Trapezoid and S-Curve) and logs from real movements.
# No robot needed for theoretical plots.
#
# Usage:
#   python plot_profile.py              # default: alpha=0.2
#   python plot_profile.py --alpha 0.3  # custom acceleration fraction

import argparse
import numpy as np
import matplotlib.pyplot as plt
from so101_bus import trapezoid_profile, s_curved_profile


def compute_profile(profile_fn, n=500):
    """Computes position, velocity and acceleration for a given profile function."""
    tau = np.linspace(0, 1, n)
    s   = np.array([profile_fn(t) for t in tau])
    vel = np.gradient(s, tau)
    acc = np.gradient(vel, tau)
    return tau, s, vel, acc


def plot(alpha: float):
    profiles = {
        f"Trapezoid (α={alpha})": lambda t: trapezoid_profile(t, alpha),
        "S-Curve (7 phases)":     lambda t: s_curved_profile(t, 1/7),
    }

    fig, axes = plt.subplots(3, len(profiles), figsize=(12, 7), sharex=True)
    fig.suptitle("Motion Profiles: Trapezoid vs. S-Curve", fontsize=13)

    row_labels = ["Position  s(τ)", "Velocity  ds/dτ", "Acceleration  d²s/dτ²"]
    colors     = ["darkorange", "seagreen"]

    for col, (name, fn) in enumerate(profiles.items()):
        tau, s, vel, acc = compute_profile(fn)
        color = colors[col]

        axes[0][col].plot(tau, s,   color=color, linewidth=2)
        axes[1][col].plot(tau, vel, color=color, linewidth=2)
        axes[2][col].plot(tau, acc, color=color, linewidth=2)
        axes[2][col].axhline(0, color="gray", linewidth=0.8, linestyle="--")

        axes[0][col].set_title(name, fontsize=11)

    for row, label in enumerate(row_labels):
        axes[row][0].set_ylabel(label)

    for col in range(len(profiles)):
        axes[2][col].set_xlabel("Normalized time τ")

    for ax_row in axes:
        for ax in ax_row:
            ax.grid(True, alpha=0.3)
            ax.set_xlim(0, 1)

    plt.tight_layout()
    plt.show()


def _smooth_within_phases(arr: np.ndarray, times: np.ndarray,
                          phase_times: list, window: int) -> np.ndarray:
    """
    Smooths arr phase-by-phase using a moving average of width `window`.
    Never averages across phase boundaries — at the edge of a phase,
    fewer points are used automatically (one-sided).
    """
    if window <= 1:
        return arr.copy()
    result = np.empty_like(arr)
    boundaries = [0] + [int(np.searchsorted(times, t)) for t in phase_times] + [len(arr)]
    half = window // 2
    for seg_lo, seg_hi in zip(boundaries[:-1], boundaries[1:]):
        for i in range(seg_lo, seg_hi):
            lo = max(seg_lo, i - half)
            hi = min(seg_hi, i + half + 1)
            result[i] = np.mean(arr[lo:hi])
    return result


def plot_movement(log: dict, title: str = "", smooth_window: int = 10):
    """
    Plots commanded positions, velocities and accelerations from a
    move_to_pose(record=True) call.

    Args:
        log:           dict with "time" and "positions" — returned by move_to_pose.
        title:         Plot title.
        smooth_window: Number of points for moving average on acceleration.
                       Larger = smoother curve, less detail. 1 = no smoothing.

    Joints with less than 0.1° total movement are skipped.
    Position, velocity and acceleration are all normalized by total joint travel
    so all joints are comparable on the same axes.
    """
    times = np.array(log["time"])
    t_end = times[-1]
    phase_times = [tau * t_end for tau in log.get("phase_boundaries", [])]

    fig, axes = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
    fig.suptitle(title or "Movement Recording", fontsize=13)

    for name, vals in log["positions"].items():
        pos  = np.array(vals)
        span = pos[-1] - pos[0]
        if abs(span) < 0.1:
            continue
        norm    = (pos - pos[0]) / span
        vel     = np.gradient(pos, times) / span
        raw_acc = np.gradient(vel, times)
        acc     = _smooth_within_phases(raw_acc, times, phase_times, smooth_window)
        axes[0].plot(times, norm, label=name)
        axes[1].plot(times, vel,  label=name)
        axes[2].plot(times, acc,  label=name)

    axes[0].set_ylabel("Position (normalized 0→1)")
    axes[1].set_ylabel("Velocity (normalized, 1/s)")
    axes[2].set_ylabel("Acceleration (normalized, 1/s²)")
    axes[2].set_xlabel("Time (s)")
    for ax in axes:
        ax.axhline(0, color="gray", linewidth=0.8, linestyle="--")
        for t in phase_times:
            ax.axvline(t, color="red", linewidth=0.8, linestyle="--", alpha=0.6)
        ax.legend(fontsize=8)
        ax.grid(True, alpha=0.3)
    plt.tight_layout()
    plt.show()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Visualize motion profiles")
    parser.add_argument("--alpha", type=float, default=0.2,
                        help="Acceleration fraction for trapezoid profile (0–0.5, default: 0.2)")
    args = parser.parse_args()

    if not (0 < args.alpha < 0.5):
        print("Error: alpha must be between 0 and 0.5.")
    else:
        plot(args.alpha)
