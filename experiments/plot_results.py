"""Result figures for the README.

1. figures/convergence_heatmap.png: convergence rate and median relative RMS over
   anchor count × k, from results/anchor_sweep.csv (run anchor_sweep.py first).
2. figures/nees_consistency.png: absolute/relative RMS and position NEES over time for
   one run (8 anchors, k = 8) with the 95 % χ² acceptance interval.
"""
import csv

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.stats import chi2

from anchor_sweep import CONV_THRESHOLD, run_trial

# ---------- 1. Convergence heatmap ----------
with open("results/anchor_sweep.csv") as f:
    rows = np.array([[float(v) for v in r] for r in list(csv.reader(f))[1:]])
anchors, ks = np.unique(rows[:, 0]).astype(int), np.unique(rows[:, 1]).astype(int)
rate = np.full((len(ks), len(anchors)), np.nan)
rel = np.full_like(rate, np.nan)
for i, k in enumerate(ks):
    for j, m in enumerate(anchors):
        r = rows[(rows[:, 0] == m) & (rows[:, 1] == k)]
        ok = r[:, 4] < CONV_THRESHOLD
        rate[i, j] = ok.mean()
        if ok.any():
            rel[i, j] = np.median(r[ok, 4])
n_mc = len(rows) // (len(ks) * len(anchors))

fig, ax = plt.subplots(figsize=(7, 3.6))
im = ax.imshow(rate, cmap="viridis", vmin=0, vmax=1, origin="lower", aspect="auto")
for i in range(len(ks)):
    for j in range(len(anchors)):
        txt = f"{rate[i, j]:.0%}" + ("" if np.isnan(rel[i, j]) else f"\n{rel[i, j] * 100:.0f} cm")
        ax.text(j, i, txt, ha="center", va="center", fontsize=8,
                color="white" if rate[i, j] < 0.6 else "black")
ax.set_xticks(range(len(anchors)), anchors)
ax.set_yticks(range(len(ks)), ks)
ax.set_xlabel("Number of RTK anchors")
ax.set_ylabel("UWB neighbours k")
ax.set_title(f"Convergence rate and median relative RMS (EKF, M = {n_mc})")
fig.colorbar(im, ax=ax, label="Convergence rate")
fig.tight_layout()
fig.savefig("figures/convergence_heatmap.png", dpi=150)
plt.close(fig)

# ---------- 2. NEES over time ----------
dof = 3 * 64
lo, hi = chi2.ppf([0.025, 0.975], dof) / dof
_, (t, a_rms, r_rms, nees) = run_trial(8, 8, 0, return_history=True)

fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(7, 5.5), sharex=True)
ax1.semilogy(t, a_rms, label="Absolute RMS")
ax1.semilogy(t, r_rms, label="Relative RMS (Kabsch)")
ax1.axhline(CONV_THRESHOLD, color="0.5", ls=":", label="Convergence threshold")
ax1.set_ylabel("Position error [m]")
ax1.legend(); ax1.grid(alpha=0.3)
ax2.semilogy(t, nees, color="C3", label="Position NEES / dof")
ax2.axhspan(lo, hi, color="C2", alpha=0.2, label=f"95 % χ² interval (dof = {dof})")
ax2.set_xlabel("Time [s]"); ax2.set_ylabel("Normalized NEES")
ax2.legend(); ax2.grid(alpha=0.3)
ax1.set_title("Single run: 8 anchors, k = 8, 1 m initial error")
fig.tight_layout()
fig.savefig("figures/nees_consistency.png", dpi=150)
plt.close(fig)
print("Wrote figures/convergence_heatmap.png and figures/nees_consistency.png")
