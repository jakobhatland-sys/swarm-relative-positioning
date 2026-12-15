"""Monte Carlo sweep over anchor count and UWB connectivity k.

Prints the results table and writes results/anchor_sweep.csv (used by plot_results.py).
Run from the repository root:  python experiments/anchor_sweep.py
"""
import csv
import os

import numpy as np

from swarm.estimator import SwarmEKF
from swarm.metrics import nees_position, relative_rms, rms
from swarm.sensors import knn_pairs, uwb_ranges
from swarm.simulation import init_swarm, simulate

CONV_THRESHOLD = 0.3                                # converged: rel. RMS < 3σ_UWB [m]


def pick_anchors(pos, m):
    """Farthest point sampling: spread the anchors for the best possible geometry."""
    ids = [int(np.argmin(np.linalg.norm(pos - pos.mean(0), axis=1)))]
    while len(ids) < m:
        d = np.min(np.linalg.norm(pos[:, None] - pos[ids][None], axis=2), axis=1)
        ids.append(int(np.argmax(d)))
    return ids


def run_trial(n_anchors, k, seed, n=64, steps=300, dt=0.1, init_sigma=1.0, known_v0=False,
              iters=1, baro_sigma=None, return_history=False):
    """One Monte Carlo run. Returns (abs RMS, rel RMS, NEES) at the final epoch.

    With return_history=True, also returns per-epoch arrays (t, abs RMS, rel RMS, NEES).
    """
    rng = np.random.default_rng(seed)
    truth = simulate(init_swarm(n, seed=seed), steps=steps, dt=dt, seed=seed)
    anchors = pick_anchors(truth[0], n_anchors)
    v0 = (truth[1] - truth[0]) / dt if known_v0 else None
    ekf = SwarmEKF(truth[0] + rng.normal(0, init_sigma, (n, 3)), v0=v0,
                   sigma_p0=max(init_sigma, 0.05))
    hist = []
    for t in range(1, steps):
        p = truth[t]
        ekf.predict(dt)
        pairs = knn_pairs(p, k=k)
        ekf.update_ranges(pairs, uwb_ranges(p, pairs, 0.1, rng), 0.1, iters=iters)
        ekf.update_anchors(anchors, p[anchors] + rng.normal(0, 0.02, (n_anchors, 3)), 0.02)
        if baro_sigma is not None:
            ekf.update_altitude(p[:, 2] + rng.normal(0, baro_sigma, n), baro_sigma)
        if return_history:
            hist.append((t * dt, rms(ekf.pos - p), relative_rms(ekf.pos, p), nees_position(ekf, p)))
    p = truth[-1]
    final = (rms(ekf.pos - p), relative_rms(ekf.pos, p), nees_position(ekf, p))
    return (final, np.array(hist).T) if return_history else final


if __name__ == "__main__":
    M = 10                                          # Monte Carlo runs per combination
    os.makedirs("results", exist_ok=True)
    rows = []
    print(f"{'anchors':>7} {'k':>3} {'conv.':>6} {'abs RMS [m]':>12} {'rel RMS [m]':>12} {'ANEES':>7}")
    for k in (4, 6, 8):
        for m in (1, 2, 4, 8, 16):
            res = np.array([run_trial(m, k, s) for s in range(M)])
            rows += [(m, k, s, *r) for s, r in enumerate(res)]
            ok = res[:, 1] < CONV_THRESHOLD
            if ok.any():
                a, r, nees = np.median(res[ok], axis=0)
                print(f"{m:>7} {k:>3} {ok.sum():>3}/{M} {a:>12.3f} {r:>12.3f} {nees:>7.2f}", flush=True)
            else:
                print(f"{m:>7} {k:>3} {0:>3}/{M} {'–':>12} {'–':>12} {'–':>7}", flush=True)
    with open("results/anchor_sweep.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["anchors", "k", "seed", "abs_rms", "rel_rms", "nees"])
        w.writerows(rows)
