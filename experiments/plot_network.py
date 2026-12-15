"""UWB network for k = 4 and k = 8, top and side view. Writes figures/uwb_network.png."""
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from anchor_sweep import pick_anchors
from swarm.sensors import knn_pairs
from swarm.simulation import init_swarm

pos = init_swarm(64)
anchors = pick_anchors(pos, 8)
views = ((0, 1, "East [m]", "North [m]", "top view"), (0, 2, "East [m]", "Up [m]", "side view"))

fig, axes = plt.subplots(2, 2, figsize=(13, 10))
for col, k in enumerate((4, 8)):
    pairs = knn_pairs(pos, k=k)
    deg = np.bincount(np.array(pairs).ravel(), minlength=len(pos))
    for row, (a, b, xl, yl, view) in enumerate(views):
        ax = axes[row, col]
        for i, j in pairs:
            ax.plot(pos[[i, j], a], pos[[i, j], b], color="0.75", lw=0.8, zorder=1)
        sc = ax.scatter(pos[:, a], pos[:, b], c=deg, cmap="viridis", s=45, zorder=2)
        ax.scatter(pos[anchors, a], pos[anchors, b], marker="^", s=160, facecolors="none",
                   edgecolors="red", lw=2, zorder=3, label="Anchor (RTK)")
        ax.set_xlabel(xl); ax.set_ylabel(yl)
        ax.set_title(f"k = {k}: {len(pairs)} UWB links ({view})")
        if row == 0:
            ax.set_aspect("equal")
        fig.colorbar(sc, ax=ax, label="Number of neighbours (degree)")
axes[0, 0].legend(loc="upper left")
plt.tight_layout()
plt.savefig("figures/uwb_network.png", dpi=150)
plt.show()