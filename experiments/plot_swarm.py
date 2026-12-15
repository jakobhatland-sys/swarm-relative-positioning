"""3D scatter of the initial swarm geometry."""
import matplotlib.pyplot as plt

from swarm.simulation import init_swarm

pos = init_swarm(n=64)
ax = plt.figure().add_subplot(projection="3d")
ax.scatter(pos[:, 0], pos[:, 1], pos[:, 2])
ax.set_xlabel("East [m]"); ax.set_ylabel("North [m]"); ax.set_zlabel("Up [m]")
plt.title("Swarm: 64 UAVs (ENU)"); plt.show()
