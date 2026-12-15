import numpy as np


def init_swarm(n=64, spacing=10.0, seed=0):
    """Place n UAVs on a grid with small random perturbations (metres, ENU)."""
    rng = np.random.default_rng(seed)
    side = int(np.ceil(np.sqrt(n)))
    grid = np.array([(i % side, i // side, 0) for i in range(n)]) * spacing
    return grid + rng.normal(0, 1.0, grid.shape) + [0, 0, 50]  # 50 m altitude


def simulate(pos0, steps=600, dt=0.1, v=(2.0, 0.0, 0.0), tau=5.0, sigma_v=0.3, seed=1):
    """Common velocity v plus an individual Gauss-Markov deviation. Returns (steps, n, 3).

    The Gauss-Markov process pulls each UAV back towards the common velocity, so the
    swarm keeps its formation with realistic individual variation.
    Defaults give 600 steps × 0.1 s = 60 s of flight.
    """
    rng = np.random.default_rng(seed)
    v = np.asarray(v, float)
    vel = np.tile(v, (len(pos0), 1))
    traj = np.empty((steps, len(pos0), 3)); traj[0] = pos0
    for k in range(1, steps):
        vel += -(vel - v) / tau * dt + rng.normal(0, sigma_v * np.sqrt(dt), vel.shape)
        traj[k] = traj[k-1] + vel * dt
    return traj
