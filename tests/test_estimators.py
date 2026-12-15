import numpy as np
from swarm.simulation import init_swarm
from swarm.sensors import knn_pairs, uwb_ranges
from swarm.estimator import SwarmEKF


def test_range_jacobian_matches_numerical():
    ekf = SwarmEKF(init_swarm(9))
    pairs = knn_pairs(ekf.pos, k=3)
    rho0, H = ekf.range_model(pairs)
    eps, Hn = 1e-6, np.zeros_like(H)
    for s in range(len(ekf.x)):
        ekf.x[s] += eps; Hn[:, s] = (ekf.range_model(pairs)[0] - rho0) / eps; ekf.x[s] -= eps
    assert np.allclose(H, Hn, atol=1e-5)


def test_iekf_with_one_iteration_equals_ekf():
    p = init_swarm(9); pairs = knn_pairs(p, k=4)
    r = uwb_ranges(p, pairs, sigma=0.0)
    p0 = p + np.random.default_rng(0).normal(0, 0.5, p.shape)
    a, b = SwarmEKF(p0), SwarmEKF(p0)
    a.update_ranges(pairs, r, 0.1, iters=1)
    rho, H = b.range_model(pairs); b._update(r, rho, H, 0.01 * np.eye(len(r)))
    assert np.allclose(a.x, b.x) and np.allclose(a.P, b.P)

def test_fast_predict_matches_dense_propagation():
    """Block-wise predict must equal the dense F P F^T + Q product."""
    rng = np.random.default_rng(1)
    ekf = SwarmEKF(rng.normal(0, 10, (5, 3)))
    A = rng.normal(size=(30, 30)); ekf.P = A @ A.T; ekf.x = rng.normal(size=30)
    P0, x0, dt, q = ekf.P.copy(), ekf.x.copy(), 0.1, ekf.q
    I, Z = np.eye(3), np.zeros((3, 3))
    F = np.kron(np.eye(5), np.block([[I, dt*I], [Z, I]]))
    Q = np.kron(np.eye(5), q**2 * np.block([[dt**3/3*I, dt**2/2*I], [dt**2/2*I, dt*I]]))
    ekf.predict(dt)
    assert np.allclose(ekf.x, F @ x0) and np.allclose(ekf.P, F @ P0 @ F.T + Q)
