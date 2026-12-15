import numpy as np


class SwarmEKF:
    """Centralized EKF for a UAV swarm. State per UAV: [p(3), v(3)] in ENU."""

    def __init__(self, p0, v0=None, sigma_p0=2.0, sigma_v0=1.0, q=0.3):
        self.n, self.q = len(p0), q
        X = np.zeros((self.n, 6)); X[:, :3] = p0
        if v0 is not None:
            X[:, 3:] = v0
        self.x = X.ravel()
        self.P = np.diag(np.tile([sigma_p0**2]*3 + [sigma_v0**2]*3, self.n))
        idx = np.arange(6 * self.n).reshape(self.n, 6)
        self._ip, self._iv = idx[:, :3].ravel(), idx[:, 3:].ravel()

    @property
    def pos(self):
        return self.x.reshape(self.n, 6)[:, :3]

    def predict(self, dt):
        """Constant-velocity prediction with white-noise acceleration (spectral density q^2).

        F = I + dt*S is block diagonal, so F P F^T is applied as two row/column
        operations in O(n^2) instead of a dense O(n^3) product.
        """
        ip, iv = self._ip, self._iv
        self.x[ip] += dt * self.x[iv]
        self.P[ip, :] += dt * self.P[iv, :]
        self.P[:, ip] += dt * self.P[:, iv]
        q2 = self.q**2
        self.P[ip, ip] += q2 * dt**3 / 3
        self.P[iv, iv] += q2 * dt
        self.P[ip, iv] += q2 * dt**2 / 2
        self.P[iv, ip] += q2 * dt**2 / 2

    def range_model(self, pairs, x=None):
        """Predicted ranges and Jacobian H for neighbour pairs, linearized at x (default: self.x)."""
        x = self.x if x is None else x
        pos = x.reshape(self.n, 6)[:, :3]
        i, j = np.array(pairs).T
        d = pos[j] - pos[i]
        rho = np.linalg.norm(d, axis=1)
        u = d / rho[:, None]
        H = np.zeros((len(pairs), 6 * self.n)); rows = np.arange(len(pairs))
        for a in range(3):
            H[rows, 6*i + a], H[rows, 6*j + a] = -u[:, a], u[:, a]
        return rho, H

    def update_ranges(self, pairs, r, sigma_r, iters=1):
        """UWB range update. iters=1: standard EKF. iters>1: iterated EKF (relinearization)."""
        R = sigma_r**2 * np.eye(len(r))
        x0, xi = self.x.copy(), self.x.copy()
        for _ in range(iters):
            rho, H = self.range_model(pairs, xi)
            S = H @ self.P @ H.T + R
            K = np.linalg.solve(S, H @ self.P).T
            xi = x0 + K @ (r - rho - H @ (x0 - xi))
        IKH = np.eye(len(xi)) - K @ H
        self.P = IKH @ self.P @ IKH.T + K @ R @ K.T
        self.x = xi
        return r - rho, S

    def update_anchors(self, ids, p_meas, sigma_a):
        """RTK position update for anchor UAVs."""
        H = np.zeros((3 * len(ids), 6 * self.n))
        for k, a in enumerate(ids):
            H[3*k:3*k+3, 6*a:6*a+3] = np.eye(3)
        return self._update(p_meas.ravel(), H @ self.x, H, sigma_a**2 * np.eye(3 * len(ids)))

    def update_altitude(self, z_meas, sigma_z):
        """Barometer: independent altitude measurement for all UAVs."""
        H = np.zeros((self.n, 6 * self.n))
        H[np.arange(self.n), 6 * np.arange(self.n) + 2] = 1.0
        return self._update(z_meas, H @ self.x, H, sigma_z**2 * np.eye(self.n))

    def _update(self, z, h, H, R):
        S = H @ self.P @ H.T + R                    # innovation covariance
        K = np.linalg.solve(S, H @ self.P).T        # Kalman gain
        nu = z - h                                  # innovation
        self.x = self.x + K @ nu
        IKH = np.eye(len(self.x)) - K @ H
        self.P = IKH @ self.P @ IKH.T + K @ R @ K.T # Joseph form
        return nu, S
