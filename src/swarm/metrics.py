import numpy as np


def rms(e):
    """3D RMS over all UAVs."""
    return np.sqrt(np.mean(np.sum(e**2, axis=1)))


def relative_rms(p_est, p_true):
    """RMS after the best rigid alignment (Kabsch). Measures relative geometry only."""
    A, B = p_est - p_est.mean(0), p_true - p_true.mean(0)
    U, _, Vt = np.linalg.svd(A.T @ B)
    D = np.diag([1, 1, np.sign(np.linalg.det(U @ Vt))])   # avoid reflection
    return rms(A @ (U @ D @ Vt) - B)


def nees_position(ekf, p_true):
    """Normalized NEES for the position states (≈ 1 when consistent)."""
    idx = np.ravel([[6*i, 6*i+1, 6*i+2] for i in range(ekf.n)])
    e = (ekf.pos - p_true).ravel()
    return e @ np.linalg.solve(ekf.P[np.ix_(idx, idx)], e) / len(e)
