"""SO(3) and SE(3) in 100 lines (chapter 5). Poses are 4x4 arrays T_ab: a point in frame b -> the same point in frame a.
Perturbations are on the right, xi = (rho, phi): T <- T Exp(xi), translation first."""
import numpy as np


def hat(w):
    return np.array([[0, -w[2], w[1]], [w[2], 0, -w[0]], [-w[1], w[0], 0.0]])


def Exp(phi):
    """Rodrigues' formula: rotation vector -> matrix."""
    a = np.linalg.norm(phi)
    K = hat(phi)
    if a < 1e-7:
        return np.eye(3) + K + 0.5 * K @ K
    return np.eye(3) + np.sin(a) / a * K + (1 - np.cos(a)) / a**2 * K @ K


def Log(R):
    """Matrix -> rotation vector, angle in [0, pi]."""
    v = 0.5 * np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])  # sin(a) * axis
    s, c = np.linalg.norm(v), 0.5 * (np.trace(R) - 1)
    a = np.arctan2(s, c)
    if s > 1e-7:
        return v * a / s
    if c > 0:
        return v
    B = 0.5 * (R + np.eye(3))  # a = pi: R = 2 n n^T - I
    i = int(np.argmax(np.diag(B)))
    return a * B[:, i] / np.sqrt(B[i, i])


def Jr(phi):
    """Right Jacobian: Exp(phi + d) ~ Exp(phi) Exp(Jr(phi) d)."""
    a, K = np.linalg.norm(phi), hat(phi)
    if a < 1e-5:
        return np.eye(3) - 0.5 * K + K @ K / 6
    return np.eye(3) - (1 - np.cos(a)) / a**2 * K + (a - np.sin(a)) / a**3 * K @ K


def Jr_inv(phi):
    a, K = np.linalg.norm(phi), hat(phi)
    if a < 1e-5:
        return np.eye(3) + 0.5 * K + K @ K / 12
    return np.eye(3) + 0.5 * K + (1 / a**2 - (1 + np.cos(a)) / (2 * a * np.sin(a))) * K @ K


def pose(R=np.eye(3), t=(0, 0, 0)):
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, t
    return T


def inv(T):
    return pose(T[:3, :3].T, -T[:3, :3].T @ T[:3, 3])


def Exp6(xi):
    """se(3) -> SE(3); the translation goes through the left Jacobian Jl(phi) = Jr(-phi)."""
    return pose(Exp(xi[3:]), Jr(-xi[3:]) @ xi[:3])


def Log6(T):
    phi = Log(T[:3, :3])
    return np.r_[Jr_inv(-phi) @ T[:3, 3], phi]


def Ad(T):
    """Exp(Ad(T) xi) = T Exp(xi) T^-1."""
    A = np.zeros((6, 6))
    A[:3, :3] = A[3:, 3:] = T[:3, :3]
    A[:3, 3:] = hat(T[:3, 3]) @ T[:3, :3]
    return A


def apply(T, p):
    return p @ T[:3, :3].T + T[:3, 3]


def numeric_jacobian(f, x0, retract, dim, eps=1e-6):
    """Central differences of f(retract(x0, d)) at d = 0: the check to run on every hand-made Jacobian."""
    J = []
    for i in range(dim):
        d = np.zeros(dim)
        d[i] = eps
        J.append((np.atleast_1d(f(retract(x0, d))) - np.atleast_1d(f(retract(x0, -d)))) / (2 * eps))
    return np.array(J).T


def umeyama(A, B, scale=False):
    """R, t, s minimising sum |B - (s R A + t)|^2 (Umeyama 1991): trajectory alignment, point-to-point ICP."""
    ma, mb = A.mean(0), B.mean(0)
    U, S, Vt = np.linalg.svd((B - mb).T @ (A - ma) / len(A))
    D = np.diag([1, 1, np.sign(np.linalg.det(U @ Vt))])
    R = U @ D @ Vt
    s = np.trace(np.diag(S) @ D) / ((A - ma) ** 2).sum(1).mean() if scale else 1.0
    return R, mb - s * R @ ma, s


if __name__ == "__main__":
    rng = np.random.default_rng(0)
    for _ in range(200):
        phi = rng.normal(size=3)
        phi *= min(1, 3.1 / np.linalg.norm(phi))
        T = Exp6(np.r_[rng.normal(size=3), phi])
        xi = rng.normal(size=6)
        assert np.allclose(Exp6(Log6(T)), T, atol=1e-9)
        assert np.allclose(Exp6(Ad(T) @ xi), T @ Exp6(xi) @ inv(T), atol=1e-9)
        J = numeric_jacobian(lambda p: Log(Exp(phi).T @ Exp(p)), phi, lambda x, d: x + d, 3)
        assert np.allclose(J, Jr(phi), atol=1e-6)
        assert np.allclose(Jr(phi) @ Jr_inv(phi), np.eye(3), atol=1e-9)
    n = np.array([0.6, 0.0, 0.8])
    assert np.allclose(np.abs(Log(Exp(np.pi * n))), np.pi * np.abs(n), atol=1e-6)
    print("lie.py: Exp/Log, adjoint and Jacobians agree with numbers")
