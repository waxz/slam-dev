"""Chapter 12: IMU dead reckoning, preintegration with bias Jacobians, and an error-state Kalman filter."""
import numpy as np

from lie import Exp, Jr, Log, hat

G = np.array([0, 0, -9.81])


def trajectory(t):
    """A smooth handheld-like motion: position, velocity, acceleration, rotation, body rate."""
    p = np.array([3 * np.sin(.5 * t), 2 * np.sin(.7 * t), .3 * np.sin(1.3 * t)])
    v = np.array([1.5 * np.cos(.5 * t), 1.4 * np.cos(.7 * t), .39 * np.cos(1.3 * t)])
    a = np.array([-.75 * np.sin(.5 * t), -.98 * np.sin(.7 * t), -.507 * np.sin(1.3 * t)])
    rot = lambda s: Exp(np.array([0, 0, .8 * np.sin(.6 * s)])) @ Exp(np.array([.2 * np.sin(1.1 * s), .15 * np.sin(.9 * s), 0]))
    R, h = rot(t), 1e-5
    w = Log(rot(t - h).T @ rot(t + h)) / (2 * h)
    return p, v, a, R, w


def simulate(T=20, rate=200, seed=0, bg=(.01, -.008, .005), ba=(.05, -.03, .04), ng=1e-3, na=1e-2):
    """Measured at the middle of each interval. ng, na: noise densities (rad/s/sqrt(Hz), m/s^2/sqrt(Hz))."""
    rng, dt = np.random.default_rng(seed), 1 / rate
    t = np.arange(int(T * rate)) * dt
    gyr, acc = [], []
    for s in t:
        _, _, a, R, w = trajectory(s + dt / 2)
        gyr.append(w + bg + rng.normal(size=3) * ng / np.sqrt(dt))
        acc.append(R.T @ (a - G) + ba + rng.normal(size=3) * na / np.sqrt(dt))
    return t, dt, np.array(gyr), np.array(acc)


class Preintegration:
    """Forster et al.: the motion between two keyframes, independent of the state at the first one."""

    def __init__(self, bg, ba, ng=1e-3, na=1e-2):
        self.bg, self.ba, self.ng, self.na = np.array(bg, float), np.array(ba, float), ng, na
        self.dR, self.dv, self.dp, self.dt = np.eye(3), np.zeros(3), np.zeros(3), 0.0
        self.cov = np.zeros((9, 9))  # order: phi, v, p
        self.dR_bg, self.dv_bg, self.dv_ba, self.dp_bg, self.dp_ba = (np.zeros((3, 3)) for _ in range(5))

    def add(self, w, a, dt):
        w, a = w - self.bg, a - self.ba
        inc, jr, RA = Exp(w * dt), Jr(w * dt), self.dR @ hat(a)
        A, B = np.eye(9), np.zeros((9, 6))
        A[:3, :3], A[3:6, :3], A[6:, :3], A[6:, 3:6] = inc.T, -RA * dt, -.5 * RA * dt**2, np.eye(3) * dt
        B[:3, :3], B[3:6, 3:], B[6:, 3:] = jr * dt, self.dR * dt, .5 * self.dR * dt**2
        self.cov = A @ self.cov @ A.T + B @ np.diag([self.ng**2 / dt] * 3 + [self.na**2 / dt] * 3) @ B.T
        self.dp_ba += self.dv_ba * dt - .5 * self.dR * dt**2
        self.dp_bg += self.dv_bg * dt - .5 * RA @ self.dR_bg * dt**2
        self.dv_ba += -self.dR * dt
        self.dv_bg += -RA @ self.dR_bg * dt
        self.dR_bg = inc.T @ self.dR_bg - jr * dt
        self.dp += self.dv * dt + .5 * self.dR @ a * dt**2
        self.dv += self.dR @ a * dt
        self.dR = self.dR @ inc
        self.dt += dt

    def corrected(self, bg, ba):
        """First-order update for a new bias estimate, without integrating again."""
        g, a = bg - self.bg, ba - self.ba
        return self.dR @ Exp(self.dR_bg @ g), self.dv + self.dv_bg @ g + self.dv_ba @ a, self.dp + self.dp_bg @ g + self.dp_ba @ a

    def predict(self, R, v, p):
        return R @ self.dR, v + G * self.dt + R @ self.dv, p + v * self.dt + .5 * G * self.dt**2 + R @ self.dp


def eskf(t, dt, gyr, acc, every=20, sp=.02, sr=.01, seed=1):
    """Error state (p, v, phi, bg, ba); the measurement is a pose (from a lidar or a camera) every `every` samples."""
    rng = np.random.default_rng(seed)
    p, v, _, R, _ = trajectory(0)
    bg, ba, P = np.zeros(3), np.zeros(3), np.diag([1e-4] * 3 + [1e-2] * 3 + [1e-4] * 3 + [1e-3] * 3 + [1e-2] * 3)
    I, err = np.eye(3), []
    for k in range(len(t)):
        w, a = gyr[k] - bg, acc[k] - ba
        Rm = R @ Exp(w * dt / 2)
        F = np.eye(15)
        F[:3, 3:6], F[3:6, 6:9], F[3:6, 12:], F[6:9, 6:9], F[6:9, 9:12] = I * dt, -Rm @ hat(a) * dt, -Rm * dt, Exp(-w * dt), -Jr(w * dt) * dt
        p, v = p + v * dt + .5 * (Rm @ a + G) * dt**2, v + (Rm @ a + G) * dt
        R = R @ Exp(w * dt)
        P = F @ P @ F.T + np.diag([0.] * 3 + [1e-4 * dt] * 3 + [1e-6 * dt] * 3 + [1e-10 * dt] * 3 + [1e-8 * dt] * 3)
        if (k + 1) % every == 0:
            pt, vt, _, Rt, _ = trajectory(t[k] + dt)
            r = np.r_[pt + rng.normal(size=3) * sp - p, Log(R.T @ Rt @ Exp(rng.normal(size=3) * sr))]
            H = np.zeros((6, 15))
            H[:3, :3], H[3:, 6:9] = I, I
            K = np.linalg.solve(H @ P @ H.T + np.diag([sp**2] * 3 + [sr**2] * 3), H @ P).T
            d = K @ r
            p, v, R, bg, ba = p + d[:3], v + d[3:6], R @ Exp(d[6:9]), bg + d[9:12], ba + d[12:]
            P = (np.eye(15) - K @ H) @ P
            P = .5 * (P + P.T)
            err.append(np.linalg.norm(p - pt))
    return np.array(err), bg, ba


if __name__ == "__main__":
    t, dt, g, a = simulate()
    p, v, _, R, _ = trajectory(0)
    pre = Preintegration(np.zeros(3), np.zeros(3))
    marks = {1: None, 5: None, 20: None}
    for k in range(len(t)):
        pre.add(g[k], a[k], dt)
        s = round((k + 1) * dt, 6)
        if s in marks:
            marks[s] = np.linalg.norm(pre.predict(R, v, p)[2] - trajectory(s)[0])
    print("dead reckoning with uncorrected biases:", ", ".join(f"{e:.2f} m after {s} s" for s, e in marks.items()))
    bg, ba = np.array([.01, -.008, .005]), np.array([.05, -.03, .04])
    A, B = Preintegration(np.zeros(3), np.zeros(3)), Preintegration(bg, ba)
    for k in range(200):
        A.add(g[k], a[k], dt), B.add(g[k], a[k], dt)
    c = A.corrected(bg, ba)
    print(f"1 s, bias corrected by the Jacobian instead of re-integrating: {np.linalg.norm(c[2] - B.dp) * 1e3:.3f} mm, "
          f"{np.rad2deg(np.linalg.norm(Log(c[0].T @ B.dR))):.5f} deg off (without: {np.linalg.norm(A.dp - B.dp) * 1e3:.1f} mm)")
    assert np.linalg.norm(c[2] - B.dp) < 0.05 * np.linalg.norm(A.dp - B.dp)
    S = []
    for s in range(200):  # the propagated covariance against the spread of simulated noise
        r, q = np.random.default_rng(s), Preintegration(np.zeros(3), np.zeros(3))
        for k in range(100):
            q.add(g[k] + r.normal(size=3) * 1e-3 / np.sqrt(dt), a[k] + r.normal(size=3) * 1e-2 / np.sqrt(dt), dt)
        S.append(np.r_[q.dv, q.dp])
    print("0.5 s covariance, sigma of v and p: propagated", np.round(np.sqrt(np.diag(q.cov))[[3, 6]] * 1e3, 3), "simulated", np.round(np.std(S, 0)[[0, 3]] * 1e3, 3), "(mm/s, mm)")
    e, b, c = eskf(t, dt, g, a)
    print(f"ESKF with a pose at 10 Hz (2 cm noise): rmse {np.sqrt(np.mean(e[50:]**2)) * 100:.2f} cm; gyro bias off by {np.linalg.norm(b - bg):.4f} rad/s, accelerometer bias by {np.linalg.norm(c - ba):.3f} m/s^2")
    assert np.sqrt(np.mean(e[50:]**2)) < 0.02
