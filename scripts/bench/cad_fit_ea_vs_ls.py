"""EA (differential evolution) vs least squares / dynamic programming for CAD primitive fitting (docs/cad_optimizers.md)."""
import time, math, numpy as np
from scipy.optimize import differential_evolution, least_squares
rng = np.random.default_rng(0)
SIG = 0.01

def tls(X):
    m = X.mean(0); _, _, vt = np.linalg.svd(X - m); n = vt[1]
    return math.atan2(n[1], n[0]), float(n @ m)
def line_cost(p, X):
    th, rho = p; return float(np.sum((X @ [math.cos(th), math.sin(th)] - rho) ** 2))
def ang_err(a, b):  # line normals: modulo pi
    d = (a - b) % math.pi; return min(d, math.pi - d)

def exp_line(T=100):
    E = {"ls": [], "de": []}
    for _ in range(T):
        th0 = rng.uniform(0, math.pi); rho0 = rng.uniform(-3, 3)
        n = np.array([math.cos(th0), math.sin(th0)]); t = np.array([-n[1], n[0]])
        X = rho0 * n + np.outer(rng.uniform(-2, 2, 300), t) + rng.normal(0, SIG, (300, 2))
        t0 = time.perf_counter(); th, rho = tls(X); t1 = time.perf_counter()
        if math.cos(th - th0) < 0: th, rho = th + math.pi, -rho
        E["ls"].append((ang_err(th, th0), abs(rho - rho0), t1 - t0, 1))
        t0 = time.perf_counter()
        r = differential_evolution(line_cost, [(0, 2 * math.pi), (-5, 5)], args=(X,), tol=1e-10, seed=1, polish=False, maxiter=2000)
        t1 = time.perf_counter(); th, rho = r.x
        if math.cos(th - th0) < 0: th, rho = th + math.pi, -rho
        E["de"].append((ang_err(th, th0), abs(rho - rho0), t1 - t0, r.nfev))
    for k, v in E.items():
        v = np.array(v); print(f"line {k}: angle err median {np.degrees(np.median(v[:,0])):.4f} deg  offset err median {1000*np.median(v[:,1]):.2f} mm  "
                               f"p95 {1000*np.percentile(v[:,1],95):.2f} mm  time {1000*np.median(v[:,2]):.3f} ms  evals {np.median(v[:,3]):.0f}")

def kasa(X):
    A = np.c_[2 * X, np.ones(len(X))]; b = (X ** 2).sum(1)
    c = np.linalg.lstsq(A, b, rcond=None)[0]; return c[0], c[1], math.sqrt(c[2] + c[0] ** 2 + c[1] ** 2)
def circ_res(p, X): return np.hypot(X[:, 0] - p[0], X[:, 1] - p[1]) - p[2]

def exp_arc(span_deg, T=60):
    E = {"ls": [], "de": []}
    for _ in range(T):
        c0 = rng.uniform(-2, 2, 2); r0 = rng.uniform(1, 5); a0 = rng.uniform(0, 2 * math.pi)
        a = a0 + np.radians(rng.uniform(0, span_deg, 200))
        X = c0 + r0 * np.c_[np.cos(a), np.sin(a)] + rng.normal(0, SIG, (200, 2))
        t0 = time.perf_counter(); p = least_squares(circ_res, kasa(X), args=(X,), method="lm").x; t1 = time.perf_counter()
        E["ls"].append((np.hypot(*(p[:2] - c0)), abs(p[2] - r0), t1 - t0, 1))
        lo = X.min(0) - 30; hi = X.max(0) + 30
        t0 = time.perf_counter()
        r = differential_evolution(lambda q: float(np.sum(circ_res(q, X) ** 2)), [(lo[0], hi[0]), (lo[1], hi[1]), (0.3, 30)],
                                   tol=1e-10, seed=1, polish=False, maxiter=3000)
        t1 = time.perf_counter(); p = r.x
        E["de"].append((np.hypot(*(p[:2] - c0)), abs(p[2] - r0), t1 - t0, r.nfev))
    for k, v in E.items():
        v = np.array(v); print(f"arc {span_deg:>3} deg {k}: centre err median {1000*np.median(v[:,0]):.1f} mm p95 {1000*np.percentile(v[:,0],95):.1f}  "
                               f"radius err median {1000*np.median(v[:,1]):.1f} mm  time {1000*np.median(v[:,2]):.2f} ms  evals {np.median(v[:,3]):.0f}")

# --- segmentation of an ordered chain into lines: DP (exact) vs split-and-merge vs DE over breakpoints
def make_chain(k):
    V = [np.zeros(2)]; h = rng.uniform(0, 2 * math.pi)
    for _ in range(k):
        h += math.radians(rng.choice([-1, 1]) * rng.uniform(25, 110)); V.append(V[-1] + rng.uniform(0.6, 2.5) * np.array([math.cos(h), math.sin(h)]))
    P, lab = [], []
    for i in range(k):
        L = np.linalg.norm(V[i + 1] - V[i]); m = int(L / 0.025)
        s = np.linspace(0, 1, m, endpoint=False); P.append(V[i] + np.outer(s, V[i + 1] - V[i])); lab += [i] * m
    P = np.vstack(P) + rng.normal(0, SIG, (len(lab), 2)); return P, np.array(lab)
def seg_sse(P):
    if len(P) < 3: return 0.0
    m = P.mean(0); return float(np.linalg.svd(P - m, compute_uv=False)[1] ** 2)
PEN = 25.0  # per-segment penalty (BIC-like), in units of sigma^2
def total(P, bps):
    b = [0] + sorted(bps) + [len(P)]
    return sum(seg_sse(P[b[i]:b[i + 1]]) / SIG ** 2 for i in range(len(b) - 1)) + PEN * (len(b) - 1)
def dp(P, minlen=4):
    n = len(P); C = np.full(n + 1, np.inf); C[0] = 0; arg = np.zeros(n + 1, int)
    # prefix sums for O(1) segment scatter
    S1 = np.r_[np.zeros((1, 2)), np.cumsum(P, 0)]; S2 = np.r_[np.zeros((1, 3)), np.cumsum(np.c_[P[:, 0]**2, P[:, 0]*P[:, 1], P[:, 1]**2], 0)]
    def sse(i, j):
        m = j - i; s = (S1[j] - S1[i]) / m; q = (S2[j] - S2[i]) / m
        a, b, c = q[0] - s[0]**2, q[1] - s[0]*s[1], q[2] - s[1]**2
        return m * ((a + c) / 2 - math.sqrt(((a - c) / 2) ** 2 + b * b))
    for j in range(minlen, n + 1):
        best = np.inf
        for i in range(0, j - minlen + 1):
            if C[i] == np.inf: continue
            v = C[i] + sse(i, j) / SIG ** 2 + PEN
            if v < best: best, arg[j] = v, i
        C[j] = best
    b, j = [], n
    while j > 0: j = arg[j]; b.append(j)
    return sorted(b)[1:]
def split_merge(P, tol=0.04):
    def rec(i, j):
        X = P[i:j]; d = X[-1] - X[0]; n = np.array([-d[1], d[0]]) / (np.linalg.norm(d) + 1e-12)
        e = np.abs((X - X[0]) @ n); k = int(np.argmax(e))
        return rec(i, i + k) + [i + k] + rec(i + k, j) if e[k] > tol and 3 < k < len(X) - 3 else []
    return rec(0, len(P))
def de_seg(P, kmax=10):
    best = (np.inf, None, 0)
    for k in range(1, kmax):
        f = lambda z: total(P, list(np.clip(np.sort(z).astype(int), 1, len(P) - 1)))
        r = differential_evolution(f, [(1, len(P) - 1)] * k, seed=1, maxiter=300, tol=1e-8, polish=False)
        best = min(best, (r.fun, list(np.sort(r.x).astype(int)), r.nfev), key=lambda t: t[0])
        best = (best[0], best[1], best[2])
    return best
def bp_err(true, est):
    if len(true) != len(est): return None
    return float(np.max(np.abs(np.array(true) - np.array(est)))) * 0.025

def exp_seg(T=15):
    R = {"dp": [], "split": [], "de": []}
    for _ in range(T):
        k = rng.integers(3, 7); P, lab = make_chain(k); true = list(np.flatnonzero(np.diff(lab)) + 1)
        for name, fn in (("dp", lambda: dp(P)), ("split", lambda: split_merge(P)), ("de", lambda: de_seg(P)[1])):
            t0 = time.perf_counter(); b = fn(); t1 = time.perf_counter()
            R[name].append((len(b) == len(true), bp_err(true, b) or np.nan, total(P, b) - total(P, true), t1 - t0))
    for k, v in R.items():
        v = np.array(v, float); print(f"segment {k:5s}: right count {100*v[:,0].mean():.0f}%  max breakpoint err median {100*np.nanmedian(v[:,1]):.1f} cm  "
                                      f"cost - true cost median {np.median(v[:,2]):.1f}  time median {1000*np.median(v[:,3]):.0f} ms")

exp_line(); [exp_arc(s) for s in (20, 45, 120)]; exp_seg()
