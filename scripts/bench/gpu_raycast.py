"""Throughput of batched 2-D raycasting against line primitives on the GPU: W worlds x R rays x S segments."""
import time, torch
dev = "cuda"; print(torch.__version__, torch.cuda.get_device_name())
def cast(o, d, A, B, tau=None):
    # o, d: (R,2) rays; A, B: (W,S,2) segment ends -> range (W,R): nearest hit (softmin with tau)
    e = B - A                                                 # (W,S,2)
    den = d[None, :, None, 0] * e[:, None, :, 1] - d[None, :, None, 1] * e[:, None, :, 0]  # (W,R,S)
    w = A[:, None] - o[None, :, None]                         # (W,R,S,2)
    t = (w[..., 0] * e[:, None, :, 1] - w[..., 1] * e[:, None, :, 0]) / den
    u = (w[..., 0] * d[None, :, None, 1] - w[..., 1] * d[None, :, None, 0]) / den
    if tau is None:
        ok = (t > 0) & (u >= 0) & (u <= 1); t = torch.where(ok, t, torch.full_like(t, 30.0)); return t.min(-1).values
    soft_ok = torch.sigmoid(u / 0.01) * torch.sigmoid((1 - u) / 0.01) * torch.sigmoid(t / 0.01)
    t = soft_ok * t + (1 - soft_ok) * 30.0
    return -tau * torch.logsumexp(-t / tau, -1)
for W, R, S, chunk in ((1000, 27000, 50, 25), (4000, 27000, 50, 25), (1000, 27000, 200, 8)):
    torch.manual_seed(0)
    o = torch.rand(R, 2, device=dev) * 10; a = torch.rand(R, device=dev) * 6.283
    d = torch.stack([a.cos(), a.sin()], -1); meas = torch.rand(W, R, device=dev) * 10
    A = torch.rand(W, S, 2, device=dev) * 10; B = A + torch.randn(W, S, 2, device=dev)
    for grad in (False, True):
        A_ = A.clone().requires_grad_(grad); B_ = B.clone().requires_grad_(grad)
        torch.cuda.synchronize(); torch.cuda.reset_peak_memory_stats(); t0 = time.perf_counter()
        for _ in range(3):
            loss = 0
            for i in range(0, W, chunk):
                r = cast(o, d, A_[i:i+chunk], B_[i:i+chunk], tau=0.02 if grad else None)
                l = ((r - meas[i:i+chunk]) ** 2).clamp(max=1.0).sum()
                if grad: l.backward()
                loss = loss + l.detach()
        torch.cuda.synchronize(); dt = (time.perf_counter() - t0) / 3
        print(f"W={W} R={R} S={S} grad={grad}: {1000*dt:.0f} ms per evaluation of all worlds, "
              f"{W*R*S/dt/1e9:.1f} G ray-segment tests/s, peak {torch.cuda.max_memory_allocated()/1e9:.2f} GB")
