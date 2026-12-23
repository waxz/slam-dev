"""The grid must never admit more memory than its budget, and a run over its limit must die alone."""
import subprocess
import sys
import threading
import time
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import l3d_grid as g  # noqa: E402


def test_admitted_limits_never_exceed_the_budget():
    b, seen, lock, live = g.Budget(16), [], threading.Lock(), [0]

    def job(n):
        b.acquire(n)
        with lock:
            live[0] += n
            seen.append(live[0])
        time.sleep(0.01)
        with lock:
            live[0] -= n
        b.release(n)

    ts = [threading.Thread(target=job, args=(n,)) for n in (7, 7, 7, 5, 5, 16, 1, 7)]
    [t.start() for t in ts]
    [t.join(10) for t in ts]
    assert len(seen) == 8 and max(seen) <= 16 and b.used == 0


def test_a_run_that_can_never_fit_is_refused():
    with pytest.raises(MemoryError):
        g.Budget(4).acquire(5)


def test_a_run_over_its_limit_is_killed():
    if subprocess.run(["systemd-run", "--user", "--scope", "--quiet", "true"], capture_output=True).returncode:
        pytest.skip("no systemd user session")
    r = subprocess.run(g.capped([sys.executable, "-c", "x = bytearray(300 * 1024**2); print('alive')"], 100 * 1024**2),
                       capture_output=True, text=True)
    assert r.returncode != 0 and "alive" not in r.stdout


def test_an_input_change_is_relative_to_the_variant():
    assert g.jitter_sets(["pre.rmin=0.3"], 3)[-1] == "pre.rmin=0.31"
    assert g.jitter_sets([], 1)[-1] == "pre.rmax=49.7"
