"""Chapter 33: what "in time" means. A burst of slow sweeps with two kinds of queue; a late measurement used in two ways; a loop correction that the
controller sees or does not see."""
import numpy as np


def serve(cost, period=.1, newest_only=False):
    """One worker, one sweep every `period` s. Returns the age of the newest finished result at every sweep time, and how many sweeps were skipped."""
    n = len(cost)
    arrive = np.arange(n) * period
    free, k, done, skipped = 0., 0, [], 0  # done: (finished at, stamp of the sweep)
    while k < n:
        start = max(free, arrive[k])
        if newest_only:  # a queue that holds one item: the newest that has arrived
            j = min(n - 1, int(np.floor(start / period + 1e-9)))
            skipped += j - k
            k = j
        free = start + cost[k]
        done.append((free, arrive[k]))
        k += 1
    t, s = np.array(done).T
    i = np.searchsorted(t, arrive, side="right") - 1
    return np.where(i >= 0, arrive - s[np.maximum(i, 0)], np.nan), skipped


def queues():
    rng = np.random.default_rng(0)
    cost = rng.lognormal(np.log(.055), .25, 1200)  # two minutes at 10 Hz
    cost[400:500] *= 2.6  # ten seconds of open space: more points
    print(f"mean cost {1e3 * cost.mean():.0f} ms of 100 ms; age of the newest result (ms)")
    out = {}
    for name, newest in (("first in, first out", False), ("newest only", True)):
        a, skipped = serve(cost, newest_only=newest)
        a = 1e3 * a[~np.isnan(a)]
        out[name] = a
        print(f"  {name:20s} median {np.median(a):4.0f}  95 % {np.percentile(a, 95):5.0f}  worst {a.max():5.0f}  sweeps skipped {skipped}")
    assert cost.mean() < .1 and out["first in, first out"].max() > 4 * out["newest only"].max()


def late(delay=.08, seed=0):
    """A cart on a line, speed changing. Lidar place at 10 Hz (1 cm), ready `delay` s after its stamp; accelerometer at 200 Hz. Same filter gains."""
    rng = np.random.default_rng(seed)
    dt, n = .005, 12000
    t = np.arange(n) * dt
    acc = 1.5 * np.cos(1.1 * t) * np.sin(.3 * t)
    v = 1. + np.cumsum(acc) * dt
    x = np.cumsum(v) * dt
    imu = acc + rng.normal(0, .1, n) + .05  # noise and a constant bias
    d = int(round(delay / dt))
    gain = np.array([.5, 1.])
    err = {}
    for replay in (False, True):
        s = np.zeros((n, 2))
        s[0] = x[0], v[0]
        live = x.copy()  # what a controller was told at that moment
        for k in range(1, n):
            s[k] = s[k - 1] + dt * np.array([s[k - 1, 1], imu[k]])
            m = k - d  # the sweep whose result arrives now
            if m > 0 and m % 20 == 0:
                z = x[m] + np.random.default_rng(m).normal(0, .01)
                if replay:  # correct the state of that time, then go forward again with the stored IMU samples
                    s[m] += gain * (z - s[m, 0])
                    for j in range(m + 1, k + 1):
                        s[j] = s[j - 1] + dt * np.array([s[j - 1, 1], imu[j]])
                else:  # as if it had been measured now
                    s[k] += gain * (z - s[k, 0])
            live[k] = s[k, 0]
        err[replay] = np.abs(live[2000:] - x[2000:])
    print(f"place from a lidar that is {1e3 * delay:.0f} ms late, median error: used as if new {100 * np.median(err[False]):.1f} cm, put where it belongs and replayed {100 * np.median(err[True]):.1f} cm")
    assert np.median(err[False]) > 3 * np.median(err[True])


def frames(drift=.01, seconds=60):
    """A cart follows a straight line by steering on its lateral error. Its odometry slides sideways by 1 % of the way; a loop closure repairs it at 40 s."""
    dt, v = .02, 1.
    n = int(seconds / dt)
    out = {}
    for one_frame in (True, False):
        y = head = off = 0.  # truth; off: what odometry has slid
        fix = 0.  # map <- odom
        goal, w_all = 0., []
        for k in range(n):
            off += drift * v * dt
            odom = y + off
            if k == int(40 / dt):
                fix = -off
            if one_frame:
                e = odom + fix  # the correction is mixed into the pose
            else:  # the controller lives in odom; the planner moves the line there, slowly
                goal += np.clip(-fix - goal, -.1 * dt, .1 * dt)
                e = odom - goal
            w = np.clip(-4 * e - 4 * head, -10, 10)
            w_all.append(w)
            head += w * dt
            y += v * np.sin(head) * dt
        w_all = np.array(w_all)
        out[one_frame] = np.abs(np.diff(w_all)).max(), abs(y + (off + fix if one_frame else off - goal)), abs(y)
    a, b = out[True][0], out[False][0]
    print(f"loop correction of 40 cm: largest step of the steering command {a:.2f} rad/s when mixed into the pose, {b:.3f} rad/s with map -> odom apart")
    assert a > 20 * b


if __name__ == "__main__":
    queues()
    late()
    frames()
