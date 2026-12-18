"""Regenerate the example environments (sim_envs/*.json) for scripts/sim2d.py.

    python sim_envs/make_envs.py
"""
import json
import math
from pathlib import Path

HERE = Path(__file__).resolve().parent


def poly(pts):
    return [[*pts[i], *pts[(i + 1) % len(pts)]] for i in range(len(pts))]


def box(cx, cy, w, h, ang=0.0):
    c, s = math.cos(ang), math.sin(ang)
    pts = [(-w / 2, -h / 2), (w / 2, -h / 2), (w / 2, h / 2), (-w / 2, h / 2)]
    return poly([(cx + c * x - s * y, cy + s * x + c * y) for x, y in pts])


def wall(x0, y0, x1, y1, doors=()):
    """A straight wall with door gaps: doors = (start, end) distances along it."""
    L = math.hypot(x1 - x0, y1 - y0)
    ux, uy = (x1 - x0) / L, (y1 - y0) / L
    cuts = [0.0] + [v for d in sorted(doors) for v in d] + [L]
    return [[x0 + ux * a, y0 + uy * a, x0 + ux * b, y0 + uy * b] for a, b in zip(cuts[::2], cuts[1::2]) if b - a > 1e-6]


def rooms():
    W, H = 40.0, 20.0
    walls = poly([(0, 0), (W, 0), (W, H), (0, H)])
    walls += wall(13, 0, 13, 20, doors=[(4, 6), (14, 16)]) + wall(27, 0, 27, 20, doors=[(8, 10)])
    walls += [[0, 10, 9, 10], [31, 10, 40, 10]]
    obstacles = (box(6, 5, 2.0, 1.5, 0.4) + box(8, 16, 1.5, 3.0) + box(19, 6, 3.0, 2.0, 0.3) + box(20, 15, 2.0, 2.0, 0.7)
                 + box(23, 11, 0.8, 0.8) + box(33, 5, 2.0, 2.0, 0.5) + box(36, 15, 3.0, 1.5, -0.3)
                 + poly([(31, 13), (33, 13), (32, 15)]) + box(5, 14, 0.8, 0.8))
    route = [[3, 2], [10, 2], [10, 5], [16, 5], [16, 12], [24, 12.5], [24, 9], [30, 9], [30, 12], [38.5, 12],
             [38.5, 18], [30, 18], [30, 9], [24, 9], [24, 13], [16, 13], [16, 15], [10, 15], [10, 8], [3, 8], [3, 2]]
    return {"name": "rooms", "about": "three rooms joined by doorways, boxes and columns (40 x 20 m)",
            "walls": walls, "obstacles": obstacles, "route": route, "laps": 1}


def office_ring():
    W, H, c = 50.0, 30.0, 2.4  # building, corridor width
    walls = poly([(0, 0), (W, 0), (W, H), (0, H)])
    # the office block inside the ring, its walls with doors onto the corridor
    walls += wall(c, c, W - c, c, doors=[(5.5, 6.5), (30.5, 31.5)])
    walls += wall(W - c, c, W - c, H - c, doors=[(12, 13)])
    walls += wall(W - c, H - c, c, H - c, doors=[(10, 11), (25, 26)])
    walls += wall(c, H - c, c, c, doors=[(8, 9)])
    # offices: partitions and an inner corridor wall, with doors between them
    for x in (14.0, 26.0, 38.0):
        walls += wall(x, c, x, H - c, doors=[(5.0, 6.0), (17.0, 18.0)])
    walls += wall(c, 15.0, W - c, 15.0, doors=[(3.0, 4.0), (21.0, 22.0), (38.0, 39.0)])
    obstacles = box(8, 8, 1.2, 0.8) + box(20, 20, 1.6, 0.8, 0.2) + box(44, 9, 0.6, 0.6) + box(31, 24, 1.0, 2.0)
    h = c / 2
    route = [[h, h], [W - h, h], [W - h, H - h], [h, H - h], [h, h],  # lap 1
             [8.9, h], [8.9, 6.0], [5.0, 6.0], [5.0, 10.0], [11.0, 10.0], [11.0, 6.0], [8.9, 6.0], [8.9, h],  # an office
             [W - h, h], [W - h, H - h], [h, H - h], [h, h]]  # lap 2
    return {"name": "office_ring", "about": "a ring corridor around offices with doors (50 x 30 m); two laps and a visit",
            "walls": walls, "obstacles": obstacles, "route": route, "laps": 1}


def corridor():
    L, w = 60.0, 2.5
    walls = wall(0, 0, L, 0, doors=[(15, 16), (40, 41)]) + wall(0, w, L, w, doors=[(28, 29.2)])
    walls += [[0, 0, 0, w], [L, 0, L, w]]
    # alcoves behind the doors
    for a, b, y0, y1 in ((15, 16, 0, -1.5), (40, 41, 0, -1.5), (28, 29.2, w, w + 1.5)):
        walls += [[a, y0, a, y1], [a, y1, b, y1], [b, y1, b, y0]]
    route = [[1.5, w / 2], [L - 1.5, w / 2], [1.5, w / 2]]
    return {"name": "corridor", "about": "a 60 m corridor, nearly featureless (the along-axis degeneracy), there and back",
            "walls": walls, "obstacles": [], "route": route, "laps": 1}


def hub():
    """Four corridors meeting at a round hub (as in the aces log), a square ring around them: straight walls and arcs."""
    S, c, R, h = 40.0, 2.4, 4.0, 1.2  # outer square, corridor width, hub radius, half corridor width
    walls = poly([(0, 0), (S, 0), (S, S), (0, S)])
    m = S / 2
    # the four blocks between the ring and the cross corridors, cut by the hub's circle near the centre
    dx = math.sqrt(R * R - h * h)  # where a corridor wall meets the hub circle
    for sx in (-1, 1):
        for sy in (-1, 1):
            xa, xb = sorted((m + sx * h, m + sx * (m - c)))
            ya, yb = sorted((m + sy * h, m + sy * (m - c)))
            # outer sides of the block (towards the ring) and its corridor sides up to the hub
            xr = m + sx * (m - c)
            yr = m + sy * (m - c)
            walls += [[xr, m + sy * h, xr, yr], [m + sx * h, yr, xr, yr]]
            walls += [[m + sx * h, m + sy * dx, m + sx * h, yr], [m + sx * dx, m + sy * h, xr, m + sy * h]]
    # the hub: four arcs between the corridor mouths
    a = math.degrees(math.atan2(h, dx))
    arcs = [[m, m, R, a, 90 - a], [m, m, R, 90 + a, 180 - a], [m, m, R, 180 + a, 270 - a], [m, m, R, 270 + a, 360 - a]]
    obstacles = box(6, 6, 1.0, 1.0) + box(33, 30, 0.8, 1.6)
    route = [[h, h], [S - h, h], [S - h, S - h], [h, S - h], [h, h], [h, m], [S - h, m], [S - h, S - h], [m, S - h],
             [m, h], [S - h, h], [S - h, m], [m - 2.5, m], [m, m - 2.5], [m + 2.5, m], [m, m + 2.5], [m - 2.5, m], [h, m]]
    return {"name": "hub", "about": "corridors meeting at a round hub inside a square ring (40 x 40 m), as in aces",
            "walls": walls, "arcs": arcs, "obstacles": obstacles, "route": route, "laps": 1}


if __name__ == "__main__":
    for env in (rooms(), office_ring(), corridor(), hub()):
        (HERE / f"{env['name']}.json").write_text(json.dumps(env, indent=1))
        print(env["name"], len(env["walls"]), "walls", len(env.get("arcs", [])), "arcs", len(env["obstacles"]), "obstacle segments")
