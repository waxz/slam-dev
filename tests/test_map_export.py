"""map_export's static-wall test: a wall stays (with its range noise), a passer-by that later beams see through goes,
and the point cloud and the grid hold the same walls."""

import json

import map_export as ME
import numpy as np


def scans_of_a_wall(rng, n=40, noise=0.01, person_until=5):
    """A wall at x = 5 (y in -2..2) seen from (0, y0) for n scans; the first person_until scans also see a person at
    (2.5, 0) who then leaves (later beams pass where they stood). The rule drops what was seen through more than 4x
    as often as it was hit: a passer-by (here 5 of 40 scans), not something there a quarter of the time or more."""
    rays = []
    for k in range(n):
        y0 = 0.02 * k
        ang = np.radians(np.linspace(-20, 20, 161))
        r = (5.0 / np.cos(ang)) + rng.normal(0, noise, len(ang))
        H = np.c_[r * np.cos(ang), y0 + r * np.sin(ang)]
        if k < person_until:
            near = np.abs(H[:, 1] * 2.5 / 5.0 - 0.0) < 0.15  # beams that the person blocks
            H[near] = np.c_[np.full(near.sum(), 2.5), H[near, 1] * 2.5 / 5.0]
        rays.append(((0.0, y0), H))
    return rays


def test_wall_kept_person_dropped():
    rays = scans_of_a_wall(np.random.default_rng(0))
    H = np.vstack([h for _, h in rays])
    ev = ME.Evidence(rays, H, 0.05)
    stays = scans_of_a_wall(np.random.default_rng(0), person_until=20)  # there half the time: kept (semi-static)
    Hs = np.vstack([h for _, h in stays])
    Vs, _ = ME.static_voxels(Hs, ME.Evidence(stays, Hs, 0.05), 2)
    assert (np.abs(Vs[:, 0] - 2.5) < 0.1).sum() > 0
    V, st = ME.static_voxels(H, ev, 2)
    wall = np.abs(V[:, 0] - 5.0) < 0.1
    person = np.abs(V[:, 0] - 2.5) < 0.1
    assert person.sum() == 0, "the person was seen through by later beams"
    assert wall.sum() > 50 and st["seen_through"] > 0
    # the wall's noise band survives on both sides (the margin): its centre stays at 5 m
    assert abs(np.median(V[wall, 0]) - 5.0) < 0.01


def test_point_cloud_and_grid_agree(tmp_path):
    rays = scans_of_a_wall(np.random.default_rng(1))
    t = np.arange(len(rays)) * 0.1
    nb = len(rays[0][1])
    ang = np.radians(np.linspace(-20, 20, nb))
    # a scan file and a trajectory for export(): the hits back to ranges at the sensor poses (heading 0)
    scans = np.array([np.hypot(*(h - p).T) for p, h in rays], np.float32)
    with open(tmp_path / "s.bin", "wb") as f:
        np.array([len(rays), nb], "<i4").tofile(f)
        np.array([0.1], "<f8").tofile(f)
        t.astype("<f8").tofile(f)
        np.arctan2(*(rays[0][1] - rays[0][0]).T[::-1]).astype("<f8").tofile(f)
        np.zeros(nb).tofile(f)
        scans.tofile(f)
    with open(tmp_path / "t.tum", "w") as f:
        for ti, (p, _) in zip(t, rays, strict=True):
            f.write(f"{ti} {p[0]} {p[1]} 0 0 0 0 1\n")
    ME.export(tmp_path / "s.bin", tmp_path / "t.tum", tmp_path / "out", log=lambda *_: None)
    J = json.loads((tmp_path / "out" / "export.json").read_text())
    assert J["points"]["points"] == J["grid"]["occupied"]  # same voxel and cell size: the same walls
    assert J["points"]["dropped_seen_through"] > 0
    assert ang.shape[0] == nb
