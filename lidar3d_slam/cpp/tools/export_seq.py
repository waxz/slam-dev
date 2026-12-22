"""Write a simulated sequence for the C++ `slam3d`: seq.l3s (frames) and gt.txt (one row-major 4x4 per line).

python cpp/tools/export_seq.py --level L2 --out /tmp/seq_L2
"""

from __future__ import annotations

import argparse
import struct
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from run import get_data


def write_sequence(path, frames):
    with open(path, "wb") as f:
        f.write(b"L3S1")
        f.write(struct.pack("<I", len(frames)))
        for fr in frames:
            f.write(struct.pack("<dI", fr.stamp, len(fr.points)))
            f.write(struct.pack("<B", fr.odom is not None))
            f.write(
                np.asarray(
                    fr.odom if fr.odom is not None else np.eye(4), "<f8"
                ).tobytes()
            )
            f.write(struct.pack("<B", fr.gravity is not None))
            f.write(
                np.asarray(
                    fr.gravity if fr.gravity is not None else [0, 0], "<f8"
                ).tobytes()
            )
            f.write(np.asarray(fr.points, "<f4").tobytes())
            f.write(np.asarray(fr.frac, "<f4").tobytes())


def write_poses(path, poses):
    with open(path, "w") as f:
        for T in poses:
            f.write(" ".join(f"{v:.12g}" for v in np.asarray(T).reshape(-1)) + "\n")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--level", default="L2")
    ap.add_argument("--n", type=int, default=759)
    ap.add_argument("--cache", default="/tmp/claude-0/s/840028564401/scratchpad/l3d")
    ap.add_argument("--out", required=True, help="output prefix")
    a = ap.parse_args()
    frames, gt, _ = get_data(a.level, a.n, a.cache)
    write_sequence(a.out + ".l3s", frames)
    write_poses(a.out + "_gt.txt", gt)
    print(f"wrote {a.out}.l3s ({len(frames)} sweeps) and {a.out}_gt.txt")
