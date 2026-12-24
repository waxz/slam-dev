"""NAME.cam (README.md): an index of its images and the camera IMU's samples."""
import struct
from pathlib import Path

import numpy as np

REC = struct.Struct("<BBHId")


class CamFile:
    def __init__(self, path):
        self.path = Path(path)
        rows, imu = [], []
        size = self.path.stat().st_size
        with open(self.path, "rb") as f:
            if f.read(8)[:4] != b"CAM1":
                raise ValueError(f"{path}: not a CAM1 recording")
            while len(h := f.read(REC.size)) == REC.size:
                kind, cam, _z, n, t = REC.unpack(h)
                if f.tell() + n > size:
                    break  # cut
                if kind == 2:
                    imu.append((t, *struct.unpack("<6d", f.read(n)[:48])))
                    continue
                rows.append((t, cam, f.tell(), n))
                f.seek(n, 1)
        R = np.array(rows, float).reshape(-1, 4)
        a, b = R[R[:, 1] == 0], R[R[:, 1] == 1]
        self.n_images = len(a), len(b)
        t, i, j = np.intersect1d(a[:, 0], b[:, 0], return_indices=True)  # pairs taken at the same moment
        self.t, self.at = t, (a[i, 2:].astype(int), b[j, 2:].astype(int))
        self.imu = np.array(imu, float).reshape(-1, 7)  # stamp, gyro, acc

    def __len__(self):
        return len(self.t)

    def image(self, k, cam):
        import cv2

        with open(self.path, "rb") as f:
            f.seek(self.at[cam][k][0])
            return cv2.imdecode(np.frombuffer(f.read(self.at[cam][k][1]), np.uint8), cv2.IMREAD_GRAYSCALE)
