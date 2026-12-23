"""L0 (docs/lio_design.md): the bag converter, the LID1 format and the replay over fastmq, on the smallest recording
with everything (MOLA's husky_benches_fragment.mcap, 16.7 MB; skipped when it is not on this machine)."""

import json
import struct
import subprocess
import sys
import time
from pathlib import Path

import pytest

LIO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(LIO / "tools"))
import lid  # noqa: E402

BAG = Path("/mnt/disk-1/datasets/lio/mola_husky/husky_benches_fragment.mcap")
LOADER = LIO / "build" / "loader3d"


@pytest.fixture(scope="module")
def converted(tmp_path_factory):
    pytest.importorskip("rosbags")
    if not BAG.exists():
        pytest.skip(f"no {BAG}")
    out = tmp_path_factory.mktemp("lid") / "frag.lid"
    meta = lid.convert(BAG, out)
    return out, meta


def test_convert_checks_and_mounting(converted):
    out, meta = converted
    c = meta["checks"]
    assert c["lidar"]["count"] == 60 and c["imu"]["count"] == 3000 and c["odom"]["count"] == 553
    assert all(c[k]["out_of_order"] == 0 for k in ("lidar", "imu", "odom"))
    assert 0.09 < c["lidar"]["sweep_span_s_median"] < 0.11  # a 10 Hz sweep (the fragment keeps every 5th)
    assert 9.6 < c["imu"]["acc_norm_mean"] < 10.0  # m/s^2
    assert meta["point_time_field"] == ["t (ns)"]
    e = meta["extrinsics"]
    assert e["base_frame"] == "base_link" and e["T_base_lidar"] and e["T_imu_lidar"]
    assert abs(e["T_base_lidar"][11] - 0.563) < 0.01  # lidar 0.527 + 0.036 m above the base (tf_static)


def test_file_layout(converted):
    out, _ = converted
    f = lid.LidFile(out)
    n = {1: 0, 2: 0, 3: 0}
    last = -1.0
    off = f.first
    for kind, _s, stamp, p in f.records():
        n[kind] += 1
        assert stamp >= last  # sorted by stamp
        last = stamp
    assert n == {1: 60, 2: 3000, 3: 553}
    assert off % 8 == 0 and all(int(o) % 8 == 0 for o in f.lidar_offsets)  # aligned records
    st, te, pts = f.frame(0)
    assert len(pts) > 10000 and 0 <= pts["t"].min() and pts["t"].max() <= te + 1e-6


@pytest.mark.parametrize("speed", ["0", "5"])
def test_loader_replay_equal_to_file(converted, speed):
    pytest.importorskip("fastmq")
    if not LOADER.exists():
        pytest.skip("loader3d not built")
    out, _ = converted
    prefix = f"lio_test_{speed}_{int(time.time() * 1000) % 100000}"
    p = subprocess.Popen([str(LOADER), str(out), "--prefix", prefix, "--speed", speed], stdout=subprocess.PIPE, text=True)
    try:
        r = lid.check(out, prefix, timeout=60)
    finally:
        summary = json.loads(p.communicate(timeout=30)[0].strip().splitlines()[-1])
    assert r["ok"], r
    assert summary["lidar"] == 60 and summary["imu"] == 3000 and summary["odom"] == 553


def test_ctl_message_layout():
    assert struct.calcsize("<IId") == 16  # lio_msgs.hpp CtlMsg


def test_diag_layout_and_parse():
    # lio_msgs.hpp LioDiag: 248 bytes, no implicit padding; the fields in order
    vals = [lid.DIAG_VERSION, 7, 123.5, 1.0, 2.0, 3.0, 4.0, 10.0, 1000, 600, 300, 5000, 50, 0.01, 0.04,
            1.0, 2.0, 3.0, 4.0, 5.0, 6.0] + list(range(15)) + [9.81, 0.1, 0.2, 0.3, 0.01, 0.02, 0.03, 1 | 16, 0.1, 0]
    b = lid.LIO_DIAG.pack(*vals)
    assert len(b) == 248
    d = lid.parse_diag(b)
    assert d["seq"] == 7 and d["stamp"] == 123.5 and d["ms"]["total"] == 10.0
    assert d["points_in"] == 1000 and d["effective"] == 300 and d["imu_samples"] == 50
    assert d["info_t"] == [1.0, 2.0, 3.0] and d["info_r"] == [4.0, 5.0, 6.0]
    assert d["p"] == [0, 1, 2] and d["ba"] == [12, 13, 14]
    assert d["flag_names"] == ["degenerate", "slow"]
    assert abs(d["period_s"] - 0.1) < 1e-6
    vals[0] = 99
    assert lid.parse_diag(lid.LIO_DIAG.pack(*vals)) is None  # another version


def test_stream_order_equals_the_sorted_file_and_a_late_record_is_an_error():
    import pytest

    recs = [(2, 0, 0.11, b"a"), (2, 0, 0.12, b"b"), (1, 0, 0.0, b"L0"), (2, 0, 0.2, b"c"), (1, 0, 0.11, b"L1")]
    got = [(r[0], r[1], r[4]) for r in lid.by_stamp(iter(recs), 1.0)]
    want = sorted(((s, k, i, p) for i, (k, _z, s, p) in enumerate(recs)))
    assert got == [(s, k, p) for s, k, _i, p in want]
    with pytest.raises(ValueError):
        list(lid.by_stamp(iter([(2, 0, 0.0, b""), (2, 0, 5.0, b""), (1, 0, 0.0, b""), (2, 0, 5.1, b""), (1, 0, -1.0, b"")]), 1.0))


def test_the_lidar_drivers_own_imu_is_chosen():
    from types import SimpleNamespace as C

    cam, own = C(topic="/alphasense_driver_ros/imu"), C(topic="/os_cloud_node/imu")
    assert lid.pick_imu([cam, own], "/os_cloud_node/points") is own
    assert lid.pick_imu([cam], "/os_cloud_node/points") is cam
    assert lid.pick_imu([cam, own], "/points") is cam  # nothing to tell them apart: the first, with a warning
