#!/usr/bin/env bash
# Lifelong map maintenance in a changed world (after map_loop_experiment.sh, which made $M/rec1, rec2, map_slam.f32).
#   bash lifelong_experiment.sh <world_bench.bin> <path.tum> <real_seq_dir> <out_dir = map_loop_experiment's>
# Sessions B' and C' run in the same changed world (30 removed chunks, 30 added boxes); the stored map is map A.
set -euo pipefail
cd "$(dirname "$0")"
WORLD=$1; TRAJ=$2; REF=$3; M=$4; L=$M/ll
P=${PYTHON:-../../.venv/bin/python}; F=cpp_frontend/build/ct_frontend
mkdir -p "$L"
if [ "${SKIP_GEN:-0}" != 1 ]; then  # SKIP_GEN=1: reuse the changed-world recordings
for r in 2 3; do $P map_sim.py "$WORLD" "$TRAJ" "$REF" "$L/chg$r" --seed $r --changes 30 --change-seed 100 > /dev/null & done; wait
$P -c "
import sys; sys.path.insert(0,'cpp_frontend'); import run_cpp
from pathlib import Path
for r in ('chg2','chg3'): run_cpp.export(Path('$L/'+r),'odom_imu')"
fi
read -r X Y T < <($P -c "
import numpy as np; a=np.loadtxt('$M/rec2/gt.tum'); print(a[0,1], a[0,2], 2*np.arctan2(a[0,6],a[0,7]))")
loc() { $F "$1" "$2" --loc-map "$3" --loc-init "$X" "$Y" "$T" "${@:4}" > /dev/null 2>&1; }
for mp in o:$M/rec1/oracle.f32 A:$M/map_slam.f32; do m=${mp%%:*}; f=${mp#*:}
  loc "$L/chg2/scans_odom_imu_bt.bin" "$L/B_${m}_static.tum" "$f" &
  loc "$L/chg2/scans_odom_imu_bt.bin" "$L/B_${m}_ll.tum" "$f" --lifelong "$L/map_${m}B.f32" &
  loc "$M/rec2/scans_odom_imu_bt.bin" "$L/B0_${m}_ll.tum" "$f" --lifelong "$L/map_${m}B0.f32" &
done; wait
loc "$L/chg3/scans_odom_imu_bt.bin" "$L/C_A_stale.tum" "$M/map_slam.f32" &
loc "$L/chg3/scans_odom_imu_bt.bin" "$L/C_A_maint.tum" "$L/map_AB.f32" &
loc "$L/chg3/scans_odom_imu_bt.bin" "$L/C_o_stale.tum" "$M/rec1/oracle.f32" &
loc "$L/chg3/scans_odom_imu_bt.bin" "$L/C_o_maint.tum" "$L/map_oB.f32" &
wait
for m in o A; do
  echo "== stored map: $([ $m = o ] && echo perfect || echo 'SLAM map A')"
  $P eval_loc.py "$L/chg2" "$L/B_${m}_static.tum:B'_static" "$L/B_${m}_ll.tum:B'_lifelong" | grep -v '^{' | cut -c1-160
  $P eval_loc.py "$L/chg3" "$L/C_${m}_stale.tum:C'_old_map" "$L/C_${m}_maint.tum:C'_map_maintained_by_B'" | grep -v '^{' | cut -c1-160
  tol=$([ $m = o ] && echo 0.08 || echo 0.2)
  echo "changes (B'):"; $P eval_lifelong.py "$L/chg2" "$([ $m = o ] && echo $M/rec1/oracle.f32 || echo $M/map_slam.f32)" "$L/map_${m}B.f32" --truth-old "$M/rec1/oracle.f32" --truth-new "$L/chg2/oracle.f32" --tol-truth $tol
  echo "control (unchanged world):"; $P eval_lifelong.py "$M/rec2" "$([ $m = o ] && echo $M/rec1/oracle.f32 || echo $M/map_slam.f32)" "$L/map_${m}B0.f32" --truth-old "$M/rec1/oracle.f32" --truth-new "$M/rec1/oracle.f32" --tol-truth $tol
done
