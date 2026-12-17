#!/usr/bin/env bash
# Map-in-the-loop experiment: simulator built from a map, mapping on recording A, localization of recording B.
#   bash map_loop_experiment.sh <world_bench.bin> <path.tum> <real_seq_dir> <out_dir>
# world_bench.bin: cleaned map (bench_prep.py + map_clean); path.tum: true path in the world frame;
# real_seq_dir: stamps / beam timing source. Ground truth is used only by eval_loc.py.
set -euo pipefail
cd "$(dirname "$0")"
WORLD=$1; TRAJ=$2; REF=$3; M=$4
P=${PYTHON:-../../.venv/bin/python}; F=cpp_frontend/build
for r in 1 2; do $P map_sim.py "$WORLD" "$TRAJ" "$REF" "$M/rec$r" --seed $r > /dev/null & done; wait
$P -c "
import sys; sys.path.insert(0,'cpp_frontend'); import run_cpp
from pathlib import Path
for r in ('rec1','rec2'): run_cpp.export(Path('$M/'+r),'odom_imu')"
A=$M/rec1/scans_odom_imu_bt.bin; B=$M/rec2/scans_odom_imu_bt.bin
$F/ct_frontend "$A" "$M/A_front.tum" > /dev/null &
$F/ct_frontend "$A" "$M/A_slam.tum" --slam > /dev/null &
$F/ct_frontend "$A" "$M/A_slam_mo.tum" --slam --map-opt 3 > /dev/null &
wait
$P eval_loc.py "$M/rec1" "$M/A_front.tum:A_front_end" "$M/A_slam.tum:A_slam" "$M/A_slam_mo.tum:A_slam_mapopt" \
  | grep -v '^{' | sed 's/^/mapping A: /'
mkpts() {  # map points = the recording's non-test scans placed at a trajectory
  $P cpp_frontend/bench_prep.py "$M/rec1" "$M/$1.bin" --traj "$2" --all > /dev/null
  $P -c "import map_sim; map_sim.world_points(map_sim.load_bench('$M/$1.bin')).tofile('$M/$1.f32')"
}
mkpts map_front "$M/A_front.tum"; mkpts map_slam "$M/A_slam.tum"; mkpts map_slam_mo "$M/A_slam_mo.tum"
$F/map_clean "$M/map_slam_mo.bin" "$M/map_slam_mo_clean.bin" > /dev/null
$P -c "import map_sim; map_sim.world_points(map_sim.load_bench('$M/map_slam_mo_clean.bin')).tofile('$M/map_slam_mo_clean.f32')"
# start pose of B in the map frame: given, as AMCL's initial pose
read -r X Y T < <($P -c "
import numpy as np; a=np.loadtxt('$M/rec2/gt.tum'); print(a[0,1], a[0,2], 2*np.arctan2(a[0,6],a[0,7]))")
labs=()
for mp in oracle:$M/rec1/oracle.f32 world:$M/rec1/world.f32 front:$M/map_front.f32 slam:$M/map_slam.f32 \
          slam_mo:$M/map_slam_mo.f32 slam_mo_clean:$M/map_slam_mo_clean.f32; do
  lab=${mp%%:*}; f=${mp#*:}; labs+=("$lab")
  $F/ct_frontend "$B" "$M/loc_$lab.tum" --loc-map "$f" --loc-init "$X" "$Y" "$T" --cov-out "$M/loc_$lab.cov" > /dev/null &
done; wait
runs=(); covs=()
for lab in "${labs[@]}"; do runs+=("$M/loc_$lab.tum:map=$lab"); covs+=(--cov "map=$lab=$M/loc_$lab.cov"); done
$P eval_loc.py "$M/rec2" "${runs[@]}" "${covs[@]}" | grep -v '^{' | sed 's/^/localize B, /'
