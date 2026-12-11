#!/usr/bin/env bash
# usage: run_offline.sh <sim_dir> <out_dir> [odom=0|1] [odom_key=odom|odom_imu|gt]
# Offline Cartographer (as in the official offline demos): no real-time TF
# extrapolation; trajectory = optimised node poses read from the pbstream.
set -eo pipefail
here=$(cd "$(dirname "$0")" && pwd)
sim=$(realpath "$1"); out=$(realpath -m "$2"); export CARTO_ODOM=${3:-0}; key=${4:-odom}
# IMU_UP defaults in export_bag.py to ~100 Hz
export CARTO_NOFILTER=${CARTO_NOFILTER:-1}  # a pose for every scan (motion-filtered scans get none)
mkdir -p "$out"; rm -rf "$out/bag" "$out/bag.pbstream"
set +u; source /opt/ros/jazzy/setup.bash
/usr/bin/python3.12 "$here/export_bag.py" "$sim/data.npz" "$out/bag" --odom-key "$key"
/opt/ros/jazzy/lib/cartographer_ros/cartographer_offline_node \
  -configuration_directory "$here" -configuration_basenames "${CARTO_CONFIG:-diag.lua}" \
  -bag_filenames "$out/bag" \
  --ros-args -p use_sim_time:=true -r scan:=/scan -r imu:=/imu -r odom:=/odom \
  > "$out/carto.log" 2>&1 || true
ls "$out"/*.pbstream >/dev/null
python3 "$here/pbstream_nodes.py" "$out"/bag*.pbstream "$out/est.tum"
