#!/usr/bin/env bash
# usage: run.sh <sim_dir with data.npz+gt.tum> <out_dir> [odom=0|1] [rate] [odom_key=odom|odom_imu]
set -eo pipefail
[ -n "$ROS_DOMAIN_ID" ] || export ROS_DOMAIN_ID=0
here=$(cd "$(dirname "$0")" && pwd)
sim=$(realpath "$1"); out=$(realpath -m "$2"); export CARTO_ODOM=${3:-0}; rate=${4:-2}; key=${5:-odom}
mkdir -p "$out"; rm -rf "$out/bag"
set +u; source /opt/ros/jazzy/setup.bash
# ROS jazzy bindings are built for Python 3.12 but ros2's shebang is /usr/bin/python3
/usr/bin/python3.12 "$here/export_bag.py" "$sim/data.npz" "$out/bag" --odom-key "$key"
/opt/ros/jazzy/lib/cartographer_ros/cartographer_node \
  -configuration_directory "$here" -configuration_basename "${CARTO_CONFIG:-backpack_2d.lua}" \
  --ros-args -p use_sim_time:=true -r scan:=/scan -r imu:=/imu -r odom:=/odom \
  > "$out/carto.log" 2>&1 &
cpid=$!
/usr/bin/python3.12 "$here/record_tum.py" "$out/est.tum" &
rpid=$!
sleep 4
/usr/bin/python3.12 /opt/ros/jazzy/bin/ros2 bag play "$out/bag" --clock --rate "$rate" > "$out/play.log" 2>&1
wait $rpid || true
kill $cpid 2>/dev/null || true
wc -l "$out/est.tum"
