-- Cartographer 2D for carto_offline: the same settings as cartographer/diag.lua (official defaults,
-- nothing tuned), with the same environment switches. CARTO_NOFILTER defaults to 1 here as in
-- run_offline.sh (a pose for every scan).
include "map_builder.lua"
include "trajectory_builder.lua"

MAP_BUILDER.use_trajectory_builder_2d = true
TRAJECTORY_BUILDER_2D.use_imu_data = (os.getenv("CARTO_IMU") ~= "0")
if os.getenv("CARTO_NOLOOP") == "1" then POSE_GRAPH.optimize_every_n_nodes = 0 end
if (os.getenv("CARTO_NOFILTER") or "1") == "1" then
  TRAJECTORY_BUILDER_2D.motion_filter.max_distance_meters = 0.
  TRAJECTORY_BUILDER_2D.motion_filter.max_angle_radians = 0.
  TRAJECTORY_BUILDER_2D.motion_filter.max_time_seconds = 0.
end
if os.getenv("CARTO_CSM") == "1" then TRAJECTORY_BUILDER_2D.use_online_correlative_scan_matching = true end
for stmt in string.gmatch(os.getenv("CARTO_SET") or "", "[^;]+") do
  assert(load(stmt))()
end
return {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,
  use_odometry = (os.getenv("CARTO_ODOM") or "1") == "1",
}
