// Cartographer 1.0 pieces used as plugin modules. The conda package does not install the internal scan-matcher and
// voxel-filter headers, so the exported classes are declared here (as in Cartographer 1.0's headers); objects are
// placement-new'd into oversized buffers, so a layout difference in these declarations cannot overrun memory.

#include <memory>

#include "cartographer/common/configuration_file_resolver.h"
#include "cartographer/common/lua_parameter_dictionary.h"
#include "cartographer/mapping/2d/probability_grid.h"
#include "cartographer/mapping/2d/probability_grid_range_data_inserter_2d.h"
#include "cartographer/mapping/proto/scan_matching/ceres_scan_matcher_options_2d.pb.h"
#include "cartographer/mapping/proto/scan_matching/real_time_correlative_scan_matcher_options.pb.h"
#include "cartographer/mapping/value_conversion_tables.h"
#include "cartographer/sensor/point_cloud.h"
#include "cartographer/sensor/proto/adaptive_voxel_filter_options.pb.h"
#include "cartographer/sensor/range_data.h"
#include "cartographer/transform/rigid_transform.h"
#include "ceres/ceres.h"

namespace cartographer {
namespace sensor {
PointCloud AdaptiveVoxelFilter(const PointCloud& point_cloud, const proto::AdaptiveVoxelFilterOptions& options);
proto::AdaptiveVoxelFilterOptions CreateAdaptiveVoxelFilterOptions(common::LuaParameterDictionary* dict);
}  // namespace sensor
namespace mapping {
namespace scan_matching {
proto::CeresScanMatcherOptions2D CreateCeresScanMatcherOptions2D(common::LuaParameterDictionary* dict);
proto::RealTimeCorrelativeScanMatcherOptions CreateRealTimeCorrelativeScanMatcherOptions(
    common::LuaParameterDictionary* dict);
class CeresScanMatcher2D {
 public:
  explicit CeresScanMatcher2D(const proto::CeresScanMatcherOptions2D& options);
  virtual ~CeresScanMatcher2D();
  void Match(const Eigen::Vector2d& target_translation, const transform::Rigid2d& initial_pose_estimate,
             const sensor::PointCloud& point_cloud, const Grid2D& grid, transform::Rigid2d* pose_estimate,
             ceres::Solver::Summary* summary) const;
};
class RealTimeCorrelativeScanMatcher2D {
 public:
  explicit RealTimeCorrelativeScanMatcher2D(const proto::RealTimeCorrelativeScanMatcherOptions& options);
  double Match(const transform::Rigid2d& initial_pose_estimate, const sensor::PointCloud& point_cloud,
               const Grid2D& grid, transform::Rigid2d* pose_estimate) const;
};
}  // namespace scan_matching
}  // namespace mapping
}  // namespace cartographer

namespace carto = ::cartographer;

// Cartographer's matchers and filters with its configuration (trajectory_builder_2d.lua; the adaptive voxel filter as
// tuned in tune_carto.py: max_length 0.2, min_num_points 400).
struct CartoModules {
  explicit CartoModules(const std::string& config_dir) {
    auto resolver = std::make_unique<carto::common::ConfigurationFileResolver>(std::vector<std::string>{
        config_dir, std::string(std::getenv("CONDA_PREFIX") ? std::getenv("CONDA_PREFIX") : "") +
                        "/share/cartographer/configuration_files"});
    auto tb = carto::common::LuaParameterDictionary::NonReferenceCounted(
        "include \"trajectory_builder_2d.lua\" "
        "TRAJECTORY_BUILDER_2D.adaptive_voxel_filter.max_length = 0.2 "
        "TRAJECTORY_BUILDER_2D.adaptive_voxel_filter.min_num_points = 400 "
        "return TRAJECTORY_BUILDER_2D",
        std::move(resolver));
    const auto copts =
        carto::mapping::scan_matching::CreateCeresScanMatcherOptions2D(tb->GetDictionary("ceres_scan_matcher").get());
    const auto sopts = carto::mapping::scan_matching::CreateRealTimeCorrelativeScanMatcherOptions(
        tb->GetDictionary("real_time_correlative_scan_matcher").get());
    avf = carto::sensor::CreateAdaptiveVoxelFilterOptions(tb->GetDictionary("adaptive_voxel_filter").get());
    auto sub = tb->GetDictionary("submaps");
    inserter = std::make_unique<carto::mapping::ProbabilityGridRangeDataInserter2D>(
        carto::mapping::CreateProbabilityGridRangeDataInserterOptions2D(
            sub->GetDictionary("range_data_inserter")->GetDictionary("probability_grid_range_data_inserter").get()));
    ceres = new (buf1_) carto::mapping::scan_matching::CeresScanMatcher2D(copts);
    csm = new (buf2_) carto::mapping::scan_matching::RealTimeCorrelativeScanMatcher2D(sopts);
  }
  carto::sensor::proto::AdaptiveVoxelFilterOptions avf;
  std::unique_ptr<carto::mapping::ProbabilityGridRangeDataInserter2D> inserter;
  carto::mapping::scan_matching::CeresScanMatcher2D* ceres = nullptr;
  carto::mapping::scan_matching::RealTimeCorrelativeScanMatcher2D* csm = nullptr;

 private:
  alignas(64) char buf1_[1 << 16];
  alignas(64) char buf2_[1 << 16];
};
