// src/core/include/slam_core.hpp - Main SLAM engine

#pragma once

#include "types.hpp"
#include "sensor_interface.hpp"
#include "preprocessing.hpp"
#include "gaussian_map.hpp"
#include "optimization.hpp"
#include "loop_closure.hpp"
#include "../../utils/logger.hpp"
#include "../../utils/configuration.hpp"

#include <memory>
#include <vector>
#include <deque>

namespace slam {

class SLAMCore {
 public:
  explicit SLAMCore(const Config& config);
  ~SLAMCore();
  
  // Lifecycle
  bool initialize();
  bool shutdown();
  bool is_initialized() const { return initialized_; }
  
  // Main processing
  bool process_measurement(const SensorMeasurement& measurement, SLAMOutput& output);
  
  // Pose output
  Pose3D get_current_pose() const;
  std::vector<Pose3D> get_trajectory() const;
  
  // Map access
  const std::vector<GaussianPrimitive>& get_gaussians() const { return gaussians_; }
  size_t get_num_gaussians() const { return gaussians_.size(); }
  
  // V2X export
  bool export_v2x_map(const std::string& path) const;
  
  // Health check
  bool health_check() const;
  void reset();
  
  // State queries
  bool is_tracking_lost() const { return tracking_lost_; }
  bool is_gps_available() const { return gps_available_; }
  
 private:
  // Pipeline stages
  bool preprocess(const SensorMeasurement& input, PointCloudWithNormals& output);
  bool estimate_motion(const PointCloudWithNormals& cloud, Pose3D& pose);
  bool update_gaussians(const PointCloudWithNormals& cloud, const Pose3D& pose);
  bool check_loop_closure();
  bool optimize_backend();
  
  // IMU integration
  Pose3D predict_with_imu(const std::vector<IMUMeasurement>& imus);
  
  const Config& config_;
  bool initialized_{false};
  
  // Current state
  Pose3D current_pose_;
  Pose3D last_keyframe_pose_;
  std::deque<Pose3D> trajectory_;
  uint64_t frame_count_{0};
  
  // Gaussian map
  std::vector<GaussianPrimitive> gaussians_;
  int max_gaussians_;
  
  // Feature extraction cache
  PointCloudWithNormals last_cloud_;
  
  // Status flags
  bool tracking_lost_{false};
  bool gps_available_{true};
  
  // Keyframe management
  std::vector<uint64_t> keyframe_ids_;
  double keyframe_distance_threshold_;
  double keyframe_rotation_threshold_;
  
  // Loop closure
  std::vector<LoopClosureCandidate> loop_candidates_;
};

}  // namespace slam
