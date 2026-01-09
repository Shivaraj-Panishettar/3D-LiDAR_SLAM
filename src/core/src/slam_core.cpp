// src/core/src/slam_core.cpp - Main SLAM engine implementation

#include "../include/slam_core.hpp"
#include <chrono>
#include <cmath>
#include <fstream>

namespace slam {

SLAMCore::SLAMCore(const Config& config)
    : config_(config),
      max_gaussians_(config.max_gaussians()),
      keyframe_distance_threshold_(config.get_double("slam.keyframe_distance_m", 2.0)),
      keyframe_rotation_threshold_(config.get_double("slam.keyframe_rotation_rad", 0.2)) {
  
  gaussians_.reserve(max_gaussians_);
}

SLAMCore::~SLAMCore() {
  shutdown();
}

bool SLAMCore::initialize() {
  LOG_INFO("Initializing SLAM core...");
  
  // Initialize pose
  current_pose_ = Pose3D();
  current_pose_.timestamp = std::chrono::high_resolution_clock::now();
  last_keyframe_pose_ = current_pose_;
  
  trajectory_.clear();
  trajectory_.push_back(current_pose_);
  
  gaussians_.clear();
  frame_count_ = 0;
  tracking_lost_ = false;
  
  initialized_ = true;
  LOG_INFO("SLAM core initialized. Mode: ", 
           (config_.mode() == Mode::REALTIME ? "REALTIME" : "OFFLINE"));
  return true;
}

bool SLAMCore::shutdown() {
  if (!initialized_) return true;
  
  LOG_INFO("Shutting down SLAM core...");
  LOG_INFO("Final trajectory length: ", trajectory_.size(), " poses");
  LOG_INFO("Final map size: ", gaussians_.size(), " gaussians");
  
  initialized_ = false;
  return true;
}

bool SLAMCore::process_measurement(const SensorMeasurement& measurement, SLAMOutput& output) {
  if (!initialized_) {
    LOG_ERROR("SLAM core not initialized");
    return false;
  }
  
  auto start_time = std::chrono::high_resolution_clock::now();
  
  // Step 1: Preprocess point cloud
  PointCloudWithNormals processed_cloud;
  if (!preprocess(measurement, processed_cloud)) {
    LOG_WARN("Preprocessing failed for frame ", measurement.frame_id);
    return false;
  }
  
  // Step 2: IMU prediction (if available)
  Pose3D predicted_pose = current_pose_;
  if (measurement.has_imu && !measurement.imu_measurements.empty()) {
    predicted_pose = predict_with_imu(measurement.imu_measurements);
  }
  
  // Step 3: Estimate motion via scan matching
  Pose3D estimated_pose;
  if (!estimate_motion(processed_cloud, estimated_pose)) {
    LOG_WARN("Motion estimation failed, using IMU prediction");
    estimated_pose = predicted_pose;
    tracking_lost_ = true;
  } else {
    tracking_lost_ = false;
  }
  
  // Step 4: Update current pose
  Pose3D odom_increment = current_pose_.inverse() * estimated_pose;
  current_pose_ = estimated_pose;
  current_pose_.timestamp = measurement.timestamp;
  trajectory_.push_back(current_pose_);
  
  // Step 5: Update Gaussian map
  if (!update_gaussians(processed_cloud, current_pose_)) {
    LOG_WARN("Gaussian update failed for frame ", measurement.frame_id);
  }
  
  // Step 6: Check for loop closure (periodically)
  if (frame_count_ % 50 == 0) {
    check_loop_closure();
  }
  
  // Step 7: Backend optimization (for offline mode or after loop closure)
  if (config_.mode() == Mode::OFFLINE && frame_count_ % 100 == 0) {
    optimize_backend();
  }
  
  // Build output
  auto end_time = std::chrono::high_resolution_clock::now();
  double processing_ms = std::chrono::duration<double, std::milli>(end_time - start_time).count();
  
  output.current_pose = current_pose_;
  output.odom_increment = odom_increment;
  output.processing_time_ms = processing_ms;
  output.num_features_extracted = processed_cloud.size();
  output.num_gaussians_active = gaussians_.size();
  output.registration_fitness = 0.95;  // Placeholder
  output.loop_closure_detected = false;
  output.confidence = tracking_lost_ ? 0.5 : 1.0;
  output.gps_available = gps_available_;
  output.imu_healthy = measurement.has_imu;
  output.frame_id = frame_count_;
  
  frame_count_++;
  last_cloud_ = processed_cloud;
  
  return true;
}

Pose3D SLAMCore::get_current_pose() const {
  return current_pose_;
}

std::vector<Pose3D> SLAMCore::get_trajectory() const {
  return std::vector<Pose3D>(trajectory_.begin(), trajectory_.end());
}

bool SLAMCore::export_v2x_map(const std::string& path) const {
  LOG_INFO("Exporting V2X map to: ", path);
  
  std::ofstream file(path);
  if (!file.is_open()) {
    LOG_ERROR("Failed to open file for V2X export: ", path);
    return false;
  }
  
  // GeoJSON format
  file << "{\n";
  file << "  \"type\": \"FeatureCollection\",\n";
  file << "  \"features\": [\n";
  
  for (size_t i = 0; i < gaussians_.size(); ++i) {
    const auto& g = gaussians_[i];
    file << "    {\n";
    file << "      \"type\": \"Feature\",\n";
    file << "      \"geometry\": {\n";
    file << "        \"type\": \"Point\",\n";
    file << "        \"coordinates\": [" << g.position.x() << ", " 
         << g.position.y() << ", " << g.position.z() << "]\n";
    file << "      },\n";
    file << "      \"properties\": {\n";
    file << "        \"confidence\": " << g.confidence << ",\n";
    file << "        \"opacity\": " << g.opacity << "\n";
    file << "      }\n";
    file << "    }";
    if (i < gaussians_.size() - 1) file << ",";
    file << "\n";
  }
  
  file << "  ]\n";
  file << "}\n";
  file.close();
  
  LOG_INFO("V2X export complete: ", gaussians_.size(), " features");
  return true;
}

bool SLAMCore::health_check() const {
  return initialized_ && !tracking_lost_;
}

void SLAMCore::reset() {
  LOG_WARN("Resetting SLAM core...");
  shutdown();
  initialize();
}

bool SLAMCore::preprocess(const SensorMeasurement& input, PointCloudWithNormals& output) {
  if (!input.has_lidar || input.lidar_points.empty()) {
    return false;
  }
  
  // Voxel downsampling
  double voxel_size = config_.voxel_size();
  
  // Simple voxel grid (production would use PCL or custom CUDA)
  std::map<std::tuple<int, int, int>, std::vector<const PointXYZI*>> voxel_map;
  
  for (const auto& pt : input.lidar_points) {
    int vx = static_cast<int>(std::floor(pt.x / voxel_size));
    int vy = static_cast<int>(std::floor(pt.y / voxel_size));
    int vz = static_cast<int>(std::floor(pt.z / voxel_size));
    voxel_map[{vx, vy, vz}].push_back(&pt);
  }
  
  output.clear();
  output.reserve(voxel_map.size());
  
  for (const auto& [voxel, points] : voxel_map) {
    // Average point in voxel
    float x = 0, y = 0, z = 0, intensity = 0, confidence = 0;
    for (const auto* pt : points) {
      x += pt->x;
      y += pt->y;
      z += pt->z;
      intensity += pt->intensity;
      confidence += pt->confidence;
    }
    float n = static_cast<float>(points.size());
    
    PointXYZINormal out_pt;
    out_pt.x = x / n;
    out_pt.y = y / n;
    out_pt.z = z / n;
    out_pt.intensity = intensity / n;
    out_pt.confidence = confidence / n;
    
    // Normal estimation would go here (PCA on neighbors)
    out_pt.nx = 0;
    out_pt.ny = 0;
    out_pt.nz = 1;
    
    output.push_back(out_pt);
  }
  
  return !output.empty();
}

bool SLAMCore::estimate_motion(const PointCloudWithNormals& cloud, Pose3D& pose) {
  if (last_cloud_.empty()) {
    // First frame - use identity
    pose = current_pose_;
    return true;
  }
  
  // Simple ICP placeholder (production would use GICP/NDT)
  // For now, assume small constant motion
  pose = current_pose_;
  pose.position.x() += 0.1;  // Placeholder forward motion
  
  // In real implementation:
  // 1. Build KD-tree for source/target
  // 2. Find correspondences
  // 3. Solve point-to-plane ICP
  // 4. Validate with fitness score
  
  return true;
}

bool SLAMCore::update_gaussians(const PointCloudWithNormals& cloud, const Pose3D& pose) {
  // Transform points to global frame and add Gaussians
  for (const auto& pt : cloud) {
    if (gaussians_.size() >= static_cast<size_t>(max_gaussians_)) {
      // Prune low-confidence Gaussians
      auto it = std::remove_if(gaussians_.begin(), gaussians_.end(),
          [](const GaussianPrimitive& g) { return g.opacity < 0.01f; });
      gaussians_.erase(it, gaussians_.end());
      
      if (gaussians_.size() >= static_cast<size_t>(max_gaussians_)) {
        break;  // Still full, skip new points
      }
    }
    
    // Transform point to global frame
    Vector3d pt_local(pt.x, pt.y, pt.z);
    Vector3d pt_global = pose.orientation * pt_local + pose.position;
    
    GaussianPrimitive g;
    g.position = pt_global.cast<float>();
    g.scale = Vector3f(0.1f, 0.1f, 0.1f);  // Initial isotropic scale
    g.rotation = Quaternionf::Identity();
    g.opacity = 1.0f;
    g.confidence = pt.confidence;
    g.color = Vector3f(pt.intensity / 255.0f, pt.intensity / 255.0f, pt.intensity / 255.0f);
    
    gaussians_.push_back(g);
  }
  
  return true;
}

bool SLAMCore::check_loop_closure() {
  // Placeholder for loop closure detection
  // Would use DBoW2 or similar for place recognition
  return false;
}

bool SLAMCore::optimize_backend() {
  // Placeholder for pose graph optimization
  // Would use g2o or Ceres for factor graph optimization
  LOG_DEBUG("Backend optimization (", trajectory_.size(), " poses, ", 
            gaussians_.size(), " gaussians)");
  return true;
}

Pose3D SLAMCore::predict_with_imu(const std::vector<IMUMeasurement>& imus) {
  Pose3D predicted = current_pose_;
  
  if (imus.empty()) return predicted;
  
  // Simple IMU integration (preintegration would be used in production)
  Vector3d velocity(0, 0, 0);
  
  for (size_t i = 1; i < imus.size(); ++i) {
    double dt = std::chrono::duration<double>(
        imus[i].timestamp - imus[i-1].timestamp).count();
    
    if (dt <= 0 || dt > 0.1) continue;
    
    // Integrate acceleration
    Vector3d accel_world = predicted.orientation * imus[i].linear_acceleration;
    accel_world.z() -= 9.81;  // Remove gravity
    
    velocity += accel_world * dt;
    predicted.position += velocity * dt;
    
    // Integrate angular velocity
    Vector3d omega = imus[i].angular_velocity;
    Quaterniond dq(1, omega.x() * dt / 2, omega.y() * dt / 2, omega.z() * dt / 2);
    predicted.orientation = (predicted.orientation * dq).normalized();
  }
  
  return predicted;
}

}  // namespace slam
