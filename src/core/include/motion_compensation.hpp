// src/core/include/motion_compensation.hpp - IMU-based motion compensation

#pragma once

#include "types.hpp"
#include <vector>
#include <deque>

namespace slam {

class MotionCompensator {
 public:
  struct MCConfig {
    bool enabled{true};
    double imu_rate_hz{200.0};
    double lidar_rate_hz{10.0};
    double gravity_magnitude{9.81};
    Vector3d gravity_direction{0, 0, -1};
  };
  
  explicit MotionCompensator(const MCConfig& config) : config_(config) {}
  
  // Compensate point cloud for motion during scan
  void deskew_pointcloud(PointCloud& cloud,
                         const std::vector<IMUMeasurement>& imus,
                         const Pose3D& start_pose,
                         const Pose3D& end_pose) {
    if (!config_.enabled || imus.empty() || cloud.empty()) return;
    
    // Compute scan duration
    double scan_duration = 1.0 / config_.lidar_rate_hz;
    
    // For each point, interpolate pose and transform to start frame
    for (size_t i = 0; i < cloud.size(); ++i) {
      // Assume points are ordered by acquisition time
      double t = static_cast<double>(i) / cloud.size();  // [0, 1]
      
      // Interpolate pose
      Pose3D interp_pose = interpolate_pose(start_pose, end_pose, t);
      
      // Transform point to start frame
      Vector3d pt_local(cloud[i].x, cloud[i].y, cloud[i].z);
      Vector3d pt_start = start_pose.inverse().orientation * 
                          (interp_pose.orientation * pt_local + 
                           interp_pose.position - start_pose.position);
      
      cloud[i].x = static_cast<float>(pt_start.x());
      cloud[i].y = static_cast<float>(pt_start.y());
      cloud[i].z = static_cast<float>(pt_start.z());
    }
  }
  
  // Preintegrate IMU measurements between LiDAR frames
  Pose3D preintegrate(const std::vector<IMUMeasurement>& imus,
                      const Pose3D& initial_pose) {
    Pose3D result = initial_pose;
    Vector3d velocity(0, 0, 0);
    
    for (size_t i = 1; i < imus.size(); ++i) {
      double dt = std::chrono::duration<double>(
          imus[i].timestamp - imus[i-1].timestamp).count();
      
      if (dt <= 0 || dt > 0.1) continue;
      
      // Remove gravity from accelerometer
      Vector3d accel_world = result.orientation * imus[i].linear_acceleration;
      accel_world += config_.gravity_direction * config_.gravity_magnitude;
      
      // Integrate velocity
      velocity += accel_world * dt;
      
      // Integrate position
      result.position += velocity * dt + 0.5 * accel_world * dt * dt;
      
      // Integrate orientation
      Vector3d omega = imus[i].angular_velocity;
      double angle = omega.norm() * dt;
      if (angle > 1e-6) {
        Vector3d axis = omega.normalized();
        Quaterniond dq(Eigen::AngleAxisd(angle, axis));
        result.orientation = (result.orientation * dq).normalized();
      }
    }
    
    return result;
  }
  
  // Compute relative transform from IMU data
  Pose3D compute_relative_motion(const std::vector<IMUMeasurement>& imus) {
    Pose3D identity;
    return preintegrate(imus, identity);
  }
  
 private:
  Pose3D interpolate_pose(const Pose3D& p1, const Pose3D& p2, double t) {
    Pose3D result;
    result.position = p1.position * (1 - t) + p2.position * t;
    result.orientation = p1.orientation.slerp(t, p2.orientation);
    return result;
  }
  
  MCConfig config_;
};

}  // namespace slam
