// src/core/include/types.hpp - Common data structures for SLAM system

#pragma once

#include <Eigen/Dense>
#include <vector>
#include <chrono>
#include <string>
#include <memory>

namespace slam {

// ============================================================================
// ENUMERATIONS
// ============================================================================

enum class Mode {
  REALTIME,
  OFFLINE
};

enum class SensorType {
  LIDAR_VELODYNE,
  LIDAR_OUSTER,
  LIDAR_LIVOX,
  IMU_XSENS,
  IMU_VN300,
  IMU_GENERIC,
  GNSS_UBLOX,
  CAMERA_STEREO,
  CAMERA_MONO
};

enum class RecoveryAction {
  NONE,
  REINITIALIZE_SENSORS,
  REINITIALIZE_SLAM,
  FULL_RESTART,
  EMERGENCY_STOP
};

// ============================================================================
// TIME UTILITIES
// ============================================================================

using Timestamp = std::chrono::time_point<std::chrono::high_resolution_clock>;
using Duration = std::chrono::duration<double>;

inline double to_seconds(const Duration& d) {
  return d.count();
}

inline double timestamp_to_seconds(const Timestamp& t) {
  return std::chrono::duration<double>(t.time_since_epoch()).count();
}

// ============================================================================
// GEOMETRIC TYPES
// ============================================================================

using Vector3f = Eigen::Vector3f;
using Vector3d = Eigen::Vector3d;
using Matrix3f = Eigen::Matrix3f;
using Matrix3d = Eigen::Matrix3d;
using Matrix4f = Eigen::Matrix4f;
using Matrix4d = Eigen::Matrix4d;
using Quaternionf = Eigen::Quaternionf;
using Quaterniond = Eigen::Quaterniond;

// SE(3) Pose representation
struct Pose3D {
  Vector3d position{0, 0, 0};
  Quaterniond orientation{1, 0, 0, 0};  // w, x, y, z
  Timestamp timestamp;
  double confidence{1.0};
  
  Matrix4d to_matrix() const {
    Matrix4d T = Matrix4d::Identity();
    T.block<3, 3>(0, 0) = orientation.toRotationMatrix();
    T.block<3, 1>(0, 3) = position;
    return T;
  }
  
  static Pose3D from_matrix(const Matrix4d& T) {
    Pose3D pose;
    pose.position = T.block<3, 1>(0, 3);
    pose.orientation = Quaterniond(T.block<3, 3>(0, 0));
    return pose;
  }
  
  Pose3D inverse() const {
    Pose3D inv;
    inv.orientation = orientation.inverse();
    inv.position = -(inv.orientation * position);
    inv.timestamp = timestamp;
    inv.confidence = confidence;
    return inv;
  }
  
  Pose3D operator*(const Pose3D& other) const {
    Pose3D result;
    result.orientation = orientation * other.orientation;
    result.position = orientation * other.position + position;
    result.timestamp = other.timestamp;
    result.confidence = confidence * other.confidence;
    return result;
  }
};

// ============================================================================
// POINT CLOUD TYPES
// ============================================================================

struct PointXYZI {
  float x{0}, y{0}, z{0};
  float intensity{0};
  float confidence{1.0f};  // Novel: confidence score per point
  
  Vector3f position() const { return Vector3f(x, y, z); }
  void set_position(const Vector3f& p) { x = p.x(); y = p.y(); z = p.z(); }
};

struct PointXYZINormal {
  float x{0}, y{0}, z{0};
  float intensity{0};
  float nx{0}, ny{0}, nz{1};  // Normal vector
  float confidence{1.0f};
  
  Vector3f position() const { return Vector3f(x, y, z); }
  Vector3f normal() const { return Vector3f(nx, ny, nz); }
};

using PointCloud = std::vector<PointXYZI>;
using PointCloudWithNormals = std::vector<PointXYZINormal>;

// ============================================================================
// IMU DATA
// ============================================================================

struct IMUMeasurement {
  Timestamp timestamp;
  Vector3d linear_acceleration{0, 0, 0};  // m/s^2
  Vector3d angular_velocity{0, 0, 0};      // rad/s
  Vector3d magnetic_field{0, 0, 0};        // Optional magnetometer
  double temperature{25.0};                 // Celsius
  bool valid{true};
};

// ============================================================================
// GNSS DATA
// ============================================================================

struct GNSSMeasurement {
  Timestamp timestamp;
  double latitude{0};   // degrees
  double longitude{0};  // degrees
  double altitude{0};   // meters (WGS84)
  double horizontal_accuracy{100};  // meters
  double vertical_accuracy{100};    // meters
  int num_satellites{0};
  bool rtk_fixed{false};
  bool valid{false};
};

// ============================================================================
// SENSOR MEASUREMENT (UNIFIED)
// ============================================================================

struct SensorMeasurement {
  Timestamp timestamp;
  
  // LiDAR data
  PointCloud lidar_points;
  bool has_lidar{false};
  
  // IMU data (multiple measurements between LiDAR frames)
  std::vector<IMUMeasurement> imu_measurements;
  bool has_imu{false};
  
  // GNSS data
  GNSSMeasurement gnss;
  bool has_gnss{false};
  
  // Frame ID for tracking
  uint64_t frame_id{0};
};

// ============================================================================
// SLAM OUTPUT
// ============================================================================

struct SLAMOutput {
  Pose3D current_pose;
  Pose3D odom_increment;  // Delta from previous frame
  
  // Covariance (6x6: x, y, z, roll, pitch, yaw)
  Eigen::Matrix<double, 6, 6> pose_covariance;
  
  // Processing statistics
  double processing_time_ms{0};
  uint32_t num_features_extracted{0};
  uint32_t num_gaussians_active{0};
  double registration_fitness{0};
  
  // Loop closure info
  bool loop_closure_detected{false};
  uint64_t loop_closure_frame_id{0};
  
  // Health metrics
  double confidence{1.0};
  bool gps_available{true};
  bool imu_healthy{true};
  
  uint64_t frame_id{0};
};

// ============================================================================
// GAUSSIAN PRIMITIVE
// ============================================================================

struct GaussianPrimitive {
  Vector3f position;
  Vector3f scale;        // Anisotropic scale (3 axes)
  Quaternionf rotation;  // Orientation
  float opacity{1.0f};
  float confidence{1.0f};
  
  // SH coefficients for appearance (simplified to RGB for LiDAR)
  Vector3f color{0.5f, 0.5f, 0.5f};
  
  // Covariance matrix (derived from scale and rotation)
  Matrix3f covariance() const {
    Matrix3f S = Matrix3f::Zero();
    S(0, 0) = scale.x() * scale.x();
    S(1, 1) = scale.y() * scale.y();
    S(2, 2) = scale.z() * scale.z();
    Matrix3f R = rotation.toRotationMatrix();
    return R * S * R.transpose();
  }
};

// ============================================================================
// MAP TILE
// ============================================================================

struct MapTile {
  int32_t tile_x{0};
  int32_t tile_y{0};
  int32_t tile_z{0};
  
  std::vector<GaussianPrimitive> gaussians;
  
  Timestamp last_updated;
  bool is_active{false};
  bool needs_optimization{false};
  
  std::string id() const {
    return std::to_string(tile_x) + "_" + 
           std::to_string(tile_y) + "_" + 
           std::to_string(tile_z);
  }
};

// ============================================================================
// LOOP CLOSURE CANDIDATE
// ============================================================================

struct LoopClosureCandidate {
  uint64_t query_frame_id;
  uint64_t match_frame_id;
  double similarity_score;
  Pose3D relative_pose;
  bool validated{false};
  double icp_fitness{0};
};

}  // namespace slam
