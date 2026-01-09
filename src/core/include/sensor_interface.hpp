// src/core/include/sensor_interface.hpp - Unified sensor interface

#pragma once

#include "types.hpp"
#include "../../utils/logger.hpp"
#include "../../utils/configuration.hpp"
#include "../../middleware/message_buffer.hpp"

#include <thread>
#include <atomic>
#include <functional>

namespace slam {

class SensorInterface {
 public:
  explicit SensorInterface(const Config& config);
  ~SensorInterface();
  
  // Lifecycle
  bool initialize();
  bool shutdown();
  bool is_initialized() const { return initialized_; }
  
  // Data retrieval (zero-copy from ring buffer)
  bool get_latest_measurement(SensorMeasurement& measurement);
  bool get_measurement_at_time(const Timestamp& t, SensorMeasurement& measurement);
  
  // Status
  bool is_lidar_connected() const { return lidar_connected_; }
  bool is_imu_connected() const { return imu_connected_; }
  bool is_gnss_connected() const { return gnss_connected_; }
  
  // Callbacks for external data injection (simulation / ROS)
  void inject_lidar_data(const PointCloud& cloud, const Timestamp& t);
  void inject_imu_data(const IMUMeasurement& imu);
  void inject_gnss_data(const GNSSMeasurement& gnss);
  
  // Calibration
  bool validate_calibration(const std::string& calib_path);
  
 private:
  void lidar_thread_func();
  void imu_thread_func();
  void gnss_thread_func();
  void sync_thread_func();
  
  SensorMeasurement interpolate_imu(const Timestamp& lidar_time);
  
  const Config& config_;
  bool initialized_{false};
  
  // Ring buffers for each sensor
  std::unique_ptr<RingBuffer<PointCloud>> lidar_buffer_;
  std::unique_ptr<RingBuffer<IMUMeasurement>> imu_buffer_;
  std::unique_ptr<RingBuffer<GNSSMeasurement>> gnss_buffer_;
  std::unique_ptr<RingBuffer<SensorMeasurement>> sync_buffer_;
  
  // Sensor threads
  std::unique_ptr<std::thread> lidar_thread_;
  std::unique_ptr<std::thread> imu_thread_;
  std::unique_ptr<std::thread> gnss_thread_;
  std::unique_ptr<std::thread> sync_thread_;
  
  std::atomic<bool> running_{false};
  std::atomic<bool> lidar_connected_{false};
  std::atomic<bool> imu_connected_{false};
  std::atomic<bool> gnss_connected_{false};
  
  uint64_t frame_counter_{0};
  
  // Timing
  Timestamp last_lidar_time_;
  std::vector<IMUMeasurement> imu_cache_;
  std::mutex imu_cache_mutex_;
};

}  // namespace slam
