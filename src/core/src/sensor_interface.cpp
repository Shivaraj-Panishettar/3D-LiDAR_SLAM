// src/core/src/sensor_interface.cpp - Unified sensor interface implementation

#include "../include/sensor_interface.hpp"
#include <chrono>
#include <algorithm>

namespace slam {

SensorInterface::SensorInterface(const Config& config)
    : config_(config) {}

SensorInterface::~SensorInterface() {
  shutdown();
}

bool SensorInterface::initialize() {
  LOG_INFO("Initializing sensor interface...");
  
  // Create ring buffers
  size_t buffer_size = config_.get_int("middleware.ring_buffer.size_frames", 1000);
  lidar_buffer_ = std::make_unique<RingBuffer<PointCloud>>(buffer_size);
  imu_buffer_ = std::make_unique<RingBuffer<IMUMeasurement>>(buffer_size * 20);  // 200Hz IMU
  gnss_buffer_ = std::make_unique<RingBuffer<GNSSMeasurement>>(buffer_size);
  sync_buffer_ = std::make_unique<RingBuffer<SensorMeasurement>>(buffer_size);
  
  running_ = true;
  
  // Start synchronization thread
  sync_thread_ = std::make_unique<std::thread>([this]() {
    sync_thread_func();
  });
  
  // In simulation/test mode, we don't start hardware threads
  std::string lidar_type = config_.get_string("sensor.lidar.type", "velodyne");
  LOG_INFO("Configured LiDAR type: ", lidar_type);
  
  // Mark as connected for simulation mode
  lidar_connected_ = true;
  imu_connected_ = true;
  gnss_connected_ = false;  // Optional
  
  initialized_ = true;
  LOG_INFO("Sensor interface initialized successfully");
  return true;
}

bool SensorInterface::shutdown() {
  if (!initialized_) return true;
  
  LOG_INFO("Shutting down sensor interface...");
  running_ = false;
  
  if (sync_thread_ && sync_thread_->joinable()) {
    sync_thread_->join();
  }
  if (lidar_thread_ && lidar_thread_->joinable()) {
    lidar_thread_->join();
  }
  if (imu_thread_ && imu_thread_->joinable()) {
    imu_thread_->join();
  }
  if (gnss_thread_ && gnss_thread_->joinable()) {
    gnss_thread_->join();
  }
  
  initialized_ = false;
  LOG_INFO("Sensor interface shut down");
  return true;
}

bool SensorInterface::get_latest_measurement(SensorMeasurement& measurement) {
  if (!initialized_) {
    LOG_ERROR("Sensor interface not initialized");
    return false;
  }
  
  return sync_buffer_->read(measurement, 100);  // 100ms timeout
}

bool SensorInterface::get_measurement_at_time(const Timestamp& t, SensorMeasurement& measurement) {
  // For now, just return latest
  // TODO: Implement time-based lookup
  return get_latest_measurement(measurement);
}

void SensorInterface::inject_lidar_data(const PointCloud& cloud, const Timestamp& t) {
  if (!initialized_) return;
  
  lidar_buffer_->write(cloud);
  last_lidar_time_ = t;
  
  // Create synchronized measurement
  SensorMeasurement meas;
  meas.timestamp = t;
  meas.lidar_points = cloud;
  meas.has_lidar = true;
  meas.frame_id = frame_counter_++;
  
  // Gather IMU measurements since last LiDAR frame
  {
    std::lock_guard<std::mutex> lock(imu_cache_mutex_);
    meas.imu_measurements = std::move(imu_cache_);
    imu_cache_.clear();
    meas.has_imu = !meas.imu_measurements.empty();
  }
  
  sync_buffer_->write(meas);
}

void SensorInterface::inject_imu_data(const IMUMeasurement& imu) {
  if (!initialized_) return;
  
  imu_buffer_->write(imu);
  
  std::lock_guard<std::mutex> lock(imu_cache_mutex_);
  imu_cache_.push_back(imu);
}

void SensorInterface::inject_gnss_data(const GNSSMeasurement& gnss) {
  if (!initialized_) return;
  
  gnss_buffer_->write(gnss);
  gnss_connected_ = gnss.valid;
}

bool SensorInterface::validate_calibration(const std::string& calib_path) {
  // TODO: Load and validate calibration file
  LOG_INFO("Validating calibration: ", calib_path);
  return true;
}

void SensorInterface::sync_thread_func() {
  LOG_DEBUG("Sync thread started");
  
  while (running_) {
    // In hardware mode, this would synchronize multi-sensor data
    // For now, just sleep to prevent busy-wait
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  
  LOG_DEBUG("Sync thread stopped");
}

void SensorInterface::lidar_thread_func() {
  // Hardware driver would go here
}

void SensorInterface::imu_thread_func() {
  // Hardware driver would go here
}

void SensorInterface::gnss_thread_func() {
  // Hardware driver would go here
}

SensorMeasurement SensorInterface::interpolate_imu(const Timestamp& lidar_time) {
  // Interpolate IMU data to match LiDAR timestamp
  SensorMeasurement result;
  result.timestamp = lidar_time;
  return result;
}

}  // namespace slam
