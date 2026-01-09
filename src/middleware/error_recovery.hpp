// src/middleware/error_recovery.hpp - Auto-recovery mechanisms

#pragma once

#include "../core/include/types.hpp"
#include "../core/include/slam_core.hpp"
#include "../core/include/sensor_interface.hpp"
#include "../utils/logger.hpp"
#include "../utils/configuration.hpp"

#include <string>
#include <vector>
#include <chrono>
#include <map>

namespace slam {

class ErrorRecoveryManager {
 public:
  explicit ErrorRecoveryManager(const Config& config)
      : config_(config) {}
  
  void register_slam_core(SLAMCore* core) {
    slam_core_ = core;
  }
  
  void register_sensors(SensorInterface* sensors) {
    sensor_interface_ = sensors;
  }
  
  void trigger_recovery(const std::string& reason) {
    LOG_WARN("Recovery triggered: ", reason);
    
    recovery_count_++;
    last_recovery_time_ = std::chrono::steady_clock::now();
    recovery_reasons_[reason]++;
    
    RecoveryAction action = determine_action(reason);
    execute_action(action);
  }
  
  uint32_t get_recovery_count() const { return recovery_count_; }
  
  void print_statistics() const {
    LOG_INFO("Recovery statistics:");
    LOG_INFO("  Total recoveries: ", recovery_count_);
    for (const auto& [reason, count] : recovery_reasons_) {
      LOG_INFO("  - ", reason, ": ", count);
    }
  }
  
 private:
  RecoveryAction determine_action(const std::string& reason) {
    // Check recovery frequency
    auto now = std::chrono::steady_clock::now();
    double time_since_last = std::chrono::duration<double>(
        now - last_recovery_time_).count();
    
    if (time_since_last < 5.0 && recovery_count_ > 3) {
      // Too many recoveries too fast - escalate
      LOG_WARN("Frequent recoveries detected, escalating action");
      return RecoveryAction::FULL_RESTART;
    }
    
    // Determine action based on reason
    if (reason.find("sensor") != std::string::npos ||
        reason.find("lidar") != std::string::npos ||
        reason.find("imu") != std::string::npos) {
      return RecoveryAction::REINITIALIZE_SENSORS;
    }
    
    if (reason.find("slam") != std::string::npos ||
        reason.find("tracking") != std::string::npos) {
      return RecoveryAction::REINITIALIZE_SLAM;
    }
    
    if (reason.find("exception") != std::string::npos) {
      return RecoveryAction::FULL_RESTART;
    }
    
    return RecoveryAction::REINITIALIZE_SLAM;
  }
  
  void execute_action(RecoveryAction action) {
    switch (action) {
      case RecoveryAction::NONE:
        LOG_DEBUG("No recovery action needed");
        break;
        
      case RecoveryAction::REINITIALIZE_SENSORS:
        LOG_WARN("Reinitializing sensors...");
        if (sensor_interface_) {
          sensor_interface_->shutdown();
          std::this_thread::sleep_for(std::chrono::milliseconds(500));
          sensor_interface_->initialize();
        }
        break;
        
      case RecoveryAction::REINITIALIZE_SLAM:
        LOG_WARN("Reinitializing SLAM core...");
        if (slam_core_) {
          slam_core_->reset();
        }
        break;
        
      case RecoveryAction::FULL_RESTART:
        LOG_ERROR("Full restart required!");
        if (sensor_interface_) {
          sensor_interface_->shutdown();
        }
        if (slam_core_) {
          slam_core_->shutdown();
        }
        std::this_thread::sleep_for(std::chrono::seconds(1));
        if (sensor_interface_) {
          sensor_interface_->initialize();
        }
        if (slam_core_) {
          slam_core_->initialize();
        }
        break;
        
      case RecoveryAction::EMERGENCY_STOP:
        LOG_CRITICAL("EMERGENCY STOP!");
        // In real system, this would trigger vehicle emergency stop
        break;
    }
  }
  
  const Config& config_;
  SLAMCore* slam_core_{nullptr};
  SensorInterface* sensor_interface_{nullptr};
  
  uint32_t recovery_count_{0};
  std::chrono::steady_clock::time_point last_recovery_time_;
  std::map<std::string, uint32_t> recovery_reasons_;
};

}  // namespace slam
