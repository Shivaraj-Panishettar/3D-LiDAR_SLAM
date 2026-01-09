// src/middleware/watchdog_monitor.hpp - Mission-critical uptime monitoring

#pragma once

#include "../core/include/types.hpp"
#include "../core/include/slam_core.hpp"
#include "../utils/logger.hpp"
#include "../utils/configuration.hpp"

#include <atomic>
#include <chrono>
#include <thread>
#include <functional>

namespace slam {

class WatchdogMonitor {
 public:
  WatchdogMonitor(const Config& config, SLAMCore& slam_core)
      : config_(config),
        slam_core_(slam_core),
        timeout_sec_(config.watchdog_timeout_sec()),
        enabled_(config.watchdog_enabled()) {}
  
  ~WatchdogMonitor() {
    stop();
  }
  
  void run() {
    if (!enabled_) {
      LOG_INFO("Watchdog disabled");
      return;
    }
    
    LOG_INFO("Watchdog started (timeout: ", timeout_sec_, "s)");
    running_ = true;
    last_heartbeat_ = std::chrono::steady_clock::now();
    
    while (running_) {
      std::this_thread::sleep_for(std::chrono::seconds(1));
      
      auto now = std::chrono::steady_clock::now();
      double elapsed = std::chrono::duration<double>(now - last_heartbeat_).count();
      
      if (elapsed > timeout_sec_) {
        LOG_WARN("Watchdog timeout! Last heartbeat: ", elapsed, "s ago");
        handle_timeout();
      }
      
      // Also check SLAM core health
      if (!slam_core_.health_check()) {
        LOG_WARN("SLAM core health check failed");
        consecutive_failures_++;
        
        if (consecutive_failures_ >= max_failures_) {
          LOG_ERROR("Too many consecutive failures, triggering recovery");
          handle_timeout();
          consecutive_failures_ = 0;
        }
      } else {
        consecutive_failures_ = 0;
      }
    }
    
    LOG_INFO("Watchdog stopped");
  }
  
  void stop() {
    running_ = false;
  }
  
  void heartbeat() {
    last_heartbeat_ = std::chrono::steady_clock::now();
  }
  
  void set_recovery_callback(std::function<void()> callback) {
    recovery_callback_ = callback;
  }
  
  bool is_healthy() const {
    auto now = std::chrono::steady_clock::now();
    double elapsed = std::chrono::duration<double>(now - last_heartbeat_).count();
    return elapsed < timeout_sec_;
  }
  
 private:
  void handle_timeout() {
    timeout_count_++;
    LOG_ERROR("Watchdog timeout #", timeout_count_);
    
    if (config_.get_bool("middleware.watchdog.auto_recovery", true)) {
      LOG_WARN("Attempting auto-recovery...");
      
      if (recovery_callback_) {
        recovery_callback_();
      } else {
        // Default: reset SLAM core
        slam_core_.reset();
      }
      
      last_heartbeat_ = std::chrono::steady_clock::now();
    }
  }
  
  const Config& config_;
  SLAMCore& slam_core_;
  
  int timeout_sec_;
  bool enabled_;
  std::atomic<bool> running_{false};
  std::chrono::steady_clock::time_point last_heartbeat_;
  
  uint32_t timeout_count_{0};
  uint32_t consecutive_failures_{0};
  static constexpr uint32_t max_failures_ = 5;
  
  std::function<void()> recovery_callback_;
};

}  // namespace slam
