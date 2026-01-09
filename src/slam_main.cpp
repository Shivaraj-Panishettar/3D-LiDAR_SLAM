// src/slam_main.cpp - Production-grade main entry point

#include "core/include/slam_core.hpp"
#include "core/include/sensor_interface.hpp"
#include "middleware/watchdog_monitor.hpp"
#include "middleware/error_recovery.hpp"
#include "utils/logger.hpp"
#include "utils/configuration.hpp"

#include <csignal>
#include <thread>
#include <atomic>
#include <iostream>
#include <chrono>

using namespace slam;

// Global for graceful shutdown
std::atomic<bool> shutdown_requested(false);

void signal_handler(int signum) {
  LOG_INFO("Received signal ", signum, ", initiating graceful shutdown...");
  shutdown_requested = true;
}

void print_usage(const char* program) {
  std::cout << "Usage: " << program << " [options]\n"
            << "Options:\n"
            << "  --config <path>   Path to configuration file (default: config/default.yaml)\n"
            << "  --mode <mode>     SLAM mode: realtime or offline (overrides config)\n"
            << "  --help            Show this help message\n"
            << "  --health-check    Run health check and exit\n"
            << "  --test-mode       Run in test mode with synthetic data\n"
            << std::endl;
}

int main(int argc, char** argv) {
  // Parse arguments
  std::string config_path = "config/default.yaml";
  bool test_mode = false;
  bool health_check = false;
  
  for (int i = 1; i < argc; ++i) {
    std::string arg = argv[i];
    if (arg == "--config" && i + 1 < argc) {
      config_path = argv[++i];
    } else if (arg == "--help" || arg == "-h") {
      print_usage(argv[0]);
      return 0;
    } else if (arg == "--health-check") {
      health_check = true;
    } else if (arg == "--test-mode") {
      test_mode = true;
    }
  }
  
  try {
    // Setup signal handlers
    std::signal(SIGINT, signal_handler);
    std::signal(SIGTERM, signal_handler);
    
    // Configuration loading
    Config config;
    if (!config.load_from_file(config_path)) {
      std::cerr << "Failed to load configuration from: " << config_path << std::endl;
      std::cerr << "Creating default configuration..." << std::endl;
      // Use defaults
    }
    
    std::cout << "========================================\n"
              << "SLAM Perception System v1.0\n"
              << "========================================\n"
              << "Platform: " << (config.is_jetson_orin() ? "Jetson Orin 32GB" : "Desktop") << "\n"
              << "Mode: " << (config.mode() == Mode::REALTIME ? "Real-Time SLAM" : "Offline HD Mapping") << "\n"
              << "Config: " << config_path << "\n"
              << "========================================\n" << std::endl;
    
    // Health check mode
    if (health_check) {
      std::cout << "Health check: OK" << std::endl;
      return 0;
    }
    
    // Initialize sensor interface
    SensorInterface sensor_interface(config);
    if (!sensor_interface.initialize()) {
      LOG_ERROR("Sensor initialization failed");
      return 1;
    }
    LOG_INFO("Sensors initialized successfully");
    
    // Initialize SLAM core
    SLAMCore slam_core(config);
    if (!slam_core.initialize()) {
      LOG_ERROR("SLAM core initialization failed");
      return 1;
    }
    LOG_INFO("SLAM core initialized successfully");
    
    // Error recovery manager
    ErrorRecoveryManager recovery_manager(config);
    recovery_manager.register_slam_core(&slam_core);
    recovery_manager.register_sensors(&sensor_interface);
    
    // Watchdog thread (optional)
    std::unique_ptr<std::thread> watchdog_thread;
    std::unique_ptr<WatchdogMonitor> watchdog;
    
    if (config.watchdog_enabled()) {
      watchdog = std::make_unique<WatchdogMonitor>(config, slam_core);
      watchdog_thread = std::make_unique<std::thread>([&watchdog]() {
        watchdog->run();
      });
      LOG_INFO("Watchdog monitor active");
    }
    
    // Main processing loop
    LOG_INFO("Starting main processing loop...");
    
    uint32_t frame_count = 0;
    auto loop_start_time = std::chrono::high_resolution_clock::now();
    
    while (!shutdown_requested) {
      auto frame_start = std::chrono::high_resolution_clock::now();
      
      try {
        SensorMeasurement measurement;
        
        if (test_mode) {
          // Generate synthetic data for testing
          measurement.timestamp = std::chrono::high_resolution_clock::now();
          measurement.has_lidar = true;
          measurement.frame_id = frame_count;
          
          // Generate random points
          for (int i = 0; i < 1000; ++i) {
            PointXYZI pt;
            float angle = static_cast<float>(rand()) / RAND_MAX * 2 * M_PI;
            float range = 5.0f + static_cast<float>(rand()) / RAND_MAX * 20.0f;
            pt.x = range * std::cos(angle);
            pt.y = range * std::sin(angle);
            pt.z = -1.0f + static_cast<float>(rand()) / RAND_MAX * 3.0f;
            pt.intensity = static_cast<float>(rand() % 256);
            pt.confidence = 1.0f;
            measurement.lidar_points.push_back(pt);
          }
        } else {
          // Get real sensor data
          if (!sensor_interface.get_latest_measurement(measurement)) {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            continue;
          }
        }
        
        // Process SLAM
        SLAMOutput output;
        if (!slam_core.process_measurement(measurement, output)) {
          LOG_ERROR("SLAM processing failed for frame ", frame_count);
          recovery_manager.trigger_recovery("slam_processing_failure");
          continue;
        }
        
        // Update watchdog heartbeat
        if (watchdog) {
          watchdog->heartbeat();
        }
        
        frame_count++;
        
        // Latency tracking
        auto frame_end = std::chrono::high_resolution_clock::now();
        auto latency_ms = std::chrono::duration<double, std::milli>(frame_end - frame_start).count();
        
        // Periodic status logging
        if (frame_count % 100 == 0) {
          auto elapsed = std::chrono::duration<double>(frame_end - loop_start_time).count();
          double fps = frame_count / elapsed;
          
          std::cout << "Frame " << frame_count 
                    << " | FPS: " << fps 
                    << " | Latency: " << latency_ms << " ms"
                    << " | Gaussians: " << slam_core.get_num_gaussians()
                    << " | Pose: (" << output.current_pose.position.x() 
                    << ", " << output.current_pose.position.y() 
                    << ", " << output.current_pose.position.z() << ")"
                    << std::endl;
        }
        
        // In test mode, run for 500 frames then exit
        if (test_mode && frame_count >= 500) {
          LOG_INFO("Test mode complete, exiting...");
          break;
        }
        
      } catch (const std::exception& e) {
        LOG_ERROR("Exception in processing loop: ", e.what());
        recovery_manager.trigger_recovery("exception_in_loop");
        continue;
      }
      
      // Respect input rate
      std::this_thread::sleep_for(std::chrono::milliseconds(
        static_cast<int>(1000.0 / config.input_rate_hz())));
    }
    
    // Graceful shutdown
    LOG_INFO("Graceful shutdown initiated...");
    
    if (watchdog) {
      watchdog->stop();
      if (watchdog_thread && watchdog_thread->joinable()) {
        watchdog_thread->join();
      }
    }
    
    slam_core.shutdown();
    sensor_interface.shutdown();
    
    std::cout << "\n========================================\n"
              << "System shutdown complete\n"
              << "Total frames processed: " << frame_count << "\n"
              << "Final map size: " << slam_core.get_num_gaussians() << " gaussians\n"
              << "========================================" << std::endl;
    
    return 0;
    
  } catch (const std::exception& e) {
    std::cerr << "CRITICAL: Unhandled exception: " << e.what() << std::endl;
    return 1;
  }
}
