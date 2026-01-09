// tests/unit_tests/test_slam_core.cpp - SLAM core unit tests
// Standalone tests - no external test framework required

#include <iostream>
#include <cassert>
#include <cmath>
#include <random>
#include <fstream>
#include <chrono>

// Include SLAM components
#include "core/include/types.hpp"
#include "core/include/slam_core.hpp"
#include "core/include/sensor_interface.hpp"
#include "core/include/preprocessing.hpp"
#include "core/include/gaussian_map.hpp"
#include "middleware/message_buffer.hpp"
#include "utils/logger.hpp"
#include "utils/configuration.hpp"

using namespace slam;

// Test counter
static int tests_passed = 0;
static int tests_failed = 0;

#define TEST(name) void test_##name()
#define RUN_TEST(name) run_test(#name, test_##name)

void run_test(const char* name, void (*test_func)()) {
  std::cout << "  Testing " << name << "... " << std::flush;
  try {
    test_func();
    tests_passed++;
    std::cout << "\033[32mPASSED\033[0m" << std::endl;
  } catch (const std::exception& e) {
    tests_failed++;
    std::cout << "\033[31mFAILED\033[0m (" << e.what() << ")" << std::endl;
  } catch (...) {
    tests_failed++;
    std::cout << "\033[31mFAILED\033[0m (unknown exception)" << std::endl;
  }
}

// Helper: generate synthetic LiDAR scan
PointCloud generate_synthetic_scan(int num_points, double range = 10.0) {
  PointCloud cloud;
  cloud.reserve(num_points);
  
  for (int i = 0; i < num_points; ++i) {
    float angle = static_cast<float>(rand()) / RAND_MAX * 2 * M_PI;
    float r = 1.0f + static_cast<float>(rand()) / RAND_MAX * static_cast<float>(range - 1);
    
    PointXYZI pt;
    pt.x = r * std::cos(angle);
    pt.y = r * std::sin(angle);
    pt.z = -1.0f + static_cast<float>(rand()) / RAND_MAX * 3.0f;
    pt.intensity = static_cast<float>(rand() % 256);
    pt.confidence = 1.0f;
    cloud.push_back(pt);
  }
  
  return cloud;
}

// Helper: create temp config file
std::string create_temp_config() {
  std::string path = "/tmp/slam_test_config.yaml";
  std::ofstream f(path);
  f << "slam:\n";
  f << "  mode: realtime\n";
  f << "  input_rate_hz: 10\n";
  f << "preprocessing:\n";
  f << "  voxel_size_realtime_m: 0.5\n";
  f << "  outlier_removal:\n";
  f << "    enabled: false\n";
  f << "gaussian_map:\n";
  f << "  max_gaussians_realtime: 50000\n";
  f << "middleware:\n";
  f << "  ring_buffer:\n";
  f << "    size_frames: 100\n";
  f << "  watchdog:\n";
  f << "    enabled: false\n";
  f << "hardware:\n";
  f << "  platform: desktop\n";
  f.close();
  return path;
}

// ============================================================================
// TESTS
// ============================================================================

TEST(pose3d_operations) {
  Pose3D pose1;
  pose1.position = Vector3d(1, 2, 3);
  pose1.orientation = Quaterniond(1, 0, 0, 0);
  
  Pose3D pose2;
  pose2.position = Vector3d(1, 0, 0);
  pose2.orientation = Quaterniond(1, 0, 0, 0);
  
  // Composition
  Pose3D composed = pose1 * pose2;
  assert(std::abs(composed.position.x() - 2.0) < 1e-6);
  assert(std::abs(composed.position.y() - 2.0) < 1e-6);
  
  // To/from matrix
  Matrix4d T = pose1.to_matrix();
  Pose3D reconstructed = Pose3D::from_matrix(T);
  assert((reconstructed.position - pose1.position).norm() < 1e-6);
  
  // Inverse
  Pose3D inv = pose1.inverse();
  Pose3D identity = pose1 * inv;
  assert(identity.position.norm() < 1e-6);
}

TEST(ring_buffer) {
  RingBuffer<int> buffer(5);
  
  // Write
  for (int i = 0; i < 5; ++i) {
    buffer.write(i);
  }
  assert(buffer.available_count() == 5);
  
  // Read
  int val;
  buffer.read(val, 100);
  assert(val == 0);
  assert(buffer.available_count() == 4);
  
  // Overflow (should drop oldest)
  buffer.write(100);
  buffer.write(101);
  assert(buffer.available_count() == 5);
  
  // Clear
  buffer.clear();
  assert(buffer.available_count() == 0);
}

TEST(configuration) {
  std::string config_path = create_temp_config();
  
  Config config;
  bool loaded = config.load_from_file(config_path);
  assert(loaded);
  assert(config.mode() == Mode::REALTIME);
  assert(config.input_rate_hz() == 10);
  assert(!config.is_jetson_orin());
}

TEST(slam_core_init) {
  std::string config_path = create_temp_config();
  Config config;
  config.load_from_file(config_path);
  
  SLAMCore slam(config);
  bool init_ok = slam.initialize();
  assert(init_ok);
  assert(slam.is_initialized());
  assert(slam.get_num_gaussians() == 0);
  
  slam.shutdown();
  assert(!slam.is_initialized());
}

TEST(slam_processing) {
  std::string config_path = create_temp_config();
  Config config;
  config.load_from_file(config_path);
  
  SLAMCore slam(config);
  slam.initialize();
  
  // Process multiple frames
  for (int frame = 0; frame < 10; ++frame) {
    SensorMeasurement meas;
    meas.timestamp = std::chrono::high_resolution_clock::now();
    meas.lidar_points = generate_synthetic_scan(500);
    meas.has_lidar = true;
    meas.frame_id = frame;
    
    SLAMOutput output;
    bool success = slam.process_measurement(meas, output);
    
    assert(success);
    assert(output.frame_id == static_cast<uint64_t>(frame));
    assert(output.processing_time_ms > 0);
  }
  
  assert(slam.get_trajectory().size() > 1);
  assert(slam.get_num_gaussians() > 0);
  
  slam.shutdown();
}

TEST(sensor_interface) {
  std::string config_path = create_temp_config();
  Config config;
  config.load_from_file(config_path);
  
  SensorInterface sensors(config);
  bool init_ok = sensors.initialize();
  assert(init_ok);
  
  // Inject data
  PointCloud cloud = generate_synthetic_scan(500);
  auto timestamp = std::chrono::high_resolution_clock::now();
  sensors.inject_lidar_data(cloud, timestamp);
  
  // Read data
  SensorMeasurement meas;
  bool got_data = sensors.get_latest_measurement(meas);
  assert(got_data);
  assert(meas.has_lidar);
  assert(meas.lidar_points.size() == 500);
  
  sensors.shutdown();
}

TEST(gaussian_primitive) {
  GaussianPrimitive g;
  g.position = Vector3f(1, 2, 3);
  g.scale = Vector3f(0.1f, 0.2f, 0.3f);
  g.rotation = Quaternionf::Identity();
  
  Matrix3f cov = g.covariance();
  assert(std::abs(cov(0, 0) - 0.01f) < 1e-6);
  assert(std::abs(cov(1, 1) - 0.04f) < 1e-6);
  assert(std::abs(cov(2, 2) - 0.09f) < 1e-6);
}

TEST(gaussian_map) {
  GaussianMap map;
  
  // Add Gaussians
  for (int i = 0; i < 100; ++i) {
    GaussianPrimitive g;
    g.position = Vector3f(i * 0.1f, i * 0.05f, 0);
    g.scale = Vector3f(0.1f, 0.1f, 0.1f);
    g.rotation = Quaternionf::Identity();
    g.opacity = 1.0f;
    map.add_gaussian(g);
  }
  
  assert(map.total_gaussians() == 100);
  
  // Query
  std::vector<GaussianPrimitive> nearby;
  map.get_gaussians_in_radius(Vector3f(0, 0, 0), 2.0f, nearby);
  assert(!nearby.empty());
}

TEST(v2x_export) {
  std::string config_path = create_temp_config();
  Config config;
  config.load_from_file(config_path);
  
  SLAMCore slam(config);
  slam.initialize();
  
  // Process a frame
  SensorMeasurement meas;
  meas.timestamp = std::chrono::high_resolution_clock::now();
  meas.lidar_points = generate_synthetic_scan(500);
  meas.has_lidar = true;
  meas.frame_id = 0;
  
  SLAMOutput output;
  slam.process_measurement(meas, output);
  
  // Export
  std::string export_path = "/tmp/test_v2x_export.json";
  bool exported = slam.export_v2x_map(export_path);
  assert(exported);
  
  // Check file exists
  std::ifstream check(export_path);
  assert(check.good());
  
  slam.shutdown();
}

TEST(preprocessing) {
  std::string config_path = create_temp_config();
  Config config;
  config.load_from_file(config_path);
  
  Preprocessor preprocessor(config);
  
  PointCloud input = generate_synthetic_scan(1000);
  PointCloudWithNormals output;
  
  bool success = preprocessor.process(input, output);
  assert(success);
  assert(output.size() > 0);
  assert(output.size() < input.size());  // Should be downsampled
}

// ============================================================================
// MAIN
// ============================================================================

int main(int argc, char** argv) {
  std::cout << "\n========================================" << std::endl;
  std::cout << "SLAM Perception System - Unit Tests" << std::endl;
  std::cout << "========================================\n" << std::endl;
  
  // Suppress logs during tests
  Logger::instance().set_level(LogLevel::ERROR);
  
  // Seed random for reproducibility
  srand(42);
  
  // Run all tests
  std::cout << "Running tests...\n" << std::endl;
  
  RUN_TEST(pose3d_operations);
  RUN_TEST(ring_buffer);
  RUN_TEST(configuration);
  RUN_TEST(slam_core_init);
  RUN_TEST(slam_processing);
  RUN_TEST(sensor_interface);
  RUN_TEST(gaussian_primitive);
  RUN_TEST(gaussian_map);
  RUN_TEST(v2x_export);
  RUN_TEST(preprocessing);
  
  // Summary
  std::cout << "\n========================================" << std::endl;
  std::cout << "Results: " << tests_passed << " passed, " << tests_failed << " failed" << std::endl;
  std::cout << "========================================\n" << std::endl;
  
  return tests_failed > 0 ? 1 : 0;
}
