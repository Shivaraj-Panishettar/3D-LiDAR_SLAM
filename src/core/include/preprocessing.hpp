// src/core/include/preprocessing.hpp - Hybrid point cloud filtering

#pragma once

#include "types.hpp"
#include "../../utils/logger.hpp"
#include "../../utils/configuration.hpp"

#include <vector>
#include <map>
#include <cmath>
#include <algorithm>

namespace slam {

class Preprocessor {
 public:
  struct PreprocessConfig {
    double voxel_size{0.1};
    bool outlier_removal_enabled{true};
    double outlier_radius{0.2};
    int outlier_min_neighbors{5};
    bool temporal_consistency_enabled{true};
    int temporal_window_frames{3};
    bool confidence_scoring_enabled{true};
    double dynamic_threshold{0.6};
  };
  
  explicit Preprocessor(const Config& config)
      : config_(config) {
    params_.voxel_size = config.voxel_size();
    params_.outlier_removal_enabled = config.get_bool("preprocessing.outlier_removal.enabled", true);
    params_.outlier_radius = config.get_double("preprocessing.outlier_removal.radius_m", 0.2);
    params_.outlier_min_neighbors = config.get_int("preprocessing.outlier_removal.min_neighbors", 5);
    params_.temporal_consistency_enabled = config.get_bool("preprocessing.temporal_consistency.enabled", true);
    params_.temporal_window_frames = config.get_int("preprocessing.temporal_consistency.window_frames", 3);
    params_.confidence_scoring_enabled = config.get_bool("preprocessing.confidence_scoring.enabled", true);
    params_.dynamic_threshold = config.get_double("preprocessing.confidence_scoring.dynamic_threshold", 0.6);
  }
  
  bool process(const PointCloud& input, PointCloudWithNormals& output) {
    if (input.empty()) {
      LOG_WARN("Empty input cloud");
      return false;
    }
    
    // Step 1: Range filter
    PointCloud range_filtered;
    range_filter(input, range_filtered, 1.0, 100.0);
    
    // Step 2: Voxel downsample
    PointCloud downsampled;
    voxel_downsample(range_filtered, downsampled, params_.voxel_size);
    
    // Step 3: Outlier removal
    PointCloud cleaned;
    if (params_.outlier_removal_enabled) {
      remove_outliers(downsampled, cleaned);
    } else {
      cleaned = downsampled;
    }
    
    // Step 4: Normal estimation
    estimate_normals(cleaned, output);
    
    // Step 5: Confidence scoring
    if (params_.confidence_scoring_enabled) {
      compute_confidence_scores(output);
    }
    
    // Update history for temporal consistency
    if (params_.temporal_consistency_enabled) {
      update_history(output);
    }
    
    return !output.empty();
  }
  
 private:
  void range_filter(const PointCloud& input, PointCloud& output, 
                    double min_range, double max_range) {
    output.clear();
    output.reserve(input.size());
    
    for (const auto& pt : input) {
      double range = std::sqrt(pt.x * pt.x + pt.y * pt.y + pt.z * pt.z);
      if (range >= min_range && range <= max_range) {
        output.push_back(pt);
      }
    }
  }
  
  void voxel_downsample(const PointCloud& input, PointCloud& output, double voxel_size) {
    std::map<std::tuple<int, int, int>, std::vector<const PointXYZI*>> voxels;
    
    for (const auto& pt : input) {
      int vx = static_cast<int>(std::floor(pt.x / voxel_size));
      int vy = static_cast<int>(std::floor(pt.y / voxel_size));
      int vz = static_cast<int>(std::floor(pt.z / voxel_size));
      voxels[{vx, vy, vz}].push_back(&pt);
    }
    
    output.clear();
    output.reserve(voxels.size());
    
    for (const auto& [voxel, points] : voxels) {
      float x = 0, y = 0, z = 0, intensity = 0;
      for (const auto* pt : points) {
        x += pt->x;
        y += pt->y;
        z += pt->z;
        intensity += pt->intensity;
      }
      float n = static_cast<float>(points.size());
      
      PointXYZI avg;
      avg.x = x / n;
      avg.y = y / n;
      avg.z = z / n;
      avg.intensity = intensity / n;
      avg.confidence = 1.0f;
      output.push_back(avg);
    }
  }
  
  void remove_outliers(const PointCloud& input, PointCloud& output) {
    output.clear();
    output.reserve(input.size());
    
    // Simple radius outlier removal (O(n^2) - use KD-tree in production)
    for (size_t i = 0; i < input.size(); ++i) {
      int neighbors = 0;
      for (size_t j = 0; j < input.size() && neighbors < params_.outlier_min_neighbors; ++j) {
        if (i == j) continue;
        float dx = input[i].x - input[j].x;
        float dy = input[i].y - input[j].y;
        float dz = input[i].z - input[j].z;
        float dist = std::sqrt(dx*dx + dy*dy + dz*dz);
        if (dist < params_.outlier_radius) {
          neighbors++;
        }
      }
      if (neighbors >= params_.outlier_min_neighbors) {
        output.push_back(input[i]);
      }
    }
  }
  
  void estimate_normals(const PointCloud& input, PointCloudWithNormals& output) {
    output.clear();
    output.reserve(input.size());
    
    for (const auto& pt : input) {
      PointXYZINormal out;
      out.x = pt.x;
      out.y = pt.y;
      out.z = pt.z;
      out.intensity = pt.intensity;
      out.confidence = pt.confidence;
      
      // Simple normal estimation: point towards sensor origin
      float dist = std::sqrt(pt.x*pt.x + pt.y*pt.y + pt.z*pt.z);
      if (dist > 0.001f) {
        out.nx = -pt.x / dist;
        out.ny = -pt.y / dist;
        out.nz = -pt.z / dist;
      } else {
        out.nx = 0;
        out.ny = 0;
        out.nz = 1;
      }
      
      output.push_back(out);
    }
  }
  
  void compute_confidence_scores(PointCloudWithNormals& cloud) {
    for (auto& pt : cloud) {
      float range = std::sqrt(pt.x*pt.x + pt.y*pt.y + pt.z*pt.z);
      
      // Range-based confidence (closer = more confident)
      float range_conf = std::max(0.0f, 1.0f - range / 100.0f);
      
      // Intensity-based confidence
      float intensity_conf = pt.intensity / 255.0f;
      
      // Combined confidence
      pt.confidence = 0.7f * range_conf + 0.3f * intensity_conf;
    }
  }
  
  void update_history(const PointCloudWithNormals& cloud) {
    history_.push_back(cloud);
    while (history_.size() > static_cast<size_t>(params_.temporal_window_frames)) {
      history_.erase(history_.begin());
    }
  }
  
  const Config& config_;
  PreprocessConfig params_;
  std::vector<PointCloudWithNormals> history_;
};

}  // namespace slam
