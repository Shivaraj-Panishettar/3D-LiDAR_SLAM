// src/core/include/optimization.hpp - Multi-term optimization interface

#pragma once

#include "types.hpp"
#include "../../algorithms/loss_functions/confidence_loss.hpp"

#include <vector>

namespace slam {

class Optimizer {
 public:
  struct OptimizerConfig {
    std::string frontend_type{"adam"};
    std::string backend_type{"gauss_newton"};
    double learning_rate{0.001};
    int frontend_iterations{50};
    int backend_iterations{100};
    double huber_delta{0.1};
    
    // Loss weights
    double depth_weight{1.0};
    double normal_weight{0.2};
    double opacity_weight{0.05};
    double confidence_weight{0.5};
  };
  
  explicit Optimizer(const OptimizerConfig& config) : config_(config) {
    ConfidenceWeightedLoss::ConfidenceLossConfig loss_config;
    loss_config.depth_weight = config.depth_weight;
    loss_config.normal_weight = config.normal_weight;
    loss_config.opacity_weight = config.opacity_weight;
    loss_config.confidence_weight = config.confidence_weight;
    loss_config.huber_delta = config.huber_delta;
    loss_function_ = std::make_unique<ConfidenceWeightedLoss>(loss_config);
  }
  
  // Frontend optimization (per-frame, real-time)
  double optimize_frontend(std::vector<GaussianPrimitive>& gaussians,
                           const PointCloudWithNormals& observations) {
    double total_loss = 0.0;
    
    for (int iter = 0; iter < config_.frontend_iterations; ++iter) {
      double iter_loss = 0.0;
      
      // For each observation, find nearest Gaussian and update
      for (const auto& obs : observations) {
        // Find nearest Gaussian (simplified - would use spatial index)
        GaussianPrimitive* nearest = nullptr;
        float min_dist = std::numeric_limits<float>::max();
        
        Vector3f obs_pos(obs.x, obs.y, obs.z);
        for (auto& g : gaussians) {
          float dist = (g.position - obs_pos).norm();
          if (dist < min_dist) {
            min_dist = dist;
            nearest = &g;
          }
        }
        
        if (nearest && min_dist < 1.0f) {
          // Compute loss
          Vector3f obs_normal(obs.nx, obs.ny, obs.nz);
          Vector3f pred_normal = nearest->rotation * Vector3f(0, 0, 1);
          
          double loss = loss_function_->compute_loss(
            nearest->position, obs_pos,
            pred_normal, obs_normal,
            obs.confidence, nearest->opacity
          );
          
          iter_loss += loss;
          
          // Gradient descent update (simplified)
          Vector3f grad = (obs_pos - nearest->position) * config_.learning_rate;
          nearest->position += grad;
        }
      }
      
      total_loss = iter_loss / observations.size();
    }
    
    return total_loss;
  }
  
  // Backend optimization (pose graph, loop closure)
  double optimize_backend(std::vector<Pose3D>& trajectory,
                          const std::vector<LoopClosureCandidate>& loops) {
    // Placeholder for g2o/Ceres pose graph optimization
    // Would implement factor graph with odometry and loop closure factors
    return 0.0;
  }
  
 private:
  OptimizerConfig config_;
  std::unique_ptr<ConfidenceWeightedLoss> loss_function_;
};

}  // namespace slam
