// src/algorithms/loss_functions/confidence_loss.hpp - NOVEL CONTRIBUTION

#pragma once

#include <Eigen/Dense>
#include <cmath>
#include <types.hpp> // Assuming types.hpp exists in include path

class ConfidenceWeightedLoss {
 public:
  struct ConfidenceLossConfig {
    double depth_weight = 1.0;
    double normal_weight = 0.2;
    double opacity_weight = 0.05;
    double confidence_weight = 0.5;  // YOUR NOVEL CONTRIBUTION
    double huber_delta = 0.1;  // m (robustification)
  };
  
  explicit ConfidenceWeightedLoss(const ConfidenceLossConfig& config)
      : config_(config) {}
  
  /**
   * Compute confidence-weighted multi-term loss.
   * 
   * Novel contribution: Graded confidence weighting (not binary rejection)
   * enables differentiable robustness to dynamic/noisy measurements.
   * 
   * @param predicted Rendered depth/normals from Gaussians
   * @param measured LiDAR point depth/normals
   * @param confidence Confidence score [0, 1] from preprocessing
   * @param opacity Gaussian opacity values
   * @return Total weighted loss
   */
  double compute_loss(
      const Eigen::Vector3f& predicted_pos,
      const Eigen::Vector3f& measured_pos,
      const Eigen::Vector3f& predicted_normal,
      const Eigen::Vector3f& measured_normal,
      float confidence,  // [0, 1] - YOUR NOVEL WEIGHTING
      float opacity) const {
    
    // ====================================================================
    // DEPTH LOSS (Geometric Consistency)
    // ====================================================================
    
    float depth_error = (predicted_pos - measured_pos).norm();
    float depth_loss = huber_loss(depth_error, config_.huber_delta);
    
    // ====================================================================
    // NORMAL LOSS (Surface Quality)
    // ====================================================================
    
    float normal_dot = predicted_normal.dot(measured_normal);
    float normal_loss = 1.0f - std::abs(normal_dot);  // Range [0, 1]
    
    // ====================================================================
    // OPACITY REGULARIZATION (Avoid Degenerate Gaussians)
    // ====================================================================
    
    float opacity_loss = opacity * (1.0f - opacity);  // [0, 0.25]
    
    // ====================================================================
    // CONFIDENCE-WEIGHTED LOSS (YOUR NOVEL CONTRIBUTION)
    // ====================================================================
    // 
    // Key insight: Graded confidence weighting provides:
    // 1. Differentiable robustness (no hard rejection)
    // 2. Automatic down-weighting of dynamic/noisy points
    // 3. Graceful degradation in dynamic scenes
    // 4. Military robustness to sensor jitter
    //
    // Mathematical formulation:
    // L_total = w_c * (w_d * L_depth + w_n * L_normal + w_o * L_opacity)
    // where w_c = confidence^2 (quadratic weighting for sharper cutoff)
    //
    
    float confidence_weight = confidence * confidence;  // Quadratic weighting
    
    double total_loss = 
        confidence_weight * (
          config_.depth_weight * depth_loss +
          config_.normal_weight * normal_loss +
          config_.opacity_weight * opacity_loss
        );
    
    return total_loss;
  }
  
  /**
   * Ablation study: Compute loss without confidence weighting (for comparison)
   */
  double compute_loss_baseline(
      const Eigen::Vector3f& predicted_pos,
      const Eigen::Vector3f& measured_pos,
      const Eigen::Vector3f& predicted_normal,
      const Eigen::Vector3f& measured_normal,
      float opacity) const {
    
    float depth_error = (predicted_pos - measured_pos).norm();
    float depth_loss = huber_loss(depth_error, config_.huber_delta);
    
    float normal_dot = predicted_normal.dot(measured_normal);
    float normal_loss = 1.0f - std::abs(normal_dot);
    
    float opacity_loss = opacity * (1.0f - opacity);
    
    // No confidence weighting - for ablation study comparison
    return config_.depth_weight * depth_loss +
           config_.normal_weight * normal_loss +
           config_.opacity_weight * opacity_loss;
  }
  
 private:
  ConfidenceLossConfig config_;
  
  // Huber loss for robustification (less sensitive to outliers than L2)
  static float huber_loss(float error, float delta) {
    if (error <= delta) {
      return 0.5f * error * error;
    } else {
      return delta * (error - 0.5f * delta);
    }
  }
};
