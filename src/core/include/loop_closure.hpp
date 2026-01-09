// src/core/include/loop_closure.hpp - Loop closure detection and pose graph

#pragma once

#include "types.hpp"
#include "../../utils/logger.hpp"

#include <vector>
#include <deque>
#include <memory>

namespace slam {

class LoopClosureDetector {
 public:
  struct LCDConfig {
    std::string method{"dbow2"};
    double frequency_hz{2.0};
    double validation_threshold{0.9};
    double min_icp_fitness{0.15};
    int min_frames_between_loops{50};
  };
  
  explicit LoopClosureDetector(const LCDConfig& config) : config_(config) {}
  
  // Add keyframe for place recognition
  void add_keyframe(uint64_t frame_id, const PointCloudWithNormals& cloud, const Pose3D& pose) {
    KeyframeDescriptor kf;
    kf.frame_id = frame_id;
    kf.pose = pose;
    kf.descriptor = compute_descriptor(cloud);
    keyframes_.push_back(kf);
  }
  
  // Detect loop closure candidates
  std::vector<LoopClosureCandidate> detect(uint64_t current_frame_id,
                                            const PointCloudWithNormals& cloud,
                                            const Pose3D& current_pose) {
    std::vector<LoopClosureCandidate> candidates;
    
    if (keyframes_.empty()) return candidates;
    
    // Compute descriptor for current frame
    std::vector<float> current_desc = compute_descriptor(cloud);
    
    // Search for matches
    for (const auto& kf : keyframes_) {
      // Skip recent frames
      if (current_frame_id - kf.frame_id < static_cast<uint64_t>(config_.min_frames_between_loops)) {
        continue;
      }
      
      // Compute similarity
      double similarity = compute_similarity(current_desc, kf.descriptor);
      
      if (similarity > config_.validation_threshold) {
        LoopClosureCandidate candidate;
        candidate.query_frame_id = current_frame_id;
        candidate.match_frame_id = kf.frame_id;
        candidate.similarity_score = similarity;
        candidate.relative_pose = kf.pose.inverse() * current_pose;
        candidates.push_back(candidate);
        
        LOG_INFO("Loop closure candidate: frame ", current_frame_id, 
                 " matches frame ", kf.frame_id, " (score: ", similarity, ")");
      }
    }
    
    return candidates;
  }
  
  // Validate candidate with geometric verification (ICP)
  bool validate(LoopClosureCandidate& candidate,
                const PointCloudWithNormals& query_cloud,
                const PointCloudWithNormals& match_cloud) {
    // Placeholder for ICP validation
    // Would run ICP between clouds and check fitness score
    
    // For now, always validate if similarity is high enough
    candidate.validated = candidate.similarity_score > config_.validation_threshold;
    candidate.icp_fitness = candidate.similarity_score;  // Placeholder
    
    return candidate.validated && candidate.icp_fitness > config_.min_icp_fitness;
  }
  
  size_t num_keyframes() const { return keyframes_.size(); }
  
 private:
  struct KeyframeDescriptor {
    uint64_t frame_id;
    Pose3D pose;
    std::vector<float> descriptor;
  };
  
  std::vector<float> compute_descriptor(const PointCloudWithNormals& cloud) {
    // Simplified global descriptor based on point distribution
    // Real implementation would use DBoW2, ScanContext, or similar
    
    std::vector<float> desc(256, 0.0f);
    
    if (cloud.empty()) return desc;
    
    // Compute statistics
    float sum_x = 0, sum_y = 0, sum_z = 0;
    float sum_x2 = 0, sum_y2 = 0, sum_z2 = 0;
    
    for (const auto& pt : cloud) {
      sum_x += pt.x;
      sum_y += pt.y;
      sum_z += pt.z;
      sum_x2 += pt.x * pt.x;
      sum_y2 += pt.y * pt.y;
      sum_z2 += pt.z * pt.z;
    }
    
    float n = static_cast<float>(cloud.size());
    desc[0] = sum_x / n;
    desc[1] = sum_y / n;
    desc[2] = sum_z / n;
    desc[3] = std::sqrt(sum_x2 / n - desc[0] * desc[0]);
    desc[4] = std::sqrt(sum_y2 / n - desc[1] * desc[1]);
    desc[5] = std::sqrt(sum_z2 / n - desc[2] * desc[2]);
    
    return desc;
  }
  
  double compute_similarity(const std::vector<float>& desc1,
                            const std::vector<float>& desc2) {
    if (desc1.size() != desc2.size()) return 0.0;
    
    double dot = 0, norm1 = 0, norm2 = 0;
    for (size_t i = 0; i < desc1.size(); ++i) {
      dot += desc1[i] * desc2[i];
      norm1 += desc1[i] * desc1[i];
      norm2 += desc2[i] * desc2[i];
    }
    
    if (norm1 < 1e-6 || norm2 < 1e-6) return 0.0;
    
    return dot / (std::sqrt(norm1) * std::sqrt(norm2));
  }
  
  LCDConfig config_;
  std::deque<KeyframeDescriptor> keyframes_;
};

}  // namespace slam
