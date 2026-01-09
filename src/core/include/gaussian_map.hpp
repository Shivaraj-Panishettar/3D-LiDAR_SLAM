// src/core/include/gaussian_map.hpp - Tile-based Gaussian map management

#pragma once

#include "types.hpp"
#include "../../utils/logger.hpp"

#include <vector>
#include <map>
#include <memory>

namespace slam {

class GaussianMap {
 public:
  struct MapConfig {
    int tile_size_pixels{16};
    double tile_size_meters{10.0};
    int max_gaussians_per_tile{5000};
    float opacity_threshold{0.01f};
    float contribution_threshold{0.001f};
    bool enable_densification{true};
    float gradient_threshold{0.0001f};
  };
  
  GaussianMap() = default;
  explicit GaussianMap(const MapConfig& config) : config_(config) {}
  
  // Tile management
  MapTile& get_or_create_tile(int tx, int ty, int tz);
  MapTile* get_tile(int tx, int ty, int tz);
  void get_all_tiles(std::vector<MapTile*>& tiles);
  
  // Point to tile conversion
  std::tuple<int, int, int> point_to_tile(const Vector3f& point) const;
  
  // Gaussian operations
  void add_gaussian(const GaussianPrimitive& g);
  void add_gaussians(const std::vector<GaussianPrimitive>& gaussians);
  void get_gaussians_in_radius(const Vector3f& center, float radius, 
                               std::vector<GaussianPrimitive>& result) const;
  
  // Optimization
  void prune_low_opacity();
  void densify_underrepresented();
  void merge_nearby_gaussians(float threshold);
  
  // Statistics
  size_t total_gaussians() const;
  size_t active_tiles() const { return tiles_.size(); }
  
  // Serialization
  bool save(const std::string& path) const;
  bool load(const std::string& path);
  
 private:
  std::string tile_key(int tx, int ty, int tz) const {
    return std::to_string(tx) + "_" + std::to_string(ty) + "_" + std::to_string(tz);
  }
  
  MapConfig config_;
  std::map<std::string, MapTile> tiles_;
};

// Inline implementations

inline MapTile& GaussianMap::get_or_create_tile(int tx, int ty, int tz) {
  std::string key = tile_key(tx, ty, tz);
  if (tiles_.find(key) == tiles_.end()) {
    MapTile tile;
    tile.tile_x = tx;
    tile.tile_y = ty;
    tile.tile_z = tz;
    tile.is_active = true;
    tile.last_updated = std::chrono::high_resolution_clock::now();
    tiles_[key] = tile;
  }
  return tiles_[key];
}

inline MapTile* GaussianMap::get_tile(int tx, int ty, int tz) {
  std::string key = tile_key(tx, ty, tz);
  auto it = tiles_.find(key);
  if (it != tiles_.end()) {
    return &it->second;
  }
  return nullptr;
}

inline void GaussianMap::get_all_tiles(std::vector<MapTile*>& tiles) {
  tiles.clear();
  for (auto& [key, tile] : tiles_) {
    tiles.push_back(&tile);
  }
}

inline std::tuple<int, int, int> GaussianMap::point_to_tile(const Vector3f& point) const {
  int tx = static_cast<int>(std::floor(point.x() / config_.tile_size_meters));
  int ty = static_cast<int>(std::floor(point.y() / config_.tile_size_meters));
  int tz = static_cast<int>(std::floor(point.z() / config_.tile_size_meters));
  return {tx, ty, tz};
}

inline void GaussianMap::add_gaussian(const GaussianPrimitive& g) {
  auto [tx, ty, tz] = point_to_tile(g.position);
  MapTile& tile = get_or_create_tile(tx, ty, tz);
  
  if (tile.gaussians.size() < static_cast<size_t>(config_.max_gaussians_per_tile)) {
    tile.gaussians.push_back(g);
    tile.last_updated = std::chrono::high_resolution_clock::now();
    tile.needs_optimization = true;
  }
}

inline void GaussianMap::add_gaussians(const std::vector<GaussianPrimitive>& gaussians) {
  for (const auto& g : gaussians) {
    add_gaussian(g);
  }
}

inline void GaussianMap::get_gaussians_in_radius(const Vector3f& center, float radius,
                                                  std::vector<GaussianPrimitive>& result) const {
  result.clear();
  
  // Determine tile range to search
  int tile_radius = static_cast<int>(std::ceil(radius / config_.tile_size_meters)) + 1;
  auto [ctx, cty, ctz] = point_to_tile(center);
  
  for (int tx = ctx - tile_radius; tx <= ctx + tile_radius; ++tx) {
    for (int ty = cty - tile_radius; ty <= cty + tile_radius; ++ty) {
      for (int tz = ctz - tile_radius; tz <= ctz + tile_radius; ++tz) {
        std::string key = std::to_string(tx) + "_" + std::to_string(ty) + "_" + std::to_string(tz);
        auto it = tiles_.find(key);
        if (it != tiles_.end()) {
          for (const auto& g : it->second.gaussians) {
            float dist = (g.position - center).norm();
            if (dist <= radius) {
              result.push_back(g);
            }
          }
        }
      }
    }
  }
}

inline void GaussianMap::prune_low_opacity() {
  for (auto& [key, tile] : tiles_) {
    auto& gaussians = tile.gaussians;
    gaussians.erase(
      std::remove_if(gaussians.begin(), gaussians.end(),
        [this](const GaussianPrimitive& g) { 
          return g.opacity < config_.opacity_threshold; 
        }),
      gaussians.end()
    );
  }
}

inline void GaussianMap::densify_underrepresented() {
  // Placeholder for adaptive densification
  // Would analyze gradient magnitude and split large Gaussians
}

inline void GaussianMap::merge_nearby_gaussians(float threshold) {
  // Placeholder for Gaussian merging
  // Would combine similar Gaussians to reduce count
}

inline size_t GaussianMap::total_gaussians() const {
  size_t total = 0;
  for (const auto& [key, tile] : tiles_) {
    total += tile.gaussians.size();
  }
  return total;
}

inline bool GaussianMap::save(const std::string& path) const {
  LOG_INFO("Saving map to: ", path);
  // Would serialize to PLY or custom binary format
  return true;
}

inline bool GaussianMap::load(const std::string& path) {
  LOG_INFO("Loading map from: ", path);
  // Would deserialize from file
  return true;
}

}  // namespace slam
