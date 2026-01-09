// src/utils/configuration.hpp - YAML configuration loader

#pragma once

#include <string>
#include <map>
#include <vector>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include "logger.hpp"
#include "../core/include/types.hpp"

namespace slam {

class Config {
 public:
  Config() = default;
  
  bool load_from_file(const std::string& filepath) {
    std::ifstream file(filepath);
    if (!file.is_open()) {
      LOG_ERROR("Failed to open config file: ", filepath);
      return false;
    }
    
    filepath_ = filepath;
    std::string line;
    std::string current_section;
    std::string current_subsection;
    
    while (std::getline(file, line)) {
      // Skip empty lines and comments
      size_t first_char = line.find_first_not_of(" \t");
      if (first_char == std::string::npos || line[first_char] == '#') {
        continue;
      }
      
      // Count leading spaces for hierarchy
      int indent = 0;
      for (char c : line) {
        if (c == ' ') indent++;
        else if (c == '\t') indent += 2;
        else break;
      }
      
      // Remove leading/trailing whitespace
      line = line.substr(first_char);
      size_t last_char = line.find_last_not_of(" \t\r\n");
      if (last_char != std::string::npos) {
        line = line.substr(0, last_char + 1);
      }
      
      // Parse key: value
      size_t colon_pos = line.find(':');
      if (colon_pos == std::string::npos) continue;
      
      std::string key = line.substr(0, colon_pos);
      std::string value = "";
      if (colon_pos + 1 < line.length()) {
        value = line.substr(colon_pos + 1);
        // Trim value
        size_t val_start = value.find_first_not_of(" \t");
        if (val_start != std::string::npos) {
          value = value.substr(val_start);
        } else {
          value = "";
        }
      }
      
      // Remove quotes from value
      if (!value.empty() && value.front() == '"' && value.back() == '"') {
        value = value.substr(1, value.length() - 2);
      }
      
      // Build hierarchical key
      if (indent == 0) {
        current_section = key;
        current_subsection = "";
      } else if (indent <= 2) {
        current_subsection = key;
      }
      
      std::string full_key;
      if (!current_section.empty() && indent > 0) {
        full_key = current_section + "." + key;
        if (!current_subsection.empty() && indent > 2) {
          full_key = current_section + "." + current_subsection + "." + key;
        }
      } else {
        full_key = key;
      }
      
      if (!value.empty()) {
        values_[full_key] = value;
      }
    }
    
    LOG_INFO("Loaded config from: ", filepath, " (", values_.size(), " values)");
    return true;
  }
  
  // Getters with defaults
  std::string get_string(const std::string& key, const std::string& default_val = "") const {
    auto it = values_.find(key);
    return (it != values_.end()) ? it->second : default_val;
  }
  
  int get_int(const std::string& key, int default_val = 0) const {
    auto it = values_.find(key);
    if (it != values_.end()) {
      try { return std::stoi(it->second); }
      catch (...) { return default_val; }
    }
    return default_val;
  }
  
  double get_double(const std::string& key, double default_val = 0.0) const {
    auto it = values_.find(key);
    if (it != values_.end()) {
      try { return std::stod(it->second); }
      catch (...) { return default_val; }
    }
    return default_val;
  }
  
  bool get_bool(const std::string& key, bool default_val = false) const {
    auto it = values_.find(key);
    if (it != values_.end()) {
      std::string val = it->second;
      return (val == "true" || val == "True" || val == "TRUE" || val == "1");
    }
    return default_val;
  }
  
  // Convenience methods
  Mode mode() const {
    std::string m = get_string("slam.mode", "realtime");
    return (m == "offline") ? Mode::OFFLINE : Mode::REALTIME;
  }
  
  int input_rate_hz() const {
    return get_int("slam.input_rate_hz", 10);
  }
  
  int output_rate_hz() const {
    return get_int("slam.output_rate_hz", 50);
  }
  
  bool is_jetson_orin() const {
    return get_string("hardware.platform", "desktop") == "jetson_orin";
  }
  
  int memory_budget_gb() const {
    return get_int("hardware.memory_budget_gb", 16);
  }
  
  bool use_fp16() const {
    return get_bool("hardware.use_fp16", false);
  }
  
  double voxel_size() const {
    if (mode() == Mode::REALTIME) {
      return get_double("preprocessing.voxel_size_realtime_m", 0.5);
    }
    return get_double("preprocessing.voxel_size_offline_m", 0.1);
  }
  
  int max_gaussians() const {
    if (mode() == Mode::REALTIME) {
      return get_int("gaussian_map.max_gaussians_realtime", 50000);
    }
    return get_int("gaussian_map.max_gaussians_offline", 500000);
  }
  
  bool watchdog_enabled() const {
    return get_bool("middleware.watchdog.enabled", true);
  }
  
  int watchdog_timeout_sec() const {
    return get_int("middleware.watchdog.timeout_sec", 5);
  }
  
  bool gps_denial_mode() const {
    return get_bool("military_robustness.gps_denial_mode", false);
  }
  
  // Debug
  void print_all() const {
    LOG_DEBUG("Configuration values:");
    for (const auto& [key, val] : values_) {
      LOG_DEBUG("  ", key, " = ", val);
    }
  }
  
 private:
  std::string filepath_;
  std::map<std::string, std::string> values_;
};

}  // namespace slam
