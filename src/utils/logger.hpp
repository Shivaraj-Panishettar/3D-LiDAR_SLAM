// src/utils/logger.hpp - Structured logging for production

#pragma once

#include <iostream>
#include <fstream>
#include <sstream>
#include <string>
#include <mutex>
#include <chrono>
#include <iomanip>
#include <memory>

namespace slam {

enum class LogLevel {
  TRACE = 0,
  DEBUG = 1,
  INFO = 2,
  WARN = 3,
  ERROR = 4,
  CRITICAL = 5
};

class Logger {
 public:
  static Logger& instance() {
    static Logger logger;
    return logger;
  }
  
  void set_level(LogLevel level) {
    min_level_ = level;
  }
  
  void set_file_output(const std::string& path) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (file_.is_open()) {
      file_.close();
    }
    file_.open(path, std::ios::app);
    file_output_enabled_ = file_.is_open();
  }
  
  void set_console_output(bool enabled) {
    console_output_enabled_ = enabled;
  }
  
  template<typename... Args>
  void log(LogLevel level, const char* file, int line, Args&&... args) {
    if (level < min_level_) return;
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    std::ostringstream oss;
    
    // Timestamp
    auto now = std::chrono::system_clock::now();
    auto time_t = std::chrono::system_clock::to_time_t(now);
    auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        now.time_since_epoch()) % 1000;
    oss << std::put_time(std::localtime(&time_t), "%Y-%m-%d %H:%M:%S");
    oss << "." << std::setfill('0') << std::setw(3) << ms.count();
    
    // Level
    oss << " [" << level_to_string(level) << "] ";
    
    // File and line (shortened)
    std::string filename(file);
    size_t pos = filename.find_last_of("/\\");
    if (pos != std::string::npos) {
      filename = filename.substr(pos + 1);
    }
    oss << "[" << filename << ":" << line << "] ";
    
    // Message
    (format_arg(oss, std::forward<Args>(args)), ...);
    
    std::string message = oss.str();
    
    if (console_output_enabled_) {
      std::cout << colorize(level, message) << std::endl;
    }
    
    if (file_output_enabled_ && file_.is_open()) {
      file_ << message << std::endl;
      file_.flush();
    }
  }
  
 private:
  Logger() : min_level_(LogLevel::INFO), 
             console_output_enabled_(true),
             file_output_enabled_(false) {}
  
  ~Logger() {
    if (file_.is_open()) {
      file_.close();
    }
  }
  
  Logger(const Logger&) = delete;
  Logger& operator=(const Logger&) = delete;
  
  template<typename T>
  void format_arg(std::ostringstream& oss, T&& arg) {
    oss << std::forward<T>(arg);
  }
  
  static const char* level_to_string(LogLevel level) {
    switch (level) {
      case LogLevel::TRACE:    return "TRACE";
      case LogLevel::DEBUG:    return "DEBUG";
      case LogLevel::INFO:     return "INFO ";
      case LogLevel::WARN:     return "WARN ";
      case LogLevel::ERROR:    return "ERROR";
      case LogLevel::CRITICAL: return "CRIT ";
      default:                 return "?????";
    }
  }
  
  static std::string colorize(LogLevel level, const std::string& msg) {
    // ANSI color codes for terminal
    const char* color = "";
    switch (level) {
      case LogLevel::TRACE:    color = "\033[90m"; break;  // Gray
      case LogLevel::DEBUG:    color = "\033[36m"; break;  // Cyan
      case LogLevel::INFO:     color = "\033[32m"; break;  // Green
      case LogLevel::WARN:     color = "\033[33m"; break;  // Yellow
      case LogLevel::ERROR:    color = "\033[31m"; break;  // Red
      case LogLevel::CRITICAL: color = "\033[35m"; break;  // Magenta
      default: break;
    }
    return std::string(color) + msg + "\033[0m";
  }
  
  LogLevel min_level_;
  bool console_output_enabled_;
  bool file_output_enabled_;
  std::ofstream file_;
  std::mutex mutex_;
};

}  // namespace slam

// Convenience macros
#define LOG_TRACE(...) slam::Logger::instance().log(slam::LogLevel::TRACE, __FILE__, __LINE__, __VA_ARGS__)
#define LOG_DEBUG(...) slam::Logger::instance().log(slam::LogLevel::DEBUG, __FILE__, __LINE__, __VA_ARGS__)
#define LOG_INFO(...)  slam::Logger::instance().log(slam::LogLevel::INFO, __FILE__, __LINE__, __VA_ARGS__)
#define LOG_WARN(...)  slam::Logger::instance().log(slam::LogLevel::WARN, __FILE__, __LINE__, __VA_ARGS__)
#define LOG_ERROR(...) slam::Logger::instance().log(slam::LogLevel::ERROR, __FILE__, __LINE__, __VA_ARGS__)
#define LOG_CRITICAL(...) slam::Logger::instance().log(slam::LogLevel::CRITICAL, __FILE__, __LINE__, __VA_ARGS__)
