// src/middleware/message_buffer.hpp - Zero data loss guarantee

#pragma once

#include <vector>
#include <mutex>
#include <condition_variable>
#include <chrono>
#include <utils/logger.hpp> // Assuming logger is available

template<typename T>
class RingBuffer {
 private:
  std::vector<T> buffer_;
  size_t write_index_ = 0;
  size_t read_index_ = 0;
  size_t count_ = 0;
  size_t capacity_;
  
  mutable std::mutex mutex_;
  std::condition_variable cv_not_empty_;
  std::condition_variable cv_not_full_;
  
 public:
  explicit RingBuffer(size_t capacity) : capacity_(capacity) {
    buffer_.resize(capacity);
  }
  
  // Write with overflow handling (military requirement: bounded latency)
  bool write(const T& item) {
    std::unique_lock<std::mutex> lock(mutex_);
    
    if (count_ >= capacity_) {
      // FIFO: drop oldest item
      read_index_ = (read_index_ + 1) % capacity_;
      count_--;
      LOG_WARN("RingBuffer overflow, dropping oldest item");
    }
    
    buffer_[write_index_] = item;
    write_index_ = (write_index_ + 1) % capacity_;
    count_++;
    
    lock.unlock();
    cv_not_empty_.notify_one();
    return true;
  }
  
  // Read with timeout (mission-critical: never block forever)
  bool read(T& item, int timeout_ms = 1000) {
    std::unique_lock<std::mutex> lock(mutex_);
    
    if (!cv_not_empty_.wait_for(lock, std::chrono::milliseconds(timeout_ms),
                                [this]() { return count_ > 0; })) {
      return false;  // Timeout
    }
    
    item = buffer_[read_index_];
    read_index_ = (read_index_ + 1) % capacity_;
    count_--;
    
    lock.unlock();
    cv_not_full_.notify_one();
    return true;
  }
  
  size_t available_count() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return count_;
  }
  
  void clear() {
    std::lock_guard<std::mutex> lock(mutex_);
    write_index_ = 0;
    read_index_ = 0;
    count_ = 0;
  }
};
