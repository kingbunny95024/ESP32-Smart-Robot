#pragma once
#include <atomic>
#include <stdint.h>

namespace SdBus {
inline std::atomic<uint8_t>& owner() { static std::atomic<uint8_t> value{0}; return value; }
inline bool acquire(uint8_t id) {
  uint8_t expected = 0; return owner().compare_exchange_strong(expected, id, std::memory_order_acq_rel);
}
inline void release(uint8_t id) { owner().compare_exchange_strong(id, 0, std::memory_order_acq_rel); }
class Guard {
 public:
  explicit Guard(uint8_t id) : id_(id), held_(acquire(id)) {}
  ~Guard() { if (held_) release(id_); }
  bool held() const { return held_; }
  Guard(const Guard&) = delete;
  Guard& operator=(const Guard&) = delete;
 private:
  uint8_t id_;
  bool held_;
};
}
