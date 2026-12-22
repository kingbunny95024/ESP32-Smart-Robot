#pragma once
#include <stdint.h>
#include <math.h>

struct GhostStep { float left = 0, right = 0; };
struct GhostRoute {
  static constexpr uint16_t capacity = 2048;
  uint16_t count = 0;
  GhostStep steps[capacity]{};
  bool append(float left, float right) {
    if (count >= capacity || !validStep({left, right})) return false;
    steps[count++] = {left, right};
    return true;
  }
  static bool validStep(const GhostStep& s) {
    const float length = fmaxf(fabsf(s.left), fabsf(s.right));
    return isfinite(s.left) && isfinite(s.right) && length >= 0.05f && length <= 200.0f;
  }
  bool valid() const {
    if (count == 0 || count > capacity) return false;
    for (uint16_t i = 0; i < count; ++i) if (!validStep(steps[i])) return false;
    return true;
  }
  GhostStep reverseStep(uint16_t index) const {
    const GhostStep& s = steps[count - 1 - index];
    // Facing the opposite way: reverse sample order and exchange wheel paths.
    return {s.right, s.left};
  }
  bool reversalAfter(uint16_t index, bool returning) const {
    if (index + 1 >= count) return false;
    const GhostStep a = returning ? reverseStep(index) : steps[index];
    const GhostStep b = returning ? reverseStep(index + 1) : steps[index + 1];
    return a.left * b.left < -0.01f || a.right * b.right < -0.01f;
  }
};
