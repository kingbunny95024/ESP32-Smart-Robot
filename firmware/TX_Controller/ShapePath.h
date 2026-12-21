#pragma once
#include "ShapeProtocol.h"

struct ShapePose { float x = 0, y = 0, heading = 0; };
struct ShapeSegment { float distance = 0, turn = 0; };
class ShapePath {
 public:
  static constexpr uint8_t capacity = 12;
  bool build(uint8_t shape, uint8_t sizeCm, float trackMm = 145.0f);
  uint8_t count() const { return count_; }
  const ShapeSegment& segment(uint8_t index) const { return segments_[index < count_ ? index : 0]; }
  float weight(uint8_t index) const;
  float total() const { return total_; }
  ShapePose sample(float fraction) const;
  float minX() const { return minX_; }
  float maxX() const { return maxX_; }
  float minY() const { return minY_; }
  float maxY() const { return maxY_; }
  static void advance(ShapePose& pose, float distance, float turn);
 private:
  ShapeSegment segments_[capacity]{};
  uint8_t count_ = 0;
  float track_ = 145, total_ = 0;
  float minX_ = 0, maxX_ = 0, minY_ = 0, maxY_ = 0;
  void bounds();
};
