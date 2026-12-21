#include "ShapePath.h"
#include <math.h>

namespace { constexpr float kPi = 3.14159265358979323846f; }
void ShapePath::advance(ShapePose& pose, float distance, float turn) {
  const float half = turn * 0.5f;
  const float chord = fabsf(half) < 0.00001f ? distance : distance * sinf(half) / half;
  pose.x += chord * cosf(pose.heading + half);
  pose.y += chord * sinf(pose.heading + half);
  pose.heading = remainderf(pose.heading + turn, 2.0f * kPi);
}

float ShapePath::weight(uint8_t index) const {
  const ShapeSegment& s = segment(index);
  return fabsf(s.distance) + fabsf(s.turn) * track_ * 0.5f;
}

bool ShapePath::build(uint8_t shape, uint8_t sizeCm, float trackMm) {
  count_ = 0; total_ = 0;
  minX_ = maxX_ = minY_ = maxY_ = 0;
  if (shape >= SHAPE_COUNT || sizeCm < shapeMinimumSize(shape) ||
      sizeCm > SHAPE_MAX_SIZE_CM || !isfinite(trackMm) || trackMm <= 0) return false;
  track_ = trackMm;
  if (shape == SHAPE_CIRCLE || shape == SHAPE_EIGHT) {
    count_ = shape == SHAPE_CIRCLE ? 1 : 2;
    const float diameter = sizeCm * (count_ == 1 ? 10.0f : 5.0f);
    segments_[0] = {kPi * diameter, 2.0f * kPi};
    if (count_ == 2) segments_[1] = {kPi * diameter, -2.0f * kPi};
  } else {
    const uint8_t sides = shape == SHAPE_SQUARE ? 4 : shape == SHAPE_TRIANGLE ? 3 :
        shape == SHAPE_HEXAGON ? 6 : 5;
    const float turn = (shape == SHAPE_STAR ? 4.0f : 2.0f) * kPi / sides;
    for (uint8_t i = 0; i < sides; ++i) {
      segments_[count_++] = {1.0f, 0};
      segments_[count_++] = {0, turn};
    }
    bounds();
    const float span = fmaxf(maxX_ - minX_, maxY_ - minY_);
    for (uint8_t i = 0; i < count_; ++i) segments_[i].distance *= sizeCm * 10.0f / span;
  }
  bounds();
  for (uint8_t i = 0; i < count_; ++i) total_ += weight(i);
  return true;
}

void ShapePath::bounds() {
  ShapePose pose;
  minX_ = maxX_ = minY_ = maxY_ = 0;
  for (uint8_t i = 0; i < count_; ++i) {
    const ShapeSegment& s = segments_[i];
    for (uint8_t n = 0; n < 72; ++n) {
      advance(pose, s.distance / 72, s.turn / 72);
      minX_ = fminf(minX_, pose.x); maxX_ = fmaxf(maxX_, pose.x);
      minY_ = fminf(minY_, pose.y); maxY_ = fmaxf(maxY_, pose.y);
    }
  }
}

ShapePose ShapePath::sample(float fraction) const {
  ShapePose pose;
  float remaining = fmaxf(0, fminf(1, fraction)) * total_;
  for (uint8_t i = 0; i < count_; ++i) {
    const float w = weight(i);
    const float part = w > 0 ? fminf(remaining / w, 1) : 1;
    advance(pose, segments_[i].distance * part, segments_[i].turn * part);
    remaining -= w;
    if (remaining <= 0) break;
  }
  return pose;
}
