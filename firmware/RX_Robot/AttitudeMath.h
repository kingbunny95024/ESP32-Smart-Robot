#pragma once
#include <math.h>

namespace Attitude {
constexpr float pi = 3.14159265358979323846f;
struct Vec { float x = 0, y = 0, z = 0; };
struct Quat { float w = 1, x = 0, y = 0, z = 0; };
struct Euler { float roll = 0, pitch = 0, yaw = 0; };
inline Quat normalized(Quat q) {
  const float n = sqrtf(q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z);
  if (!isfinite(n) || n < 0.01f) return {};
  return {q.w/n, q.x/n, q.y/n, q.z/n};
}
inline Quat inverse(Quat q) { return {q.w, -q.x, -q.y, -q.z}; }
inline Quat multiply(Quat a, Quat b) {
  return {a.w*b.w-a.x*b.x-a.y*b.y-a.z*b.z,
    a.w*b.x+a.x*b.w+a.y*b.z-a.z*b.y,
    a.w*b.y-a.x*b.z+a.y*b.w+a.z*b.x,
    a.w*b.z+a.x*b.y-a.y*b.x+a.z*b.w};
}
inline Vec rotate(Quat q, Vec v) {
  const Quat p = multiply(multiply(q, {0,v.x,v.y,v.z}), inverse(q));
  return {p.x,p.y,p.z};
}
inline Quat fromEuler(float roll, float pitch, float yaw) {
  const float cr=cosf(roll/2), sr=sinf(roll/2), cp=cosf(pitch/2), sp=sinf(pitch/2), cy=cosf(yaw/2), sy=sinf(yaw/2);
  return {cr*cp*cy+sr*sp*sy, sr*cp*cy-cr*sp*sy, cr*sp*cy+sr*cp*sy, cr*cp*sy-sr*sp*cy};
}
inline Euler toEuler(Quat q) {
  q = normalized(q);
  return {atan2f(2*(q.w*q.x+q.y*q.z), 1-2*(q.x*q.x+q.y*q.y)),
    asinf(fmaxf(-1,fminf(1,2*(q.w*q.y-q.z*q.x)))),
    atan2f(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))};
}
inline Quat blend(Quat a, Quat b, float t) {
  if (a.w*b.w+a.x*b.x+a.y*b.y+a.z*b.z < 0) b = {-b.w,-b.x,-b.y,-b.z};
  return normalized({a.w+(b.w-a.w)*t, a.x+(b.x-a.x)*t, a.y+(b.y-a.y)*t, a.z+(b.z-a.z)*t});
}
// Reference changes are TX-local only; the actual sensor orientation is intact.
inline Quat resetReference(Quat raw, Quat reference, bool levelXY) {
  const Euler current = toEuler(multiply(reference, raw));
  const Quat desired = levelXY ? fromEuler(0,0,current.yaw) : fromEuler(current.roll,current.pitch,0);
  return normalized(multiply(desired, inverse(raw)));
}
}
