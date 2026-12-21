#pragma once
#include "GhostRoute.h"
#include "Config.h"
#include <stddef.h>

struct GhostFileHeader {
  uint32_t magic = 0x47505448, version = 1, generation = 0, count = 0;
  float wheelMm = DRIVE_WHEEL_DIAMETER_MM, trackMm = DRIVE_WHEEL_TRACK_MM;
  uint32_t checksum = 0;
};
static_assert(sizeof(GhostStep) == 8 && sizeof(GhostFileHeader) == 28, "Ghost file layout changed");
inline uint32_t ghostHash(const void* data, size_t size, uint32_t hash = 2166136261U) {
  const uint8_t* bytes = static_cast<const uint8_t*>(data);
  for (size_t i = 0; i < size; ++i) hash = (hash ^ bytes[i]) * 16777619U;
  return hash;
}
inline uint32_t ghostChecksum(const GhostFileHeader& h, const GhostRoute& r) {
  return ghostHash(r.steps, r.count * sizeof(GhostStep), ghostHash(&h, offsetof(GhostFileHeader, checksum)));
}
inline bool ghostHeaderValid(const GhostFileHeader& h, size_t size) {
  return h.magic == 0x47505448 && h.version == 1 && h.count > 0 && h.count <= GhostRoute::capacity &&
      h.wheelMm == DRIVE_WHEEL_DIAMETER_MM && h.trackMm == DRIVE_WHEEL_TRACK_MM &&
      size == sizeof(h) + h.count * sizeof(GhostStep);
}
