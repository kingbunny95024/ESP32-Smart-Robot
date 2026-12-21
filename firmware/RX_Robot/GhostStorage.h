#pragma once
#include "GhostRoute.h"

enum class GhostStorageResult : uint8_t { Pending, Loaded, Saved, Empty, Error };
namespace GhostStorage {
bool begin();
bool load();
bool save(const GhostRoute& route);
bool busy();
GhostStorageResult poll(GhostRoute& route);
}
