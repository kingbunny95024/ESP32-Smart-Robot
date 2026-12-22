#include "GhostStorage.h"
#include "GhostFile.h"
#include <Arduino.h>
#include <SD.h>
#include <SPI.h>
#include <atomic>
#include "SdBusGuard.h"

namespace {
// Only the worker touches SD. Release/acquire transfers ownership of buffer.
enum Job : uint8_t { Idle, Load, Save, Complete };
std::atomic<uint8_t> job{Idle};
TaskHandle_t worker = nullptr;
GhostRoute buffer;
GhostStorageResult result = GhostStorageResult::Pending;
const char* const paths[] = {"/ghost0.bin", "/ghost1.bin"};

bool readSlot(uint8_t slot, GhostFileHeader& h) {
  File file = SD.open(paths[slot], FILE_READ);
  if (!file) return false;
  if (file.read(reinterpret_cast<uint8_t*>(&h), sizeof(h)) != sizeof(h) || !ghostHeaderValid(h, file.size())) {
    file.close(); return false;
  }
  buffer.count = static_cast<uint16_t>(h.count);
  const size_t bytes = buffer.count * sizeof(GhostStep);
  const bool read = file.read(reinterpret_cast<uint8_t*>(buffer.steps), bytes) == bytes;
  file.close();
  return read && buffer.valid() && ghostChecksum(h, buffer) == h.checksum;
}
// Header-only lookup is never trusted to load data; it merely chooses which
// old slot to replace. Each committed file is read back and checksum checked.
bool validSlot(uint8_t slot, GhostFileHeader& h) {
  File file = SD.open(paths[slot], FILE_READ);
  if (!file) return false;
  bool valid = file.read(reinterpret_cast<uint8_t*>(&h), sizeof(h)) == sizeof(h) && ghostHeaderValid(h, file.size());
  uint32_t hash = ghostHash(&h, offsetof(GhostFileHeader, checksum));
  GhostStep step;
  for (uint32_t i = 0; valid && i < h.count; ++i) {
    valid = file.read(reinterpret_cast<uint8_t*>(&step), sizeof(step)) == sizeof(step) && GhostRoute::validStep(step);
    hash = ghostHash(&step, sizeof(step), hash);
  }
  file.close(); return valid && hash == h.checksum;
}
void process(uint8_t request) {
  result = GhostStorageResult::Error;
  SdBus::Guard bus(1);
  if (!bus.held()) return;
  SD.end();
  SPI.begin(18, 19, 23, 5);
  if (!SD.begin(5, SPI, 4000000)) return;
  GhostFileHeader headers[2];
  const bool valid[] = {validSlot(0, headers[0]), validSlot(1, headers[1])};
  const int newest = !valid[0] ? (valid[1] ? 1 : -1) :
      (!valid[1] || static_cast<int32_t>(headers[0].generation - headers[1].generation) >= 0 ? 0 : 1);
  if (request == Load) {
    if (newest < 0) {
      result = SD.exists(paths[0]) || SD.exists(paths[1]) ? GhostStorageResult::Error : GhostStorageResult::Empty;
    } else if (readSlot(static_cast<uint8_t>(newest), headers[newest])) result = GhostStorageResult::Loaded;
    return;
  }
  if (!buffer.valid()) return;
  const uint8_t target = newest == 0 ? 1 : 0;
  GhostFileHeader h;
  h.generation = newest < 0 ? 1 : headers[newest].generation + 1;
  h.count = buffer.count; h.checksum = ghostChecksum(h, buffer);
  File file = SD.open(paths[target], FILE_WRITE);
  if (!file) return;
  const size_t bytes = buffer.count * sizeof(GhostStep);
  const bool written = file.write(reinterpret_cast<const uint8_t*>(&h), sizeof(h)) == sizeof(h) &&
      file.write(reinterpret_cast<const uint8_t*>(buffer.steps), bytes) == bytes;
  file.flush(); file.close();
  GhostFileHeader checked;
  if (written && validSlot(target, checked) && checked.checksum == h.checksum && checked.generation == h.generation)
    result = GhostStorageResult::Saved;
}
void task(void*) {
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    const uint8_t request = job.load(std::memory_order_acquire);
    if (request != Load && request != Save) continue;
    process(request);
    job.store(Complete, std::memory_order_release);
  }
}
}
bool GhostStorage::begin() {
  if (worker) return true;
  return xTaskCreatePinnedToCore(task, "ghostSD", 4096, nullptr, 1, &worker, 0) == pdPASS;
}
bool GhostStorage::busy() { return job.load(std::memory_order_acquire) != Idle; }
bool GhostStorage::load() {
  if (!worker || busy()) return false;
  job.store(Load, std::memory_order_release); xTaskNotifyGive(worker); return true;
}
bool GhostStorage::save(const GhostRoute& route) {
  if (!worker || busy() || !route.valid()) return false;
  buffer = route;
  job.store(Save, std::memory_order_release); xTaskNotifyGive(worker); return true;
}
GhostStorageResult GhostStorage::poll(GhostRoute& route) {
  if (job.load(std::memory_order_acquire) != Complete) return GhostStorageResult::Pending;
  const GhostStorageResult finished = result;
  if (finished == GhostStorageResult::Loaded) route = buffer;
  job.store(Idle, std::memory_order_release); return finished;
}
