#include "CalibrationStore.h"
#include <Preferences.h>
#include <atomic>
#include <string.h>

namespace {
CalibrationData stored, pending;
TaskHandle_t worker = nullptr;
bool initialized = false, writeOk = false;
enum Job : uint8_t { Idle, Write, Complete };
std::atomic<uint8_t> job{Idle};
CalibrationStore::Status state = CalibrationStore::Status::Idle;

bool readProfile(Preferences& prefs, CalibrationData& data) {
  return prefs.getBytesLength("profile") == sizeof(data) &&
      prefs.getBytes("profile", &data, sizeof(data)) == sizeof(data) && calibrationValid(data);
}
bool writeProfile() {
  Preferences prefs;
  if (!prefs.begin("robot_cal", false)) return false;
  const bool written = prefs.putBytes("profile", &pending, sizeof(pending)) == sizeof(pending);
  CalibrationData verified;
  const bool valid = written && readProfile(prefs, verified) && memcmp(&verified, &pending, sizeof(pending)) == 0;
  prefs.end(); return valid;
}
void task(void*) {
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    if (job.load(std::memory_order_acquire) != Write) continue;
    writeOk = writeProfile();
    job.store(Complete, std::memory_order_release);
  }
}
}
bool CalibrationStore::begin() {
  if (!initialized) {
    Preferences prefs;
    if (prefs.begin("robot_cal", true)) {
      CalibrationData data;
      if (readProfile(prefs, data)) stored = data;
      prefs.end();
    }
    initialized = true;
  }
  if (worker) return true;
  return xTaskCreatePinnedToCore(task, "calNVS", 4096, nullptr, 1, &worker, 0) == pdPASS;
}
const CalibrationData& CalibrationStore::current() { return stored; }
bool CalibrationStore::save(CalibrationData data) {
  if (!worker || state == Status::Saving) return false;
  data.checksum = calibrationChecksum(data);
  if (!calibrationValid(data)) return false;
  pending = data; state = Status::Saving;
  job.store(Write, std::memory_order_release); xTaskNotifyGive(worker); return true;
}
void CalibrationStore::poll() {
  if (job.load(std::memory_order_acquire) != Complete) return;
  if (writeOk) stored = pending;
  state = writeOk ? Status::Saved : Status::Error;
  job.store(Idle, std::memory_order_release);
}
CalibrationStore::Status CalibrationStore::status() { return state; }
