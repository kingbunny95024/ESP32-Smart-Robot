#include "Battery.h"
#include "Config.h"

void batteryBegin() {
  pinMode(PIN_TX_BATTERY, INPUT);
  analogSetPinAttenuation(PIN_TX_BATTERY, ADC_11db);
}

uint16_t readTxBatteryMv() {
  const uint32_t pinMv = analogReadMilliVolts(PIN_TX_BATTERY);
  const uint32_t packMv = static_cast<uint32_t>(pinMv * TX_BATTERY_DIVIDER_RATIO);
  const uint32_t limitedPackMv = packMv > 9999UL ? 9999UL : packMv;
  return static_cast<uint16_t>(limitedPackMv);
}

uint8_t batteryPercentFromMv(uint16_t millivolts) {
  if (millivolts <= TX_BATTERY_EMPTY_MV) {
    return 0;
  }
  if (millivolts >= TX_BATTERY_FULL_MV) {
    return 100;
  }
  return static_cast<uint8_t>(map(millivolts, TX_BATTERY_EMPTY_MV, TX_BATTERY_FULL_MV, 0, 100));
}
