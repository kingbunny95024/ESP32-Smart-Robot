#include "Radio.h"
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

#include "Config.h"

namespace {

portMUX_TYPE radioMux = portMUX_INITIALIZER_UNLOCKED;
RxPacket latestTelemetry{};
bool haveTelemetry = false;
bool latestSendOk = false;
uint32_t lastTelemetryAt = 0;

void onDataSent(const wifi_tx_info_t* info, esp_now_send_status_t status) {
  (void)info;
  portENTER_CRITICAL(&radioMux);
  latestSendOk = status == ESP_NOW_SEND_SUCCESS;
  portEXIT_CRITICAL(&radioMux);
}

void onDataRecv(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
  if (info == nullptr || data == nullptr || len != static_cast<int>(sizeof(RxPacket))) {
    return;
  }
  if (memcmp(info->src_addr, ROBOT_MAC, sizeof(ROBOT_MAC)) != 0) {
    return;
  }

  RxPacket incoming{};
  memcpy(&incoming, data, sizeof(incoming));
  if (!isValidRxPacket(incoming)) {
    return;
  }

  portENTER_CRITICAL(&radioMux);
  latestTelemetry = incoming;
  haveTelemetry = true;
  lastTelemetryAt = millis();
  portEXIT_CRITICAL(&radioMux);
}

}  // namespace

bool radioBegin() {
  portENTER_CRITICAL(&radioMux);
  initRxPacket(latestTelemetry);
  haveTelemetry = false;
  latestSendOk = false;
  lastTelemetryAt = 0;
  portEXIT_CRITICAL(&radioMux);

  WiFi.mode(WIFI_STA);
  WiFi.setTxPower(WIFI_POWER_19_5dBm);
  WiFi.disconnect();

  if (esp_now_init() != ESP_OK) {
    return false;
  }

  esp_now_register_send_cb(onDataSent);
  esp_now_register_recv_cb(onDataRecv);

  esp_now_peer_info_t peer{};
  memcpy(peer.peer_addr, ROBOT_MAC, sizeof(peer.peer_addr));
  peer.channel = 0;
  peer.encrypt = false;
  if (esp_now_add_peer(&peer) != ESP_OK) {
    return false;
  }

  Serial.print("Transmitter MAC: ");
  Serial.println(WiFi.macAddress());
  return true;
}

bool radioSendControl(const TxPacket& packet) {
  const esp_err_t result = esp_now_send(
      ROBOT_MAC, reinterpret_cast<const uint8_t*>(&packet), sizeof(packet));
  if (result != ESP_OK) {
    portENTER_CRITICAL(&radioMux);
    latestSendOk = false;
    portEXIT_CRITICAL(&radioMux);
  }
  return result == ESP_OK;
}

bool radioGetTelemetry(RxPacket& packet) {
  portENTER_CRITICAL(&radioMux);
  const bool available = haveTelemetry;
  if (available) {
    packet = latestTelemetry;
  }
  portEXIT_CRITICAL(&radioMux);
  return available;
}

bool radioIsLinkFresh(uint16_t timeoutMs) {
  uint32_t receivedAt = 0;
  bool available = false;

  portENTER_CRITICAL(&radioMux);
  available = haveTelemetry;
  receivedAt = lastTelemetryAt;
  portEXIT_CRITICAL(&radioMux);

  return available && (millis() - receivedAt) <= timeoutMs;
}

bool radioLastSendOk() {
  portENTER_CRITICAL(&radioMux);
  const bool sendOk = latestSendOk;
  portEXIT_CRITICAL(&radioMux);
  return sendOk;
}
