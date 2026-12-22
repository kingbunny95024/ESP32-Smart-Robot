#include "RadioLink.h"

#include <WiFi.h>
#include <esp_now.h>

#include "Config.h"

namespace {

portMUX_TYPE commandMux = portMUX_INITIALIZER_UNLOCKED;
TxPacket latestCommand{};
uint8_t controllerMac[6]{};
bool haveCommand = false;
bool controllerLocked = false;
uint16_t lastSequence = 0;
uint32_t lastCommandAt = 0;
uint32_t lastTelemetryAt = 0;

void onDataRecv(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
  if (info == nullptr || data == nullptr || len != static_cast<int>(sizeof(TxPacket))) {
    return;
  }

  TxPacket incoming{};
  memcpy(&incoming, data, sizeof(incoming));
  if (!isValidTxPacket(incoming)) {
    return;
  }

  portENTER_CRITICAL(&commandMux);
  if (controllerLocked && memcmp(info->src_addr, controllerMac, sizeof(controllerMac)) != 0) {
    portEXIT_CRITICAL(&commandMux);
    return;
  }

  if (!controllerLocked) {
    memcpy(controllerMac, info->src_addr, sizeof(controllerMac));
    controllerLocked = true;
  }

  latestCommand = incoming;
  lastSequence = incoming.seq;
  lastCommandAt = millis();
  haveCommand = true;
  portEXIT_CRITICAL(&commandMux);
}

bool ensureControllerPeer(const uint8_t* controllerAddress) {
  if (esp_now_is_peer_exist(controllerAddress)) {
    return true;
  }

  esp_now_peer_info_t peer{};
  memcpy(peer.peer_addr, controllerAddress, sizeof(peer.peer_addr));
  peer.channel = 0;
  peer.encrypt = false;
  return esp_now_add_peer(&peer) == ESP_OK;
}

}  // namespace

bool radioLinkBegin() {
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  if (esp_now_init() != ESP_OK) {
    return false;
  }

  esp_now_register_recv_cb(onDataRecv);
  Serial.print("Robot MAC: ");
  Serial.println(WiFi.macAddress());
  return true;
}

bool radioLinkReadCommand(TxPacket& command, uint32_t& ageMs) {
  uint32_t receivedAt = 0;
  bool commandAvailable = false;

  portENTER_CRITICAL(&commandMux);
  commandAvailable = haveCommand;
  if (commandAvailable) {
    command = latestCommand;
    receivedAt = lastCommandAt;
  }
  portEXIT_CRITICAL(&commandMux);

  ageMs = commandAvailable ? millis() - receivedAt : UINT32_MAX;
  return commandAvailable;
}

void radioLinkSendTelemetry(const RxPacket& snapshot, uint8_t activeMode,
                            bool linkFresh) {
  const uint32_t now = millis();
  const uint16_t interval = activeMode == MODE_HORIZON ? 25 : RX_TELEMETRY_INTERVAL_MS;
  if (now - lastTelemetryAt < interval) {
    return;
  }

  uint8_t controllerAddress[6]{};
  uint16_t sequence = 0;
  bool controllerKnown = false;

  portENTER_CRITICAL(&commandMux);
  controllerKnown = controllerLocked;
  if (controllerKnown) {
    memcpy(controllerAddress, controllerMac, sizeof(controllerAddress));
    sequence = lastSequence;
  }
  portEXIT_CRITICAL(&commandMux);

  if (!controllerKnown || !ensureControllerPeer(controllerAddress)) {
    return;
  }

  RxPacket telemetry = snapshot;
  telemetry.magic = SCR_PACKET_MAGIC;
  telemetry.version = SCR_PACKET_VERSION;
  telemetry.activeMode = activeMode;
  telemetry.linkOk = linkFresh ? 1 : 0;
  telemetry.seqAck = sequence;
  telemetry.uptimeMs = now;
  if (!linkFresh) {
    telemetry.flags |= RX_FLAG_FAILSAFE;
  }

  if (esp_now_send(controllerAddress, reinterpret_cast<const uint8_t*>(&telemetry),
                   sizeof(telemetry)) == ESP_OK) {
    lastTelemetryAt = now;
  }
}
