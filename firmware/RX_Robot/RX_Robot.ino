#include <Arduino.h>

#include "Config.h"
#include "RadioLink.h"
#include "RobotController.h"
#include "Sensors.h"
#include "ModeDiagnostics.h"

namespace {

RobotController robot;
bool radioReady = false;

}  // namespace

void setup() {
  Serial.begin(115200);

  if (!robot.begin()) {
    Serial.println("Motor PWM initialization failed.");
  }

  if (!sensorsBegin()) {
    Serial.println("Sensor task initialization failed.");
  }

  radioReady = radioLinkBegin();
  if (!radioReady) {
    Serial.println("ESP-NOW initialization failed. Motors remain stopped.");
  }
}

void loop() {
  TxPacket command{};
  uint32_t commandAgeMs = UINT32_MAX;
  const bool commandAvailable = radioReady && radioLinkReadCommand(command, commandAgeMs);
  const uint16_t linkTimeoutMs = (command.mode == MODE_LINE_FOLLOW ||
                                 command.mode == MODE_LINE_OBSTACLE ||
                                 command.mode == MODE_OBSTACLE_AVOID ||
                                 command.mode == MODE_GHOST_PATH ||
                                 command.mode == MODE_SETTINGS ||
                                 command.mode == MODE_HORIZON ||
                                 command.mode == MODE_SHAPE_DRAWING)
                                     ? RX_LINE_LINK_TIMEOUT_MS
                                     : RX_LINK_TIMEOUT_MS;
  const bool linkFresh = commandAvailable && commandAgeMs <= linkTimeoutMs;

  SensorSnapshot sensors{};
  sensorsReadSnapshot(sensors);
  robot.update(command, linkFresh, sensors);

  RxPacket telemetry{};
  initRxPacket(telemetry);
  sensorsFillTelemetry(sensors, telemetry);
  robot.fillTelemetry(telemetry);
  modeDiagnosticsUpdate(command, telemetry, sensors, linkFresh);
  if (radioReady) {
    radioLinkSendTelemetry(telemetry, robot.activeMode(), linkFresh);
  }
}
