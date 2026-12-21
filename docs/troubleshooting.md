# Troubleshooting

| Symptom | Checks |
|---|---|
| RX boot failure | Verify GPIO12 strap state, regulated supply and ground; disconnect motor power while diagnosing. |
| TFT blank | Verify driver, SPI pins, logic/power and library setup. |
| TFT clipped or mirrored | Confirm rotation and use actual display width/height for UI bounds. |
| TFT flicker | Investigate partial redraw or sprites; benchmark refresh with telemetry. |
| Wrong radar colors | Verify distance units and safe/alert/stop mapping. |
| ESP-NOW failure | Check peer identity, channel, core callback API and packet compatibility. |
| Unexpected motor motion | Disable drive immediately; verify neutral, direction mapping and failsafe. |
| ToF invalid | Check mux selection, supply and sensor initialization; never treat invalid range as clear. |
| Encoder errors | Check magnet alignment, channel and wrap handling. |
| RX battery shows value without hardware | Mark unavailable; do not fabricate telemetry. |

Do not power or operate hardware until electrical and control safety checks pass.

- ACCEL NOT NEAR 1 g: check live XYZ, power and GPIO 21/22. A device ID alone does not prove live data. Compare a known-good module at rest.
- FRONT SENSOR WAIT or unexpected OBSTACLE STOP: capture raw channel, range and status in shade and under the failing lighting. Do not disable the stop.
- PATH BLOCKED near a wall: record all five distances and elapsed time. Distinguish an immediate block from a sustained turn timeout.
- USB works but pack does not: disconnect supplies before inspecting common ground and switch continuity.
