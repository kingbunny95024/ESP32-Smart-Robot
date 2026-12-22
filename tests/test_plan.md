# Candidate bench checklist

**B00: first independent build report.** Build both sketches and record versions and sizes. If hardware is available, follow [private pairing](../docs/installation.md) with motor supply disconnected. In RC confirm LINK and centered input; move the stick, release it and confirm the display returns to neutral. Move a target across the front ToF sensor and check the corresponding distance responds. Report observations or the first failed step via [First build report](../.github/ISSUE_TEMPLATE/first-build.md). Mark skipped steps, never infer wheel behavior from a display.

1. Inspect power and pin maps. Check the five IR indicators individually and range channels left to right. Verify encoder changes by hand, IMU norm near 1 g at rest and logical axis signs.
2. Secure the chassis with wheels clear. With a physical disconnect available and neutral confirmed, enable motor power. Check idle, low forward/reverse, independent wheel direction, turns and neutral stop.
3. At low command switch TX off. Measure time until motor output cuts and record wheel coast separately. Disconnect motor power immediately if drive persists. Reconnect at neutral; verify no unintended motion.
4. With motor supply disconnected check Horizon attitude against gentle tilt, hand-turn one wheel at a time and verify model side, IR response and display resets. Do not lift a powered drivetrain by hand.
5. Only after passing controlled checks try the [mode cases](cases.md). Record evidence, not just a pass label.

All acceptance criteria below are proposed, not measured. Keep wheels off the ground for motor tests and provide a physical power disconnect.

| ID | Test | Proposed pass criterion |
|---|---|---|
| B01 | Build RX and TX | Both compile with recorded board/core/library versions, no errors |
| B02 | Electrical inspection | Correct rail voltage, polarity, common ground, adequate rated current and motor voltage |
| B03 | Boot and neutral | No unintended motor motion on power/reset or neutral |
| B04 | Motor direction | Both wheels match commanded direction and stop at neutral |
| B05 | Link loss | Record observed cutoff and restart behavior. Original 500 ms goal not guaranteed: RX uses 650 ms general (including RC), 300 ms for line modes, avoidance, Ghost, Settings, Horizon and Shape; Motion also checks 160 ms command age. These are stale thresholds, not measured mechanical stop times. |
| B06 | Packet rejection | Malformed or unexpected packets cannot initiate drive |
| B07 | ToF mapping | All 5 channels identify correct sensor and invalid readings trigger safe behavior |
| B08 | TFT | No clipping or wrong near-distance warning colors across all tested readings |
| B09 | Encoders | Both signs and wrap behavior correct over measured wheel rotations |
| B10 | SD | Ghost route saves and reloads after power cycle (/ghost0.bin or /ghost1.bin); missing SD does not compromise stopping |
| B11 | Autonomous | Controlled low-speed obstacle tests with physical stop available; no contact |

Record firmware commit, test date, hardware revision, equipment, measured result and evidence. Never mark a pass from documentation alone.

Repeat B11 with a single box, both wall sides and an enclosed corner. Record minimum clearance, side selection, stop reason and recovery. Check Line + Obstacle on both curve directions. Compare Ghost and Shape in indoor and bright conditions. Measure endpoint error. Repeat stop and link loss in joystick and tilt control. Verify the restored radar against five measured ranges and all IR states.
