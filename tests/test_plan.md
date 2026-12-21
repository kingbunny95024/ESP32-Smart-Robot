# Proposed bench validation plan

All acceptance criteria below are proposed, not measured. Keep wheels off the ground for motor tests and provide a physical power disconnect.

| ID | Test | Proposed pass criterion |
|---|---|---|
| B01 | Build RX and TX | Both compile with recorded board/core/library versions, no errors |
| B02 | Electrical inspection | Correct rail voltage, polarity, common ground, adequate rated current and motor voltage |
| B03 | Boot and neutral | No unintended motor motion on power/reset or neutral |
| B04 | Motor direction | Both wheels match commanded direction and stop at neutral |
| B05 | Link loss | Drive disabled within 500 ms of last valid command; no unexpected restart |
| B06 | Packet rejection | Malformed or unexpected packets cannot initiate drive |
| B07 | ToF mapping | All 5 channels identify correct sensor and invalid readings trigger safe behavior |
| B08 | TFT | No clipping or wrong near-distance warning colors across all tested readings |
| B09 | Encoders | Both signs and wrap behavior correct over measured wheel rotations |
| B10 | SD | Ghost route saves and reloads after power cycle (/ghost0.bin or /ghost1.bin); missing SD does not compromise stopping |
| B11 | Autonomous | Controlled low-speed obstacle tests with physical stop available; no contact |

Record firmware commit, test date, hardware revision, equipment, measured result and evidence. Never mark a pass from documentation alone.

Repeat B11 with a single box, both wall sides and an enclosed corner. Record minimum clearance, side selection, stop reason and recovery. Check Line + Obstacle on both curve directions. Compare Ghost and Shape in indoor and bright conditions. Measure endpoint error. Repeat stop and link loss in joystick and tilt control. Verify the restored radar against five measured ranges and all IR states.
