# Reproduction cases

Local issue drafts, not posted issues. Historical observations are not confirmed regressions on the public pair. Use the [mode report](../.github/ISSUE_TEMPLATE/mode.md). Complete the [bench checks](test_plan.md) before any low-speed floor test in a clear controlled area with a reachable disconnect. Stop on unexpected motion. Record revision and repeat count.

| ID / issue title | Reproduction | Expected and evidence |
|---|---|---|
| A1 Immediate PATH BLOCKED | At minimum speed approach a soft box head-on, then repeat beside each wall. | Avoid if a clear exit exists; stop if trapped. Capture five ranges and elapsed time to distinguish immediate stop from turn timeout. |
| A2 Lost track after bypass | Run the same marked left and right curves first clear, then with a soft obstacle on each curve. | Log bypass side, distance to line reacquisition and any stop. Check left curve/left bypass and mirrored right case. |
| A3 Bright-light false stop | Compare Sensor Test ranges in shade and bright hall at fixed distances. Repeat a short Shape and Ghost return only after sensor checks. | Record raw status, lighting and any FRONT SENSOR WAIT or OBSTACLE STOP; distinguish actual near objects from invalid data. Never defeat stops. |
| A4 Ghost route persistence | Save a short route, wait for save completion, power down, restart and load. Check with card absent on a separate boot. | Compare route length and endpoints; record missing-card behavior. No unintended start. |
| A5 Motion control interruption | Wheels raised, level and arm at neutral. Apply controlled gentle tilts, return to neutral and stop. | Record disarm reason, tilt and link state if slight motion interrupts control. Confirm neutral and stop before further tests. |
| A6 RC link timeout | Wheels raised, command low speed, power off TX, observe stop and reconnect at neutral. | Record command age if available, output cutoff and wheel coast separately. Flag continued drive or automatic motion on reconnect. |
