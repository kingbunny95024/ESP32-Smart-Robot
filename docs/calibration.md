# Calibration

Historical five-way ADC readings (10k pull-up):

| Action | Observed ADC range |
|---|---|
| Up | 2236–2283 |
| Down | 198–208 |
| Left | 2766–2774 |
| Right | 1535–1582 |
| OK | 3151–3167 |

Re-measure idle value and each direction after assembly. Use non-overlapping thresholds, debounce, and an explicit no-button state. Record joystick endpoints and center, apply deadband, verify neutral never causes motion. Calibrate battery ADC against a multimeter at multiple voltages. Confirm ToF channel ordering and range using measured distances; verify invalid readings are handled safely. Verify encoder alignment, counts, wraparound and signs, then calibrate wheel diameter and track width. Calibrate MPU6050 on a stationary level surface. Record measured values rather than assuming defaults.

## Controller tilt

In Settings > TX IMU hold the controller still in its normal grip. Check that acceleration magnitude is near 1 g even when inverted. Run GYRO, then LEVEL. Verify near-zero pitch and roll and correct steering and throttle signs before arming. Do not compensate a zero accelerometer vector with tilt offsets.

Candidate TX Config.h uses X right/center/left 1456/1801/2170 and Y forward/center/back 1475/1828/2139. These are prototype values, not universal defaults. Check both endpoints on your unit before enabling drive.
