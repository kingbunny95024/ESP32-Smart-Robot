# ESP-NOW v2

Compare both Packet.h files before mixing builds. Packed ESP32 native fields match in order and width; some byte fields are grouped differently in source. Magic 0x51C3, version 2. Compile-time checks enforce sizes and key byte offsets:

| Direction | Type | Bytes | Offsets |
|---|---|---:|---|
| Controller to robot | TxPacket | 26 | buttons 7, tuneP_LF 8, seq 18 |
| Robot to controller | RxPacket | 43 | distanceMm 9, irBits 19, ghostX 21, lapState 34, uptimeMs 39 |

Peer channel 0 uses the current radio channel: match both devices. TX expects the configured robot MAC. RX selects the first valid sender; this is not authentication. Test in isolation. Verify stop on command loss for each mode, including motion control, before floor tests. Layout checks do not prove radio operation.

All nine shared *Protocol.h files compared byte-for-byte equal in the review copy. The Packet.h headers are not text-identical. Repeat the layout comparison when changing either endpoint.
