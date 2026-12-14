# ESP-NOW protocol — design proposal

No recovered latest packet definitions yet. Do not flash this design as if compatible with existing firmware.

Proposed fields: protocol version, message type, sequence counter, requested mode, normalized drive/steering command, arm/stop flag. Return telemetry: last accepted sequence, mode, five ToF readings with validity flags, link status, and available sensor fields. Represent missing battery measurements as unavailable.

Use fixed-width types, explicitly specified serialization and consistent length checks on both endpoints. Reject unexpected peer addresses, unsupported versions, invalid lengths and out-of-range commands. Store peer configuration locally; never publish private device configuration. ESP-NOW link setup, channel and encryption policy require validation.

Candidate failsafe target: stop motor drive within 500 ms after the last valid command; start disabled, require deliberate re-arm after loss. Validate on bench before ground testing. Never rely on wireless stopping as the sole physical safety measure.
