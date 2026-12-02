# SmartCart ESP32 BLE UWB setup service

This ESP-IDF component advertises the SmartCart BLE OOB service used by the Android setup app.

- Service UUID: `7b2e0001-7c4a-4f2d-9b1a-6d4f53434152`
- Write characteristic UUID: `7b2e0002-7c4a-4f2d-9b1a-6d4f53434152`

The current JSON setup packet contains:

```json
{"phone_address":"50:33","anchor_address":"0001","channel":9,"preamble_index":9,"session_id":1396912385,"config_type":1,"session_key_info":"0000010203040506"}
```

The Android API defines `session_key_info` for STATIC STS as an 8-byte value: a two-byte vendor ID followed by a six-byte STATIC_STS_IV. The app currently sends lab-only placeholder values for the session ID and those eight bytes. They are for validating BLE packet flow only and are not validated interoperability or production security settings.

The ESP32 validates and stores the values in RAM. The application passes channel and preamble index to the DW3000 driver and reads back CHAN_CTRL to verify the configured channel, TX/RX preamble code, and SFD. For this staging check, STS stays off and the radio is not put into RX or TX. No ranging or distance result is produced. Session ID, addresses, and STS input are retained but are not yet applied to a FiRa session.

This BLE write is currently unauthenticated. Add bonding/encryption and authorization before using it for a live session.
