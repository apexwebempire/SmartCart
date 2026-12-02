# SmartCart: UWB-Based Autonomous Shopping Cart with TinyML

Final-year project, Department of Electrical and Electronic Engineering, University of Ibadan.
Author: Babarinde Damilola Samuel.

SmartCart is a prototype shopping cart that follows its shopper using Ultra-Wideband (UWB) ranging
with the shopper's smartphone, avoids obstacles with ultrasonic sensors, and identifies products with
a barcode scanner and a local product catalogue shown on a browser dashboard.

## Repository layout

| Folder | What it is |
|---|---|
| `SmartCart_1_anchor/` | **Current cart firmware** (ESP-IDF 5.5.6, ESP32). One Ai-Thinker BU03 (DW3000) runs as a FiRa DS-TWR responder; the phone sets up the session over BLE and sends its angle and compass heading. Includes the rule-based follow controller, sensors, motors, barcode, SD logging and Wi-Fi dashboard. |
| `SmartCart_1_anchor/test/` | PC simulation and scenario tests of the follow logic. |
| `SmartCart_1_anchor/tinyml/` | TinyML Level 1 (offline, simulated data): data generator, training scripts and results. |
| `android_app/` | Android app (Kotlin, Jetpack UWB `androidx.core.uwb` 1.0.0-alpha08). The phone is the FiRa controller/initiator. |
| `SmartCart_Firmware/` | First design: cart firmware with two BU03 anchors (kept for reference). |
| `SmartCart_Tag_Firmware/` | First design: wearable BU03 tag firmware (kept for reference). |

## Current design in brief

1. The Android app connects to the cart over BLE (service `CD170001`), reads the cart's UWB address and writes the session configuration.
2. Phone and cart range with FiRa unicast DS-TWR (channel 9, preamble 10, static STS); the cart computes the distance and reports it back.
3. The phone measures the cart's angle of arrival and sends azimuth, elevation and compass heading (Phone Pose, `CD170005`).
4. The follow controller (`main/follow/`) sets speed from the distance gap and steers by proportional navigation on the bearing rate (ANGLE mode) or by extremum seeking on the distance trend (SEEK mode). The front ultrasonic sensor stops the cart below 40 cm.

## Building

Cart firmware (from `SmartCart_1_anchor/`, with ESP-IDF 5.5.6 activated):

```
idf.py build flash monitor
```

Android app: open `android_app/` in Android Studio and run on a UWB-capable phone.

Follow-logic tests (on a PC, from `SmartCart_1_anchor/test/`):

```
gcc -std=c11 -O2 -Wall -Wextra -I../main/follow follow_logic_test.c ../main/follow/follow_logic.c -lm -o flt && ./flt
```

TinyML (from `SmartCart_1_anchor/tinyml/`): see `tinyml/README.md`.

## Third-party code

- `components/dw3000-decadriver-source/`: Qorvo DW3000 driver, under its own licence (see `LICENSES/` in that folder).
- `SmartCart_Firmware/components/libdeca/`: libdeca TWR library, LGPL-3.0.

## Status

Ranging between the cart and a Samsung Galaxy S24 Ultra works (98 of 100 rounds in testing). Distance and angle accuracy, on-cart following trials and on-device TinyML are still to be measured. See the project report for details.
