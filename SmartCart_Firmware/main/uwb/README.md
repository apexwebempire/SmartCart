# UWB ranging integration

SmartCart now includes Bruno Randolf's `libdeca` TWR library under its upstream LGPL-3.0 license. The upstream license is kept in `components/libdeca/LICENSE.txt`.

The firmware initializes each detected robot radio as a TWR responder. Anchor 1 uses PAN ID `0xDECA` and short address `0x0001`; anchor 2 uses the same PAN and short address `0x0002`. Both use a 2000 us TWR processing delay and the imported PHY helper's channel 9 configuration. The wearable tag must use matching PHY settings and a unique short address, such as `0x0003`, and initiate a separate ranging exchange to each anchor address.

Successful measurements are logged in centimeters, retained per anchor, and exposed through `GET /api/uwb` with each anchor's enabled state, source address, sequence number, and reading age. The dashboard shows both anchor slots, the tag-position estimate when available, and distinguishes an unconfigured anchor from one that is enabled but has not received a range. Antenna delay still needs calibration against the assembled BU03 hardware.

When both anchors have recent measurements from the same tag, `/api/uwb` also returns a simple position estimate. It uses the planned 20 cm antenna-centre baseline, accepts pairs no more than 500 ms apart, and rejects a pair if the newer reading is over 1 second old or its geometry is inconsistent. The lateral sign is positive toward the right anchor; forward distance is positive in front of the baseline. These are initial software limits and require tuning after measuring actual tag update timing and anchor spacing. This estimate is informational and does not drive the motors.

The ESP-IDF port has two SPI device handles and probe contexts, with CS GPIO22 and IRQ GPIO35 reserved for anchor 2. The cart pulses GPIO12 high to assert both BU03 resets through the schematic's 2N7002, then drives it low to release them. libdeca keeps independent MAC buffers/callbacks and TWR exchange state per radio. If anchor 2 is detected, startup configures its PHY and MAC, installs its IRQ route, and starts it as a responder. If anchor 2 is absent or setup fails, anchor 1 continues operating. The radio initialization and IRQ behavior still need validation with the assembled hardware; the firmware build alone cannot confirm wiring, antenna delay, or ranging accuracy.

The cart firmware, two-anchor responder startup, position estimator, and dashboard API have compiled successfully. Anchor hardware operation and measured ranging accuracy have not yet been tested.
