# Ultrasonic sensor firmware

## Wiring from the supplied schematics

| Sensor | ESP32 Echo input | MCP23017 Trigger output |
| --- | --- | --- |
| Front (US1) | GPIO36 | GPA1 |
| Left (US2) | GPIO39 | GPA2 |
| Right (US3) | GPIO13 | GPA3 |

The schematics show a 10 kΩ series resistor and 20 kΩ resistor to ground on each Echo line. The MCP23017 address is `0x20` with A0, A1, and A2 grounded.

## Firmware API

Include `hcsr04.h`. Initialize the MCP23017 first, then call `hcsr04_init()`. Call `hcsr04_read_cm()` with `HCSR04_FRONT`, `HCSR04_LEFT`, or `HCSR04_RIGHT`; the output parameter receives the distance in centimeters. A timeout or other sensor/I2C failure is returned as an `esp_err_t`.

The driver serializes reads and enforces at least 60 ms between trigger pulses to reduce acoustic cross-talk. Echo transitions are waited on with a 30 ms timeout. The system monitor logs readings, and `GET /api/sensors` exposes the current on-demand readings as JSON numbers or `null` for failed sensors. The Wi-Fi dashboard refreshes this endpoint every five seconds.

## Current scope

These readings are for monitoring and display only. They do not yet change motor behavior. The schematic mapping has been checked against the supplied images; the physical board and voltage levels have not been measured in this work session.
