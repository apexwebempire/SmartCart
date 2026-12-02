# SmartCart UWB integration

## Purpose and current result

This document records the port of the owner's Samsung/Android-tested FiRa responder firmware into the SmartCart ESP-IDF project. The reference firmware remains a reference; the cart compiles the selected DW3000, HAL and FiRa scheduler sources as part of `main` and connects them to the existing BLE setup service, dashboard and SD logger.

The ESP-IDF 5.5.6 build succeeds for the classic ESP32 target. This verifies compilation and linking only. The cart has not yet been flashed or tested against the Samsung phone with this integration, so live interoperability and distance accuracy are not yet established. The reference test notes report ranging but also document distance calibration error; readings must be checked against measured distances before being used for cart behavior. No synthetic UWB readings are generated.

## Reference-to-cart comparison

| Area | Working reference firmware | SmartCart integration |
|---|---|---|
| Radio / protocol | Ai-Thinker BU03 / DW3000 with FiRa DS-TWR responder and Static STS | Same reference driver, FiRa MAC, radio initialization and scheduler sources are built into the cart |
| Android setup | Reference receives the Android session parameters out of band | Existing SmartCart BLE service accepts JSON setup and supplies the phone address, anchor address, channel, preamble, session ID, config type and 8-byte Static STS session info |
| Session role | FiRa responder/controllee | Cart starts the responder only after valid BLE setup arrives; BLE disconnect invalidates setup and stops the session |
| PHY | Reference's tested channel/preamble options | Cart applies the received channel/preamble; currently rejects channels other than 9. The received preamble is applied, with only indices supported by the radio code accepted |
| SPI / pins | Reference uses its own SPI setup and asserts SD-CS GPIO15 during bring-up | Cart uses SPI2_HOST and its shared SPI bus manager. SD owns GPIO15 as CS; the UWB port must leave it alone. BU03 CS=21, IRQ=34, reset control=12, SCLK=18, MISO=19, MOSI=23 |
| Startup / reset | Reference Strategy 4 reset followed by SPI soft reset, then PLL/RF bring-up | Cart calls the same radio initialization path (Strategy 4) from a dedicated Core 1 task after shared SPI is available |
| Results | Reference reports FiRa round events and distance | Only scheduler-produced real results are sent to the dashboard and appended to the SD log; status exposes readiness, ranging state and last valid distance |
| Motors | Reference does not control cart motors | Motor outputs remain stopped at boot; UWB distance does not command motors |

## Android BLE contract

The app and cart use the existing service UUID `7b2e0001-7c4a-4f2d-9b1a-6d4f53434152` and characteristic UUID `7b2e0002-7c4a-4f2d-9b1a-6d4f53434152`. Setup JSON contains:

- `phone_address`: two-byte UWB address formatted `AA:BB`
- `anchor_address`: the cart's two-byte UWB address, currently `0001`
- `channel`, `preamble_index`, `session_id`
- `config_type`: currently unicast DS-TWR (`1`)
- `session_key_info`: eight bytes encoded as hex, parsed as the two-byte vendor ID followed by the six-byte Static STS IV

These values are passed to the reference FiRa session builder. The implementation does not log or persist the STS bytes. Address byte order is converted for the FiRa short-address value; this still needs confirmation on-air with the Samsung app during the first cart test.

## Shared-bus and electrical notes

- Keep the SD card wired and initialized as before. SD-CS is GPIO15; the DW3000 HAL does not configure or toggle GPIO15.
- SD and BU03 share SPI2 through the cart's SPI bus manager, which serializes transactions. Keep BU03 CS high while idle and SD-CS high during UWB transactions (the SPI driver controls each device's own CS).
- GPIO12 drives the existing reset MOSFET; radio initialization uses the tested Strategy 4 pulse/soft-reset path. Do not wire GPIO12 directly to a 3.3 V reset source in a way that bypasses the existing transistor arrangement.
- Keep the motor power supply disconnected and wheels raised for the first UWB session. UWB ranging does not enable the motor test.

## First validation procedure

1. Leave motor supply disconnected. Confirm BU03, SD, common ground, and the existing reset circuit are connected as before.
2. Flash and monitor the cart build. Confirm the usual boot, sensors, SD and BLE initialization continue, then look for `BU03 ready (DEV_ID=0xDECA0302)` (or the board's valid DW3000 device ID) and `waiting for Android setup over SmartCart BLE`.
3. On the Samsung app, run **Check UWB**, then **Find SmartCart**, then **Start live UWB test**. A BLE setup receipt alone means only that configuration arrived; it is not proof that ranging succeeded.
4. Check the serial log for the responder session start, valid STS / poll-response-final-report events, and a scheduler-produced distance. Use `uwb-status` to inspect radio/ranging state and the last real distance. Confirm the dashboard `/api/status` reports the same state.
5. Compare several reported distances with a tape measure at fixed separations. Record raw error and repeatability. Do not use the output for navigation or motor control until it meets an agreed calibration and safety threshold.
6. Stop the phone session or disconnect BLE; confirm the responder is stopped and the displayed last distance is no longer treated as a current measurement.

If the device ID is missing, solve power/reset/SPI first; if the device ID is correct but no ranging events appear, capture the full phone and serial logs before changing STS or timing parameters. Do not guess keys or report fake distance values.

### First Samsung cart run and timing recovery

The first captured Samsung run received the RCM every round, and the second diagnostic round detected the Poll at `1999 us` with STS quality `62`. This confirms the phone-to-BU03 RF path and the Poll STS are working. The normal delayed-RX arm then failed on every later round with `POLL RX late`; the summary showed zero polls accepted and zero reports sent, so there was no distance result. The failure was in the ESP32 responder's timing path, not evidence of a wrong key.

The responder now falls back to an immediate receive window when a Samsung Poll's delayed receive arm has already missed its start deadline. This should allow it to catch the near-future Poll while preserving the later FiRa schedule. The change compiles, but needs a new phone/BU03 run to confirm whether it catches the Poll and progresses through response, final, and report.

## Build and limits

- Toolchain: ESP-IDF v5.5.6, C and C++ sources, target `esp32` (ESP32-WROOM-32).
- Build command: `idf.py build` from the SmartCart project directory with the ESP-IDF 5.5.6 environment active.
- Result: success. `smartcart_1_anchor.bin` size `0x13EF90`; app partition `0x200000`; `0xC1070` bytes (38%) remain.
- No flash or physical test was performed during this integration.
- Channel 9 is currently the only accepted channel. This is intentional until the app's actual channel and radio PHY behavior are confirmed together.
- Reference performance notes document distance calibration error and intermittent measurement reports. Accurate distance, long-run stability, Samsung/Android end-to-end behavior, and dashboard freshness after session loss remain hardware-validation items.
- BU03 ranging is not connected to motor commands. Keep that boundary until the measurement path is proven and a separate motion-control safety design is reviewed.

## Files added or updated

New directory `main/uwb_fira/` contains the cart adapter plus copied reference modules:

- `smartcart_uwb_service.cpp`, `smartcart_uwb_service.h`
- `dw3000/`: `dw3000_device_api.cpp`, `dw3000_device_api.h`, `dw3000_regs.h`, `dw3000_types.h`, `dw3000_vals.h`, `dw3000_version.h`
- `fira_mac/`: `ds_twr_math.cpp/.h`, `fira_frames.cpp/.h`, `fira_scheduler.cpp/.h`, `fira_sts.cpp/.h`, `uwb_radio_init.cpp/.h`
- `hal/`: `dw3000_board_config.h`, `dw3000_irq.cpp/.h`, `dw3000_port.cpp/.h`, `dw3000_uart.cpp/.h`, `dw3000.h`

Existing cart files updated:

- `CMakeLists.txt`, `main/CMakeLists.txt`, `sdkconfig.defaults`
- `main/main.c`
- `main/drivers/spi_bus_manager.h`, `main/drivers/wifi_dashboard.c`, `main/drivers/wifi_dashboard.h`, `main/drivers/sd_logger.c`, `main/drivers/sd_logger.h`
- `components/smartcart_ble_oob/smartcart_ble_oob.c`, `components/smartcart_ble_oob/include/smartcart_ble_oob.h`
- `sdkconfig` may be updated by ESP-IDF while reconciling the removed old-driver Kconfig options.

The former `components/dw3000-decadriver-source/` and probe files remain in the cart tree as unused source; CMake excludes the duplicate legacy component and no longer compiles the probe. The old `SmartCart_Firmware` folder was not modified.
