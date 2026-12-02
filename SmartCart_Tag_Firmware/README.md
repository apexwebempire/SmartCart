# SmartCart wearable tag firmware

This separate ESP-IDF project uses the shared `libdeca` and DW3000 driver from `SmartCart_Firmware/components`. It configures the wearable tag as PAN `0xDECA`, short address `0x0003`, and alternates two-way ranging requests to robot anchors `0x0001` and `0x0002`.

The tag SPI, IRQ, and reset pins follow the project handoff: SCK GPIO18, MISO GPIO19, MOSI GPIO23, CS GPIO21, IRQ GPIO34, and RSTN GPIO25. Firmware asserts reset low and releases it through GPIO open-drain mode with internal pulls disabled. It does not call the driver's push-pull reset helper or add an external pull-up.

Build this project from its own directory after activating ESP-IDF:

```bat
idf.py build
```

The cart and tag use the same PAN, PHY configuration, and TWR processing delay. This project builds successfully but has not been tested with connected hardware. Do not flash until the tag wiring and regulated 3.3 V supply have been checked.
