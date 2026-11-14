# Bike Speedometer

Shows live speed from a **CYCPLUS BLE speed/cadence sensor** on a **Waveshare ESP32-S3 1.85" round display** (ST77916, 360×360).

## Hardware
- Waveshare ESP32-S3 1.85" round LCD board (16 MB flash, 8 MB PSRAM)
- CYCPLUS speed/cadence sensor (Bluetooth Cycling Speed and Cadence profile, service `0x1816`)
  - Mount it on the **wheel hub** in **speed mode** to get speed. In cadence mode (on the crank) the display shows RPM instead.

## Build / flash (PlatformIO)
```
pio run -t upload
pio device monitor
```

## Configuration
Edit [include/config.h](include/config.h):
- `WHEEL_CIRCUMFERENCE_MM`: set this for your tire or the speed will be wrong
- `USE_METRIC`: km/h or mph
- `SENSOR_NAME_FILTER`: pin to one specific sensor if several are nearby
- Display pins, in case your board revision is different

## How it works
- `src/csc_sensor.cpp`: NimBLE client. Scans for service `0x1816`, subscribes to CSC Measurement (`0x2A5B`), turns the wheel revolution count and event time (1/1024 s) into speed, and reconnects automatically.
- `src/display.cpp`: Arduino_GFX ST77916 QSPI driver with a full-frame PSRAM canvas, so redraws don't flicker. The panel reset goes through the TCA9554 I/O expander.
- `src/main.cpp`: redraws the screen at 10 fps.
