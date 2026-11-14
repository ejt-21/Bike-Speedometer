#pragma once

// ---------------------------------------------------------------------------
// Rider settings
// ---------------------------------------------------------------------------

// Wheel circumference in millimetres. Measure your wheel or use a tire chart:
//   700x23c = 2096, 700x25c = 2105, 700x28c = 2136, 700x32c = 2155,
//   29x2.2  = 2326, 27.5x2.25 = 2180, 26x2.0 = 2055
#define WHEEL_CIRCUMFERENCE_MM 2105

// true = km/h, false = mph
#define USE_METRIC false

// Full-scale value of the arc gauge (in the selected unit).
#define GAUGE_MAX_SPEED 50.0f

// If no new wheel revolution arrives for this long, speed drops to 0.
#define SPEED_TIMEOUT_MS 3000

// Only connect to a sensor whose advertised name contains this
// string (CYCPLUS S3 in speed mode). Leave empty to connect to the first device
// advertising the Cycling Speed and Cadence service.
#define SENSOR_NAME_FILTER "CYCPLUS"

// Log every BLE advertisement seen while scanning (for troubleshooting).
#define BLE_DEBUG_SCAN 0

// Log every CSC notification (timing + raw counters) for troubleshooting.
#define CSC_DEBUG 0

// ---------------------------------------------------------------------------
// Waveshare ESP32-S3 1.85" round display (ST77916, 360x360, QSPI)
// Pin map matches ESP32_Display_Panel's BOARD_WAVESHARE_ESP32_S3_TOUCH_LCD_1_85.
// ---------------------------------------------------------------------------
// Show a 4-second colour test pattern at boot (set to 0 once the display works).
#define DISPLAY_SELF_TEST 0

// Backlight brightness, 0-100 (Waveshare demo default is 50).
#define BACKLIGHT_PERCENT 50

#define LCD_WIDTH  360
#define LCD_HEIGHT 360

#define LCD_QSPI_CS   21
#define LCD_QSPI_SCK  40
#define LCD_QSPI_D0   46
#define LCD_QSPI_D1   45
#define LCD_QSPI_D2   42
#define LCD_QSPI_D3   41
#define LCD_TE        18
#define LCD_BACKLIGHT 5

// LCD reset is wired through a TCA9554 I/O expander on the I2C bus.
#define I2C_SDA 11
#define I2C_SCL 10
#define TCA9554_ADDR      0x20
#define TCA9554_LCD_RST_BIT 1   // EXIO2
#define TCA9554_TP_RST_BIT  0   // EXIO1 (touch reset)
