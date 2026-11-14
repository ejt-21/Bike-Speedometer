#include "display.h"

#include <Arduino_GFX_Library.h>
#include <U8g2lib.h>  // fonts only
#include <Wire.h>
#include <driver/spi_master.h>

#include "config.h"
#include "waveshare_st77916_init.h"

namespace {

// Arduino_GFX's stock ST77916 init targets a different 360x360 panel
// (JC3636W518), so swap in Waveshare's vendor sequence for whichever glass
// revision is fitted.
const uint8_t *initOps = waveshare_st77916_init_v1;
size_t initOpsLen = sizeof(waveshare_st77916_init_v1);

class Waveshare_ST77916 : public Arduino_ST77916 {
 public:
  using Arduino_ST77916::Arduino_ST77916;

 protected:
  void tftInit() override {
    _bus->sendCommand(ST77916_SWRESET);  // hardware reset is done via TCA9554
    delay(ST77916_RST_DELAY);
    _bus->batchOperation(initOps, initOpsLen);
  }
};

// Read panel ID register 0x04 the same way Waveshare's demo does (QSPI read
// opcode 0x0B, single-line, 3 MHz). Must run before Arduino_GFX claims the bus.
bool readPanelId(uint8_t id[4]) {
  spi_bus_config_t buscfg = {};
  buscfg.mosi_io_num = LCD_QSPI_D0;
  buscfg.miso_io_num = LCD_QSPI_D1;
  buscfg.sclk_io_num = LCD_QSPI_SCK;
  buscfg.quadwp_io_num = LCD_QSPI_D2;
  buscfg.quadhd_io_num = LCD_QSPI_D3;
  buscfg.max_transfer_sz = 64;
  if (spi_bus_initialize(SPI2_HOST, &buscfg, SPI_DMA_DISABLED) != ESP_OK) return false;

  spi_device_interface_config_t devcfg = {};
  devcfg.command_bits = 8;
  devcfg.address_bits = 24;
  devcfg.mode = 0;
  devcfg.clock_speed_hz = 3 * 1000 * 1000;
  devcfg.spics_io_num = LCD_QSPI_CS;
  devcfg.queue_size = 1;
  devcfg.flags = SPI_DEVICE_HALFDUPLEX;
  spi_device_handle_t dev;
  bool ok = false;
  if (spi_bus_add_device(SPI2_HOST, &devcfg, &dev) == ESP_OK) {
    spi_transaction_t t = {};
    t.flags = SPI_TRANS_USE_RXDATA;
    t.cmd = 0x0B;
    t.addr = 0x04 << 8;
    t.rxlength = 32;
    ok = spi_device_polling_transmit(dev, &t) == ESP_OK;
    memcpy(id, t.rx_data, 4);
    spi_bus_remove_device(dev);
  }
  spi_bus_free(SPI2_HOST);
  return ok;
}

char panelInfoStr[48] = "unknown";

void selectInitSequence() {
  uint8_t id[4] = {0};
  if (!readPanelId(id)) {
    snprintf(panelInfoStr, sizeof(panelInfoStr), "ID read failed -> v1 init");
  } else {
    const bool v2 = id[0] == 0x00 && id[1] == 0x02 && id[2] == 0x7F && id[3] == 0x7F;
    if (v2) {
      initOps = waveshare_st77916_init_v2;
      initOpsLen = sizeof(waveshare_st77916_init_v2);
    }
    snprintf(panelInfoStr, sizeof(panelInfoStr), "ID %02X %02X %02X %02X -> %s init", id[0],
             id[1], id[2], id[3], v2 ? "v2" : "v1");
  }
  Serial.printf("[LCD] panel %s\n", panelInfoStr);
}

constexpr int16_t CX = LCD_WIDTH / 2;
constexpr int16_t CY = LCD_HEIGHT / 2;

// Colours (RGB565)
constexpr uint16_t COL_BG = 0x0000;
constexpr uint16_t COL_TEXT = 0xFFFF;
constexpr uint16_t COL_DIM = 0x7BEF;
constexpr uint16_t COL_TRACK = 0x022C;  // dim teal (near-black greys show panel artifacts)
constexpr uint16_t COL_ACCENT = 0x07FF;  // cyan
constexpr uint16_t COL_WARN = 0xFD20;    // orange

Arduino_DataBus *bus = new Arduino_ESP32QSPI(LCD_QSPI_CS, LCD_QSPI_SCK, LCD_QSPI_D0,
                                             LCD_QSPI_D1, LCD_QSPI_D2, LCD_QSPI_D3);
Arduino_GFX *panel = new Waveshare_ST77916(bus, GFX_NOT_DEFINED /* RST via TCA9554 */,
                                         0 /* rotation */, true /* IPS */, LCD_WIDTH, LCD_HEIGHT);
// Full-frame buffer (~253 KB, lands in PSRAM). We draw here, then push only
// the rows that changed to the panel, synced to its tearing-effect signal.
Arduino_Canvas *gfx = new Arduino_Canvas(LCD_WIDTH, LCD_HEIGHT, panel);
uint16_t *shown = nullptr;  // copy of what is currently on the panel

// Block until the panel starts a new refresh (TE rising edge), so our write
// races ahead of the scan line instead of crossing it. Times out after ~25 ms.
void waitForVsync() {
  uint32_t start = micros();
  while (digitalRead(LCD_TE) == HIGH && micros() - start < 25000) {}
  while (digitalRead(LCD_TE) == LOW && micros() - start < 25000) {}
}

// Push the band of rows that differ from what's on screen.
void present() {
  uint16_t *fb = gfx->getFramebuffer();
  const size_t rowBytes = LCD_WIDTH * sizeof(uint16_t);
  int16_t y0 = -1, y1 = -1;
  for (int16_t y = 0; y < LCD_HEIGHT; y++) {
    if (memcmp(fb + y * LCD_WIDTH, shown + y * LCD_WIDTH, rowBytes) != 0) {
      if (y0 < 0) y0 = y;
      y1 = y;
    }
  }
  if (y0 < 0) return;  // nothing changed

  const int16_t h = y1 - y0 + 1;
  waitForVsync();
  panel->draw16bitRGBBitmap(0, y0, fb + y0 * LCD_WIDTH, LCD_WIDTH, h);
  memcpy(shown + y0 * LCD_WIDTH, fb + y0 * LCD_WIDTH, h * rowBytes);
}

void tca9554Write(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(TCA9554_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

// Pulse the LCD (and touch) reset lines on the I/O expander.
void resetPanel() {
  Wire.begin(I2C_SDA, I2C_SCL);
  const uint8_t rstMask = (1 << TCA9554_LCD_RST_BIT) | (1 << TCA9554_TP_RST_BIT);
  tca9554Write(0x03, (uint8_t)~rstMask);  // config: reset pins as outputs
  tca9554Write(0x01, 0x00);               // drive low
  delay(20);
  tca9554Write(0x01, rstMask);            // release
  delay(120);
}

// Matches Waveshare's demo: 20 kHz, 10-bit PWM.
void setBacklight(uint8_t percent) {
  ledcSetup(0, 20000, 10);
  ledcAttachPin(LCD_BACKLIGHT, 0);
  ledcWrite(0, percent >= 100 ? 1023 : percent * 1023 / 100);
}

void drawCentered(const char *s, int16_t y, const uint8_t *font, uint16_t color) {
  int16_t x1, y1;
  uint16_t w, h;
  gfx->setFont(font);
  gfx->setTextColor(color);
  gfx->getTextBounds(s, 0, 0, &x1, &y1, &w, &h);
  gfx->setCursor(CX - (int16_t)w / 2 - x1, y);
  gfx->print(s);
}

// Speed arc runs clockwise from 135 deg (bottom-left) to 405 deg (bottom-right).
constexpr float ARC_START = 135.0f;
constexpr float ARC_SWEEP = 270.0f;

}  // namespace

namespace Display {

const char *panelInfo() { return panelInfoStr; }

bool begin() {
  resetPanel();
  selectInitSequence();
  if (!gfx->begin()) {
    Serial.println("[LCD] init failed");
    return false;
  }
  pinMode(LCD_TE, INPUT);  // TE output is enabled in the init sequence

  shown = (uint16_t *)ps_malloc(LCD_WIDTH * LCD_HEIGHT * sizeof(uint16_t));
  if (!shown) {
    Serial.println("[LCD] no PSRAM for shadow buffer");
    return false;
  }
  setBacklight(BACKLIGHT_PERCENT);

#if DISPLAY_SELF_TEST
  // Quadrants: red TL, green TR, blue BL, white BR; black cross; centred text
  // on a black box. Shows colour order, inversion, orientation and whether
  // text corrupts its background.
  gfx->fillRect(0, 0, CX, CY, 0xF800);
  gfx->fillRect(CX, 0, CX, CY, 0x07E0);
  gfx->fillRect(0, CY, CX, CY, 0x001F);
  gfx->fillRect(CX, CY, CX, CY, 0xFFFF);
  gfx->fillRect(CX - 2, 0, 4, LCD_HEIGHT, 0x0000);
  gfx->fillRect(0, CY - 2, LCD_WIDTH, 4, 0x0000);
  gfx->fillRect(CX - 110, CY - 40, 220, 80, 0x0000);
  drawCentered("TEST", CY + 15, u8g2_font_helvB24_tr, COL_WARN);
  gfx->flush();
  delay(4000);
#endif

  gfx->fillScreen(COL_BG);
  gfx->flush();
  memset(shown, 0, LCD_WIDTH * LCD_HEIGHT * sizeof(uint16_t));  // COL_BG == 0
  return true;
}

void render(const SensorData &d) {
  gfx->fillScreen(COL_BG);

  const float speed = USE_METRIC ? d.speedKph : d.speedKph * 0.621371f;
  const float dist = USE_METRIC ? d.distanceKm : d.distanceKm * 0.621371f;

  // Gauge track + fill
  gfx->fillArc(CX, CY, 176, 162, ARC_START, ARC_START + ARC_SWEEP, COL_TRACK);
  // Ease the arc toward the target so ~1 Hz sensor updates animate smoothly.
  static float frac = 0;
  const float target = constrain(speed / GAUGE_MAX_SPEED, 0.0f, 1.0f);
  frac += (target - frac) * 0.25f;
  if (fabsf(target - frac) < 0.002f) frac = target;
  if (frac > 0.005f) {
    gfx->fillArc(CX, CY, 176, 162, ARC_START, ARC_START + ARC_SWEEP * frac, COL_ACCENT);
  }

  char buf[32];
  switch (d.state) {
    case SensorState::Scanning:
      drawCentered("Searching", CY - 10, u8g2_font_helvB24_tr, COL_WARN);
      drawCentered("for sensor...", CY + 30, u8g2_font_helvB18_tr, COL_DIM);
      drawCentered("Spin the wheel to wake it", CY + 80, u8g2_font_helvR12_tr, COL_DIM);
      break;

    case SensorState::Connecting:
      drawCentered("Connecting...", CY + 10, u8g2_font_helvB24_tr, COL_WARN);
      break;

    case SensorState::Connected:
      if (d.hasSpeed || !d.hasCadence) {
        snprintf(buf, sizeof(buf), "%.1f", speed);
        drawCentered(buf, CY + 40, u8g2_font_logisoso92_tn, COL_TEXT);
        drawCentered(USE_METRIC ? "km/h" : "mph", CY + 80, u8g2_font_helvB18_tr, COL_DIM);
        snprintf(buf, sizeof(buf), "%.2f %s", dist, USE_METRIC ? "km" : "mi");
        drawCentered(buf, CY + 125, u8g2_font_helvB18_tr, COL_ACCENT);
      } else {
        // Sensor is in cadence mode
        snprintf(buf, sizeof(buf), "%.0f", d.cadenceRpm);
        drawCentered(buf, CY + 40, u8g2_font_logisoso92_tn, COL_TEXT);
        drawCentered("rpm", CY + 80, u8g2_font_helvB18_tr, COL_DIM);
        drawCentered("(sensor in cadence mode)", CY + 120, u8g2_font_helvR12_tr, COL_DIM);
      }
      if (d.batteryPct >= 0) {
        snprintf(buf, sizeof(buf), "BAT %d%%", d.batteryPct);
        drawCentered(buf, 70, u8g2_font_helvR12_tr, d.batteryPct < 20 ? COL_WARN : COL_DIM);
      }
      break;
  }

  if (shown) {
    present();
  } else {
    gfx->flush();
  }
}

}  // namespace Display
