// Bike Speedometer
// Shows speed from a CYCPLUS BLE speed/cadence sensor on a Waveshare
// ESP32-S3 1.85" round display.

#include <Arduino.h>

#include "csc_sensor.h"
#include "display.h"

constexpr uint32_t FRAME_INTERVAL_MS = 50;  // 20 fps

void setup() {
  Serial.begin(115200);
  // Native USB re-enumerates on reset; give the serial monitor up to 3 s to
  // reconnect so boot messages aren't lost.
  while (!Serial && millis() < 3000) delay(10);
  Serial.println("\nBike Speedometer starting");

  if (!Display::begin()) {
    Serial.println("Display failed to start; continuing so BLE can be debugged over serial");
  }
  CscSensor::begin();
}

void loop() {
  static uint32_t lastFrame = 0;
  static uint32_t lastLog = 0;

  CscSensor::loop();

  const uint32_t now = millis();
  if (now - lastFrame >= FRAME_INTERVAL_MS) {
    lastFrame = now;
    SensorData d = CscSensor::read();
    Display::render(d);

    if (d.state == SensorState::Connected && now - lastLog >= 1000) {
      lastLog = now;
      Serial.printf("speed %.1f km/h  cadence %.0f rpm  dist %.2f km\n", d.speedKph,
                    d.cadenceRpm, d.distanceKm);
    } else if (d.state != SensorState::Connected && now - lastLog >= 2000) {
      lastLog = now;
      Serial.printf("[%lus] %s | panel %s\n", now / 1000,
                    d.state == SensorState::Scanning ? "scanning for sensor" : "connecting",
                    Display::panelInfo());
    }
  }
  delay(5);
}
