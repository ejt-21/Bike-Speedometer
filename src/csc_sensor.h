#pragma once
#include <Arduino.h>

// BLE client for a Cycling Speed and Cadence sensor (GATT service 0x1816),
// e.g. a CYCPLUS S3 speed/cadence sensor.

enum class SensorState { Scanning, Connecting, Connected };

struct SensorData {
  SensorState state;
  bool hasSpeed;      // sensor is reporting wheel data (speed mode)
  bool hasCadence;    // sensor is reporting crank data (cadence mode)
  float speedKph;
  float cadenceRpm;
  float distanceKm;   // since connection
  int batteryPct;     // -1 if unknown
};

namespace CscSensor {
void begin();
void loop();             // call from Arduino loop()
SensorData read();       // thread-safe snapshot
}
