#include "csc_sensor.h"

#include <NimBLEDevice.h>

#include "config.h"

namespace {

const NimBLEUUID CSC_SERVICE((uint16_t)0x1816);
const NimBLEUUID CSC_MEASUREMENT((uint16_t)0x2A5B);
const NimBLEUUID BATTERY_SERVICE((uint16_t)0x180F);
const NimBLEUUID BATTERY_LEVEL((uint16_t)0x2A19);

constexpr float WHEEL_M = WHEEL_CIRCUMFERENCE_MM / 1000.0f;

portMUX_TYPE dataMux = portMUX_INITIALIZER_UNLOCKED;
SensorData data = {SensorState::Scanning, false, false, 0, 0, 0, -1};

// Raw counters from the previous measurement (only touched in BLE callback
// context and while (re)connecting).
struct {
  bool wheelValid = false;
  uint32_t wheelRevs = 0;
  uint16_t wheelTime = 0;     // 1/1024 s
  uint32_t wheelChangedMs = 0;
  float wheelPeriodMs = 0;    // duration of one revolution at last measured speed
  float measuredKph = 0;      // speed from the last notification with new revs
  bool crankValid = false;
  uint16_t crankRevs = 0;
  uint16_t crankTime = 0;     // 1/1024 s
  uint32_t crankChangedMs = 0;
} prev;

NimBLEClient *client = nullptr;
volatile bool doConnect = false;
NimBLEAddress targetAddr;

void setState(SensorState s) {
  portENTER_CRITICAL(&dataMux);
  data.state = s;
  portEXIT_CRITICAL(&dataMux);
}

// --- CSC Measurement parsing ----------------------------------------------
// Flags bit0: wheel data present  -> uint32 cumulative revs, uint16 event time
// Flags bit1: crank data present  -> uint16 cumulative revs, uint16 event time
void onMeasurement(NimBLERemoteCharacteristic *, uint8_t *p, size_t len, bool) {
  if (len < 1) return;
  const uint8_t flags = p[0];
  size_t i = 1;
  const uint32_t now = millis();

  if ((flags & 0x01) && len >= i + 6) {
    uint32_t revs = p[i] | (p[i + 1] << 8) | (p[i + 2] << 16) | ((uint32_t)p[i + 3] << 24);
    uint16_t t = p[i + 4] | (p[i + 5] << 8);
    i += 6;

#if CSC_DEBUG
    static uint32_t lastNotifyMs = 0;
    Serial.printf("[CSC] +%4lums revs=%lu evt=%u\n", now - lastNotifyMs, revs, t);
    lastNotifyMs = now;
#endif

    if (prev.wheelValid) {
      uint32_t dRevs = revs - prev.wheelRevs;
      uint16_t dt = t - prev.wheelTime;  // wraps every 64 s, unsigned math handles it
      if (dRevs > 0 && dt > 0 && dRevs < 100) {
        float mps = dRevs * WHEEL_M / (dt / 1024.0f);
        prev.measuredKph = mps * 3.6f;
        prev.wheelPeriodMs = dt * 1000.0f / 1024.0f / dRevs;
        portENTER_CRITICAL(&dataMux);
        data.speedKph = prev.measuredKph;
        data.distanceKm += dRevs * WHEEL_M / 1000.0f;
        portEXIT_CRITICAL(&dataMux);
        prev.wheelChangedMs = now;
      }
    } else {
      prev.wheelChangedMs = now;
    }
    prev.wheelRevs = revs;
    prev.wheelTime = t;
    prev.wheelValid = true;
    portENTER_CRITICAL(&dataMux);
    data.hasSpeed = true;
    portEXIT_CRITICAL(&dataMux);
  }

  if ((flags & 0x02) && len >= i + 4) {
    uint16_t revs = p[i] | (p[i + 1] << 8);
    uint16_t t = p[i + 2] | (p[i + 3] << 8);

    if (prev.crankValid) {
      uint16_t dRevs = revs - prev.crankRevs;
      uint16_t dt = t - prev.crankTime;
      if (dRevs > 0 && dt > 0 && dRevs < 20) {
        portENTER_CRITICAL(&dataMux);
        data.cadenceRpm = dRevs * 60.0f * 1024.0f / dt;
        portEXIT_CRITICAL(&dataMux);
        prev.crankChangedMs = now;
      }
    } else {
      prev.crankChangedMs = now;
    }
    prev.crankRevs = revs;
    prev.crankTime = t;
    prev.crankValid = true;
    portENTER_CRITICAL(&dataMux);
    data.hasCadence = true;
    portEXIT_CRITICAL(&dataMux);
  }
}

// --- Scanning ---------------------------------------------------------------
class AdvCallbacks : public NimBLEAdvertisedDeviceCallbacks {
  void onResult(NimBLEAdvertisedDevice *dev) override {
#if BLE_DEBUG_SCAN
    {
      std::string uuids;
      for (int i = 0; i < dev->getServiceUUIDCount(); i++) {
        uuids += dev->getServiceUUID(i).toString() + " ";
      }
      Serial.printf("[SCAN] %s rssi=%d name='%s' services=[%s]\n",
                    dev->getAddress().toString().c_str(), dev->getRSSI(),
                    dev->getName().c_str(), uuids.c_str());
    }
#endif
    if (!dev->isAdvertisingService(CSC_SERVICE)) return;
    if (strlen(SENSOR_NAME_FILTER) > 0 &&
        dev->getName().find(SENSOR_NAME_FILTER) == std::string::npos) {
      return;
    }
    Serial.printf("[BLE] Found CSC sensor '%s' (%s)\n", dev->getName().c_str(),
                  dev->getAddress().toString().c_str());
    NimBLEDevice::getScan()->stop();
    targetAddr = dev->getAddress();
    doConnect = true;
  }
};

void startScan() {
  setState(SensorState::Scanning);
  Serial.println("[BLE] Scanning for speed/cadence sensor...");
  NimBLEDevice::getScan()->start(0, nullptr, false);  // scan until found
}

class ClientCallbacks : public NimBLEClientCallbacks {
  void onDisconnect(NimBLEClient *) override {
    Serial.println("[BLE] Sensor disconnected");
    portENTER_CRITICAL(&dataMux);
    data.speedKph = 0;
    data.cadenceRpm = 0;
    portEXIT_CRITICAL(&dataMux);
    startScan();
  }
};

ClientCallbacks clientCallbacks;

bool connectToSensor() {
  setState(SensorState::Connecting);
  if (!client) {
    client = NimBLEDevice::createClient();
    client->setClientCallbacks(&clientCallbacks, false);
    client->setConnectTimeout(10);
  }
  if (!client->connect(targetAddr)) {
    Serial.println("[BLE] Connect failed");
    return false;
  }

  NimBLERemoteService *svc = client->getService(CSC_SERVICE);
  NimBLERemoteCharacteristic *chr = svc ? svc->getCharacteristic(CSC_MEASUREMENT) : nullptr;
  if (!chr || !chr->canNotify()) {
    Serial.println("[BLE] CSC Measurement characteristic not found");
    client->disconnect();
    return false;
  }

  prev = {};
  portENTER_CRITICAL(&dataMux);
  data.hasSpeed = data.hasCadence = false;
  data.speedKph = data.cadenceRpm = 0;
  data.distanceKm = 0;
  data.batteryPct = -1;
  portEXIT_CRITICAL(&dataMux);

  if (!chr->subscribe(true, onMeasurement)) {
    Serial.println("[BLE] Subscribe failed");
    client->disconnect();
    return false;
  }

  if (NimBLERemoteService *bat = client->getService(BATTERY_SERVICE)) {
    if (NimBLERemoteCharacteristic *lvl = bat->getCharacteristic(BATTERY_LEVEL)) {
      if (lvl->canRead()) {
        int pct = lvl->readValue<uint8_t>();
        portENTER_CRITICAL(&dataMux);
        data.batteryPct = pct;
        portEXIT_CRITICAL(&dataMux);
        Serial.printf("[BLE] Sensor battery: %d%%\n", pct);
      }
    }
  }

  setState(SensorState::Connected);
  Serial.println("[BLE] Connected and subscribed");
  return true;
}

AdvCallbacks advCallbacks;

}  // namespace

namespace CscSensor {

void begin() {
  NimBLEDevice::init("BikeSpeedo");
  NimBLEScan *scan = NimBLEDevice::getScan();
  scan->setAdvertisedDeviceCallbacks(&advCallbacks, false);
  scan->setActiveScan(true);  // needed to receive the device name
  scan->setInterval(100);
  scan->setWindow(99);
  startScan();
}

void loop() {
  if (doConnect) {
    doConnect = false;
    if (!connectToSensor()) startScan();
  }

  // Sensors keep notifying with unchanged counters when the wheel slows or
  // stops. If no revolution has arrived for longer than the last one took,
  // the wheel can't be going faster than one circumference per elapsed time,
  // so cap the speed there (smooth slow-down), then zero it after a timeout.
  const uint32_t now = millis();
  portENTER_CRITICAL(&dataMux);
  if (prev.wheelValid && prev.measuredKph > 0) {
    const uint32_t elapsed = now - prev.wheelChangedMs;
    if (elapsed > SPEED_TIMEOUT_MS) {
      data.speedKph = 0;
    } else if (elapsed > prev.wheelPeriodMs) {
      data.speedKph = min(prev.measuredKph, WHEEL_M / (elapsed / 1000.0f) * 3.6f);
    }
  }
  if (prev.crankValid && now - prev.crankChangedMs > SPEED_TIMEOUT_MS) data.cadenceRpm = 0;
  portEXIT_CRITICAL(&dataMux);
}

SensorData read() {
  portENTER_CRITICAL(&dataMux);
  SensorData copy = data;
  portEXIT_CRITICAL(&dataMux);
  return copy;
}

}  // namespace CscSensor
