#pragma once
#include "csc_sensor.h"

namespace Display {
bool begin();
void render(const SensorData &d);
const char *panelInfo();  // detected panel ID / init sequence, for logging
}
