// Device settings in NVS. Nothing secret is compiled into the firmware.
#pragma once
#include <Arduino.h>
struct Settings {
  String robotId, mqttUri, mqttUser, mqttPass, caPem, apiBase;
  bool complete() const { return robotId.length() && mqttUri.length(); }
};
void storeLoad(Settings &s);
void storeSave(const Settings &s);
void storeErase();
// CA bundle, claim code and API address arrive as one JSON document during BLE setup; true if it was valid.
bool storeApplyJson(Settings &s, const char *json);
