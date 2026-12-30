#include <Arduino.h>
// XIVIX Brain, ESP32-S3: provisioning, cloud link, voice and camera. Motion safety lives on the STM32.
#include <WiFi.h>
#include <WiFiProv.h>
#include "config.h"
#include "store.h"
#include "link.h"
#include "cloud.h"
#include "voice.h"
#include "camera.h"
static Settings S; static bool started; static char pop[9];

// The one-time setup PIN is random per robot, stored on first boot and printed on the serial log for the label.
#include <Preferences.h>
static void setupPin() {
  Preferences p; p.begin("xivix-pin", false); String v = p.getString("pop", "");
  if (v.length() != 8) { snprintf(pop, sizeof pop, "%08lu", (unsigned long)(esp_random() % 100000000UL)); p.putString("pop", pop); } else strlcpy(pop, v.c_str(), sizeof pop);
  p.end();
}
static esp_err_t onConfig(uint32_t, const uint8_t *in, ssize_t len, uint8_t **out, ssize_t *outLen, void *) {
  String j; j.concat((const char *)in, len); Settings n = S; bool ok = storeApplyJson(n, j.c_str()); if (ok) { S = n; storeSave(S); }
  *out = (uint8_t *)strdup(ok ? "{\"ok\":true}" : "{\"ok\":false}"); *outLen = strlen((char *)*out); return ESP_OK;
}
static void onNet(arduino_event_t *e) {
  if (e->event_id == ARDUINO_EVENT_PROV_INIT) network_prov_mgr_endpoint_create("xivix-config");
  else if (e->event_id == ARDUINO_EVENT_PROV_START) network_prov_mgr_endpoint_register("xivix-config", onConfig, nullptr);
}
static void netTask(void *) { for (;;) { linkPoll(); if (started) cloudLoop(); delay(5); } }

void setup() {
  Serial.begin(115200); pinMode(PIN_LED, OUTPUT); pinMode(PIN_BOOT, INPUT_PULLUP);
  linkBegin(); storeLoad(S); setupPin();
  char name[20]; uint64_t mac = ESP.getEfuseMac(); snprintf(name, sizeof name, "XIVIX-%02X%02X%02X", (uint8_t)(mac >> 24), (uint8_t)(mac >> 32), (uint8_t)(mac >> 40));
  WiFi.onEvent(onNet);
  WiFiProv.beginProvision(NETWORK_PROV_SCHEME_BLE, NETWORK_PROV_SCHEME_HANDLER_FREE_BTDM, NETWORK_PROV_SECURITY_1, pop, name);
  Serial.printf("XIVIX %s, setup name %s, setup PIN %s\n", FW_VERSION, name, pop);
  voiceBegin(); if (!cameraBegin()) Serial.println("no camera");
  xTaskCreatePinnedToCore(netTask, "net", 12288, nullptr, 3, nullptr, 0);
}
void loop() {
  if (!started && WiFi.status() == WL_CONNECTED && S.complete()) { cloudBegin(S); started = true; }
  digitalWrite(PIN_LED, cloudOnline() ? LOW : ((millis() / (WiFi.status() == WL_CONNECTED ? 200 : 800)) & 1));
  static uint32_t held;                              // hold BOOT for 8 s: forget Wi-Fi and cloud settings
  if (digitalRead(PIN_BOOT) == LOW) { if (!held) held = millis(); if (millis() - held > 8000) { storeErase(); network_prov_mgr_reset_wifi_provisioning(); ESP.restart(); } } else held = 0;
  delay(20);
}
