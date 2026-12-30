#include "store.h"
#include <Preferences.h>
#include <cJSON.h>
static Preferences p;
void storeLoad(Settings &s) {
  p.begin("xivix", true);
  s.robotId = p.getString("id", ""); s.mqttUri = p.getString("uri", ""); s.mqttUser = p.getString("user", "");
  s.mqttPass = p.getString("pass", ""); s.caPem = p.getString("ca", ""); s.apiBase = p.getString("api", "");
  p.end();
}
void storeSave(const Settings &s) {
  p.begin("xivix", false);
  p.putString("id", s.robotId); p.putString("uri", s.mqttUri); p.putString("user", s.mqttUser);
  p.putString("pass", s.mqttPass); p.putString("ca", s.caPem); p.putString("api", s.apiBase);
  p.end();
}
void storeErase() { p.begin("xivix", false); p.clear(); p.end(); }
bool storeApplyJson(Settings &s, const char *json) {
  cJSON *j = cJSON_Parse(json);
  if (!j) return false;
  auto get = [&](const char *k, String &out) { cJSON *v = cJSON_GetObjectItem(j, k); if (cJSON_IsString(v)) out = v->valuestring; };
  get("robot_id", s.robotId); get("mqtt_uri", s.mqttUri); get("mqtt_user", s.mqttUser); get("mqtt_password", s.mqttPass); get("ca_pem", s.caPem); get("api_base", s.apiBase);
  cJSON_Delete(j);
  // refuse plaintext brokers: credentials and commands only ever travel over TLS
  if (!s.mqttUri.startsWith("mqtts://")) return false;
  return s.complete();
}
