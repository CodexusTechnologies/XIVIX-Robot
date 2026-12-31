#include "cloud.h"
#include "config.h"
#include "link.h"
#include <WiFi.h>
#include <HTTPClient.h>
#include <NetworkClientSecure.h>
#include <Update.h>
#include <mbedtls/sha256.h>
#include <mqtt_client.h>
#include <cJSON.h>
#include <time.h>
#include <atomic>
static Settings *S; static esp_mqtt_client_handle_t mq; static std::atomic<bool> up{false};
static String base; static QueueHandle_t inbox;
static const char *STATES[] = {"boot","calibrating","ready","rising","stand","walk","gesture","lowering","falling","fallen","fault","estop","jump","run","getup"};
static const char *JUMPS[] = {"jump","leap","turn180","turn360","backflip"};
#define N_STATES (sizeof STATES / sizeof *STATES)
static const char *GEST[] = {"wave","ayubowan","nod","shake","point","celebrate","squat","dance"};
bool cloudOnline() { return up; }
static int64_t epochMs() { struct timeval t; gettimeofday(&t, nullptr); return (int64_t)t.tv_sec * 1000 + t.tv_usec / 1000; }

static size_t toJson(const xv_telemetry_t &t, int64_t ts, char *b, size_t cap) {
  size_t n = snprintf(b, cap, "{\"v\":1,\"ts\":%lld,\"state\":\"%s\",\"faults\":%lu,\"bat\":%u,\"vbat\":%.2f,\"ibat\":%.2f,\"rpy\":[%.3f,%.3f,%.3f],\"foot\":[%.1f,%.1f],\"vx\":%.3f,\"steps\":%lu,\"falls\":%u,\"tof\":%u,\"alt\":%.3f,\"hold\":%u,\"rssi\":%d",
    (long long)ts, STATES[t.state < N_STATES ? t.state : 10], (unsigned long)t.faults, t.battery_pct, t.vbat_mv / 1000.0, t.ibat_ma / 1000.0, t.roll_mrad / 1000.0, t.pitch_mrad / 1000.0, t.yaw_mrad / 1000.0,
    t.force_dn[0] / 10.0, t.force_dn[1] / 10.0, t.vx_mm_s / 1000.0, (unsigned long)t.steps, t.falls, t.tof_mm, t.alt_mm / 1000.0, t.holding, WiFi.RSSI());
  auto arr = [&](const char *k, auto f, const char *fmt) { n += snprintf(b + n, n < cap ? cap - n : 0, ",\"%s\":[", k); for (int i = 0; i < XV_WIRE_NJ; i++) n += snprintf(b + n, n < cap ? cap - n : 0, fmt, f(i), i < XV_WIRE_NJ - 1 ? "," : "]"); };
  arr("q", [&](int i) { return t.q_mrad[i] / 1000.0; }, "%.3f%s"); arr("load", [&](int i) { return t.tau_mnm_s[i] / 1000.0; }, "%.2f%s"); arr("temp", [&](int i) { return (int)t.temp_c[i]; }, "%d%s"); arr("drag", [&](int i) { return t.drag_pm5[i] / 200.0; }, "%.3f%s");
  n += snprintf(b + n, n < cap ? cap - n : 0, "}");
  return n < cap ? n : 0;
}
void cloudEvent(const char *type, const char *detail) {
  if (!mq) return;
  cJSON *j = cJSON_CreateObject(); cJSON_AddNumberToObject(j, "ts", (double)epochMs()); cJSON_AddStringToObject(j, "type", type); cJSON_AddStringToObject(j, "detail", detail);
  char *s = cJSON_PrintUnformatted(j); esp_mqtt_client_enqueue(mq, (base + "event").c_str(), s, 0, 1, 0, true); cJSON_free(s); cJSON_Delete(j);
}
static void onMqtt(void *, esp_event_base_t, int32_t id, void *data) {
  auto *e = (esp_mqtt_event_handle_t)data;
  if (id == MQTT_EVENT_CONNECTED) {
    up = true; esp_mqtt_client_subscribe(mq, (base + "cmd").c_str(), 1); esp_mqtt_client_subscribe(mq, (base + "ota").c_str(), 1);
    esp_mqtt_client_publish(mq, (base + "status").c_str(), "{\"online\":true,\"fw\":\"" FW_VERSION "\"}", 0, 1, 1);
  } else if (id == MQTT_EVENT_DISCONNECTED) up = false;
  else if (id == MQTT_EVENT_DATA && e->data_len && e->data_len == e->total_data_len && e->data_len < 1024) {
    char *m = (char *)malloc(e->data_len + 2); if (!m) return;
    m[0] = e->topic_len >= 3 && !memcmp(e->topic + e->topic_len - 3, "ota", 3) ? 'O' : 'C'; memcpy(m + 1, e->data, e->data_len); m[e->data_len + 1] = 0;
    if (xQueueSend(inbox, &m, 0) != pdTRUE) free(m);
  }
}
static double num(cJSON *j, const char *k) { cJSON *v = cJSON_GetObjectItem(j, k); return cJSON_IsNumber(v) ? v->valuedouble : 0; }
static const char *str(cJSON *j, const char *k) { cJSON *v = cJSON_GetObjectItem(j, k); return cJSON_IsString(v) ? v->valuestring : ""; }
static void command(const char *txt) {
  cJSON *j = cJSON_Parse(txt); if (!j) return;
  String c = str(j, "cmd"), id = str(j, "id"); bool ok = false; const char *why = "";
  // a delayed command is a dangerous command: stop and e-stop always pass, anything else expires after 3 s
  int64_t age = epochMs() - (int64_t)num(j, "ts");
  if (c != "estop" && c != "stop" && (age > 3000 || age < -3000)) why = "expired";
  else if (c == "stand") ok = linkCommand(1); else if (c == "rest") ok = linkCommand(2);
  else if (c == "walk") ok = linkCommand(3, num(j, "vx"), num(j, "vy"), num(j, "wz"));
  else if (c == "stop") ok = linkCommand(4);
  else if (c == "gesture") { for (int i = 0; i < 8; i++) if (!strcmp(GEST[i], str(j, "name"))) ok = linkCommand(5, i); }
  else if (c == "jump") { for (int i = 0; i < 5; i++) if (!strcmp(JUMPS[i], str(j, "name"))) ok = linkCommand(9, i); }
  else if (c == "run") ok = linkCommand(10, num(j, "vx"), 0, num(j, "wz"));
  else if (c == "getup") ok = linkCommand(11);
  else if (c == "autoup") ok = linkCommand(14, num(j, "on"));
  else if (c == "pick") ok = linkCommand(12, num(j, "width") / 2, num(j, "height")); else if (c == "place") ok = linkCommand(13, num(j, "width") / 2, num(j, "height"));
  else if (c == "head") ok = linkCommand(6, num(j, "yaw"), num(j, "pitch"));
  else if (c == "clear") ok = linkCommand(7); else if (c == "estop") ok = linkCommand(8);
  else why = "unknown";
  if (!ok && !*why) why = "refused";
  char b[160]; snprintf(b, sizeof b, "{\"id\":\"%.40s\",\"ok\":%s,\"reason\":\"%s\"}", id.c_str(), ok ? "true" : "false", ok ? "" : why);
  esp_mqtt_client_enqueue(mq, (base + "ack").c_str(), b, 0, 1, 0, true);
  cJSON_Delete(j);
}
// ---- OTA: the manifest names a target, a URL under our own API and a SHA-256 that must match before activation
class HashStream : public Stream {
 public:
  HashStream(Stream &s) : src(s) { mbedtls_sha256_init(&c); mbedtls_sha256_starts(&c, 0); }
  ~HashStream() { mbedtls_sha256_free(&c); }
  int available() override { return src.available(); } int peek() override { return src.peek(); }
  int read() override { int b = src.read(); if (b >= 0) { uint8_t u = b; mbedtls_sha256_update(&c, &u, 1); } return b; }
  size_t readBytes(char *b, size_t n) override { size_t k = src.readBytes(b, n); mbedtls_sha256_update(&c, (uint8_t *)b, k); return k; }
  size_t write(uint8_t) override { return 0; }
  String hex() { uint8_t h[32]; mbedtls_sha256_finish(&c, h); char o[65]; for (int i = 0; i < 32; i++) sprintf(o + 2*i, "%02x", h[i]); return o; }
 private: Stream &src; mbedtls_sha256_context c;
};
static bool get(HTTPClient &h, NetworkClientSecure &net, const String &path) {
  net.setCACert(S->caPem.c_str()); h.setTimeout(15000);
  if (!h.begin(net, S->apiBase + path)) return false;
  h.setAuthorization(S->robotId.c_str(), S->mqttPass.c_str());
  return h.GET() == 200 && h.getSize() > 0;
}
static bool ota(const char *txt) {
  cJSON *j = cJSON_Parse(txt); if (!j) return false;
  String target = str(j, "target"), path = str(j, "path"), sha = str(j, "sha256"); cJSON_Delete(j);
  if (!path.startsWith("/api/v1/firmware/") || sha.length() != 64) return false;
  sha.toLowerCase();
  if (target == "stm32") {                        // verify the whole image first, then program from RAM
    HTTPClient h; NetworkClientSecure net; if (!get(h, net, path)) return false;
    size_t n = h.getSize(); if (n > 384 * 1024) return false;
    uint8_t *img = (uint8_t *)ps_malloc(n); if (!img) return false;
    size_t k = h.getStream().readBytes(img, n); uint8_t d[32]; char o[65]; mbedtls_sha256(img, k, d, 0); for (int i = 0; i < 32; i++) sprintf(o + 2*i, "%02x", d[i]);
    struct Mem : Stream { uint8_t *p; size_t n, i = 0; int available() override { return n - i; } int read() override { return i < n ? p[i++] : -1; } int peek() override { return i < n ? p[i] : -1; } size_t write(uint8_t) override { return 0; } } mem;
    mem.p = img; mem.n = n; bool ok = k == n && sha == o && linkFlashStm32(mem, n); free(img); return ok;
  }
  if (target != "esp32") return false;
  xv_telemetry_t t; if (linkTelemetry(t) && t.state != 2 && t.state != 9 && t.state != 10 && t.state != 11) return false;
  HTTPClient h; NetworkClientSecure net; if (!get(h, net, path)) return false;
  size_t n = h.getSize(); if (!Update.begin(n)) return false;
  HashStream hs(h.getStream()); uint8_t b[1024]; size_t at = 0;
  while (at < n) { size_t k = hs.readBytes((char *)b, min(sizeof b, n - at)); if (!k || Update.write(b, k) != k) break; at += k; }
  if (at != n || hs.hex() != sha) { Update.abort(); return false; }
  return Update.end(true);
}
void cloudBegin(Settings &s) {
  S = &s; base = "xivix/v1/" + s.robotId + "/"; inbox = xQueueCreate(8, sizeof(char *));
  configTime(0, 0, "pool.ntp.org", "time.google.com");
  static String will = base + "status";
  esp_mqtt_client_config_t c = {};
  c.broker.address.uri = s.mqttUri.c_str(); c.broker.verification.certificate = s.caPem.c_str();
  c.credentials.username = s.mqttUser.c_str(); c.credentials.client_id = s.robotId.c_str(); c.credentials.authentication.password = s.mqttPass.c_str();
  c.session.last_will.topic = will.c_str(); c.session.last_will.msg = "{\"online\":false}"; c.session.last_will.qos = 1; c.session.last_will.retain = 1; c.session.keepalive = 15;
  c.buffer.size = 2048; c.buffer.out_size = 2048; c.outbox.limit = 64 * 1024;
  mq = esp_mqtt_client_init(&c); esp_mqtt_client_register_event(mq, MQTT_EVENT_ANY, onMqtt, nullptr); esp_mqtt_client_start(mq);
}
void cloudLoop() {
  static uint32_t tPub, tBuf; static xv_telemetry_t *ring; static int64_t *rts; static int head, count; static uint8_t last = 255; static uint32_t lastF;
  if (!mq) return;
  if (!ring) { ring = (xv_telemetry_t *)ps_malloc(OFFLINE_FRAMES * sizeof *ring); rts = (int64_t *)ps_malloc(OFFLINE_FRAMES * sizeof *rts); if (!ring || !rts) return; }
  char *m; while (xQueueReceive(inbox, &m, 0) == pdTRUE) {
    if (m[0] == 'O') { bool ok = ota(m + 1); cloudEvent("ota", ok ? "installed" : "rejected"); if (ok) { delay(1500); ESP.restart(); } } else command(m + 1);
    free(m);
  }
  xv_telemetry_t t; static char js[1600]; uint32_t now = millis();
  if (!linkTelemetry(t)) return;
  if (t.state != last || t.faults != lastF) { char d[48]; snprintf(d, sizeof d, "%s:%lu", STATES[t.state < N_STATES ? t.state : 10], (unsigned long)t.faults); cloudEvent("state", d); last = t.state; lastF = t.faults; }
  if (up && now - tPub >= (t.state >= 12 ? TELEMETRY_MS / 2 : TELEMETRY_MS)) {
    tPub = now; if (toJson(t, epochMs(), js, sizeof js)) esp_mqtt_client_publish(mq, (base + "telemetry").c_str(), js, 0, 0, 0);
    if (count) {                                   // replay two stored frames per live frame, oldest first
      for (int k = 0; k < 2 && count; k++) { int i = (head - count + OFFLINE_FRAMES) % OFFLINE_FRAMES; if (!toJson(ring[i], rts[i], js, sizeof js) || esp_mqtt_client_enqueue(mq, (base + "backlog").c_str(), js, 0, 1, 0, true) < 0) break; count--; }
    }
  } else if (!up && now - tBuf >= 1000) { tBuf = now; ring[head] = t; rts[head] = epochMs(); head = (head + 1) % OFFLINE_FRAMES; if (count < OFFLINE_FRAMES) count++; }
}
