#include "link.h"
#include "config.h"
static xv_link_rx_t rx; static xv_telemetry_t tel; static uint32_t tTel; static uint8_t seq; static volatile int ackSeq = -1, ackOk;
static SemaphoreHandle_t mtx;
static bool flashing;

void linkBegin() {
  mtx = xSemaphoreCreateRecursiveMutex();
  pinMode(PIN_STM_BOOT0, OUTPUT); digitalWrite(PIN_STM_BOOT0, LOW);
  pinMode(PIN_STM_NRST, OUTPUT_OPEN_DRAIN); digitalWrite(PIN_STM_NRST, HIGH);
  Serial1.setRxBufferSize(2048);
  Serial1.begin(LINK_BAUD, SERIAL_8N1, PIN_LINK_RX, PIN_LINK_TX);
}
void linkPoll() {
  xSemaphoreTakeRecursive(mtx, portMAX_DELAY);
  xv_link_msg_t m;
  while (!flashing && Serial1.available()) {
    if (!xv_link_feed(&rx, (uint8_t)Serial1.read(), &m)) continue;
    if (m.type == XV_LK_TELEMETRY && m.len == sizeof tel) { memcpy(&tel, m.data, sizeof tel); tTel = millis(); }
    else if (m.type == XV_LK_ACK && m.len == 2) { ackSeq = m.data[0]; ackOk = m.data[1]; }
  }
  xSemaphoreGiveRecursive(mtx);
}
bool linkTelemetry(xv_telemetry_t &o) {
  xSemaphoreTakeRecursive(mtx, portMAX_DELAY); o = tel; bool ok = tTel && millis() - tTel < 1000; xSemaphoreGiveRecursive(mtx); return ok;
}
bool linkCommand(uint8_t cmd, float a, float b, float c) {
  xSemaphoreTakeRecursive(mtx, portMAX_DELAY);
  xv_command_t x = {cmd, a, b, c}; uint8_t f[48]; uint8_t s = seq++; ackSeq = -1;
  size_t n = flashing ? 0 : xv_link_encode(f, sizeof f, XV_LK_COMMAND, s, &x, sizeof x);
  if (n) Serial1.write(f, n);
  bool ok = false;
  for (uint32_t t = millis(); n && millis() - t < 60;) { linkPoll(); if (ackSeq == s) { ok = ackOk; break; } delay(1); }
  xSemaphoreGiveRecursive(mtx);
  return ok;
}
// ---- STM32 system bootloader (AN3155): 115200 8E1
static bool ack(uint32_t ms) { for (uint32_t t = millis(); millis() - t < ms;) if (Serial1.available()) return Serial1.read() == 0x79; return false; }
static bool bcmd(uint8_t c, uint32_t ms = 500) { uint8_t b[2] = {c, (uint8_t)~c}; Serial1.write(b, 2); return ack(ms); }
static bool enter() {
  digitalWrite(PIN_STM_BOOT0, HIGH); digitalWrite(PIN_STM_NRST, LOW); delay(20); digitalWrite(PIN_STM_NRST, HIGH); delay(80);
  Serial1.updateBaudRate(115200); Serial1.end(); Serial1.begin(115200, SERIAL_8E1, PIN_LINK_RX, PIN_LINK_TX);
  while (Serial1.available()) Serial1.read();
  Serial1.write(0x7F); return ack(1000);
}
static bool program(Stream &img, size_t size) {
  if (size == 0 || size > 384 * 1024) return false;
  if (!enter()) return false;
  if (!bcmd(0x44)) return false;                        // extended erase of sectors 0-6; sector 7 keeps the calibration
  uint8_t e[2 + 14 + 1]; e[0] = 0; e[1] = 6; uint8_t x = 6;
  for (int i = 0; i < 7; i++) { e[2 + 2*i] = 0; e[3 + 2*i] = i; x ^= i; }
  e[16] = x; Serial1.write(e, 17); if (!ack(30000)) return false;
  uint8_t b[258];
  for (size_t at = 0; at < size;) {
    size_t n = min((size_t)256, size - at); memset(b + 1, 0xFF, 256);
    if (img.readBytes(b + 1, n) != n) return false;
    uint32_t ad = 0x08000000 + at; uint8_t a[5] = {(uint8_t)(ad >> 24), (uint8_t)(ad >> 16), (uint8_t)(ad >> 8), (uint8_t)ad, 0}; a[4] = a[0] ^ a[1] ^ a[2] ^ a[3];
    if (!bcmd(0x31)) return false;
    Serial1.write(a, 5); if (!ack(500)) return false;
    b[0] = 255; uint8_t c = 255; for (int i = 1; i <= 256; i++) c ^= b[i];
    b[257] = c; Serial1.write(b, 258); if (!ack(1000)) return false;
    at += n;
  }
  return true;
}
bool linkFlashStm32(Stream &img, size_t size) {
  xv_telemetry_t t;
  if (linkTelemetry(t) && t.state != 2 && t.state < 9) return false;   // only when limp, fallen, faulted or stopped
  xSemaphoreTakeRecursive(mtx, portMAX_DELAY); flashing = true;
  bool ok = program(img, size);
  digitalWrite(PIN_STM_BOOT0, LOW); digitalWrite(PIN_STM_NRST, LOW); delay(20); digitalWrite(PIN_STM_NRST, HIGH);
  Serial1.end(); Serial1.begin(LINK_BAUD, SERIAL_8N1, PIN_LINK_RX, PIN_LINK_TX);
  flashing = false; xSemaphoreGiveRecursive(mtx);
  return ok;
}
