#include "voice.h"
#include "config.h"
#include "link.h"
#include "cloud.h"
#include <ESP_I2S.h>
extern "C" {
#include "xv_kws.h"
}
static I2SClass i2s;
static void act(int k) {
  switch (k) { case KWS_STAND: linkCommand(1); break; case KWS_STOP: linkCommand(4); break; case KWS_WALK: linkCommand(3, 0.05f); break;
    case KWS_HELLO: linkCommand(5, 1); break; case KWS_DANCE: linkCommand(5, 7); break; default: return; }
  cloudEvent("voice", xv_kws_name(k));
}
static void task(void *) {
  static int16_t win[KWS_SAMPLES]; static int32_t in[KWS_HOP * 2]; static int hits, prev = -1; static uint32_t quiet; int fill = 0;
  for (;;) {
    size_t n = i2s.readBytes((char *)in, sizeof in) / 8;
    memmove(win, win + n, (KWS_SAMPLES - n) * 2);
    for (size_t i = 0; i < n; i++) win[KWS_SAMPLES - n + i] = (int16_t)(in[2*i] >> 14);
    fill += n; if (fill < KWS_SAMPLES / 8) continue;
    fill = 0; float p; int k = xv_kws_run(win, &p);
    // the word has to win twice in a row, with high confidence; "stop" only needs one clear hit
    if (k > KWS_SILENCE && p > 0.85f) { hits = k == prev ? hits + 1 : 1; prev = k; } else { hits = 0; prev = -1; }
    if (prev > KWS_UNKNOWN && millis() - quiet > 1200 && (hits >= 2 || (prev == KWS_STOP && p > 0.95f))) { quiet = millis(); act(prev); hits = 0; }
  }
}
void voiceBegin() {
  pinMode(PIN_AMP_SD, OUTPUT); digitalWrite(PIN_AMP_SD, LOW);
  i2s.setPins(PIN_I2S_BCLK, PIN_I2S_WS, PIN_AMP_DIN, PIN_MIC_SD);
  if (i2s.begin(I2S_MODE_STD, 16000, I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_STEREO)) xTaskCreatePinnedToCore(task, "voice", 12288, nullptr, 2, nullptr, 1);
}
