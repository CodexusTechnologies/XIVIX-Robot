/* Keyword spotting: 1 s of 16 kHz audio -> 49 x 20 log-mel -> quantised MLP. Portable C, used by training too. */
#ifndef XV_KWS_H
#define XV_KWS_H
#include <stdint.h>
#define KWS_SAMPLES 16000
#define KWS_FRAME 512
#define KWS_HOP 320
#define KWS_FRAMES 48
#define KWS_MELS 20
#define KWS_INPUTS (KWS_FRAMES * KWS_MELS)
enum { KWS_SILENCE, KWS_UNKNOWN, KWS_STAND, KWS_STOP, KWS_WALK, KWS_HELLO, KWS_DANCE, KWS_CLASSES };
void xv_kws_features(const int16_t *pcm, float *out);       /* KWS_INPUTS values, zero mean and unit variance */
int  xv_kws_classify(const float *features, float *confidence);
int  xv_kws_run(const int16_t *pcm, float *confidence);
const char *xv_kws_name(int k);
#endif
