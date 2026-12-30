#include "xv_kws.h"
#include "xv_kws_model.h"
#include <math.h>
static float win[KWS_FRAME], tw[KWS_FRAME]; static int edge[KWS_MELS + 2]; static int ready;
static float mel(float f) { return 1127.f * logf(1.f + f / 700.f); }
static void init(void) {
    for (int i = 0; i < KWS_FRAME; i++) win[i] = 0.5f - 0.5f * cosf(6.2831853f * (float)i / KWS_FRAME);
    for (int i = 0; i < KWS_FRAME / 2; i++) { tw[2*i] = cosf(6.2831853f * (float)i / KWS_FRAME); tw[2*i+1] = -sinf(6.2831853f * (float)i / KWS_FRAME); }
    float a = mel(80), b = mel(7600);
    for (int i = 0; i < KWS_MELS + 2; i++) { float f = 700.f * (expf((a + (b - a) * (float)i / (KWS_MELS + 1)) / 1127.f) - 1.f); int k = (int)(f * KWS_FRAME / 16000.f + 0.5f); edge[i] = i && k <= edge[i-1] ? edge[i-1] + 1 : k; }
    ready = 1;
}
static void fft(float *re, float *im) {
    for (int i = 1, j = 0; i < KWS_FRAME; i++) { int b = KWS_FRAME >> 1; for (; j & b; b >>= 1) j ^= b; j ^= b; if (i < j) { float t = re[i]; re[i] = re[j]; re[j] = t; t = im[i]; im[i] = im[j]; im[j] = t; } }
    for (int n = 2; n <= KWS_FRAME; n <<= 1) for (int s = 0; s < KWS_FRAME; s += n) for (int k = 0; k < n/2; k++) {
        int a = s + k, b = a + n/2, t = k * (KWS_FRAME / n); float c = tw[2*t], d = tw[2*t+1];
        float x = re[b]*c - im[b]*d, y = re[b]*d + im[b]*c; re[b] = re[a] - x; im[b] = im[a] - y; re[a] += x; im[a] += y;
    }
}
void xv_kws_features(const int16_t *pcm, float *o) {
    static float re[KWS_FRAME], im[KWS_FRAME];
    if (!ready) init();
    float sum = 0, sq = 0;
    for (int f = 0; f < KWS_FRAMES; f++) {
        for (int i = 0; i < KWS_FRAME; i++) { re[i] = pcm[f*KWS_HOP + i] / 32768.f * win[i]; im[i] = 0; }
        fft(re, im);
        for (int m = 0; m < KWS_MELS; m++) {
            float e = 0; int l = edge[m], c = edge[m+1], r = edge[m+2];
            for (int k = l; k < r && k < KWS_FRAME/2; k++) { float w = k < c ? (float)(k - l) / (float)(c - l) : (float)(r - k) / (float)(r - c); e += w * (re[k]*re[k] + im[k]*im[k]); }
            float v = logf(e + 1e-3f); o[f*KWS_MELS + m] = v; sum += v; sq += v*v;
        }
    }
    float mu = sum / KWS_INPUTS, sd = sqrtf(fmaxf(sq / KWS_INPUTS - mu*mu, 0.f)) + 0.35f;
    for (int i = 0; i < KWS_INPUTS; i++) o[i] = (o[i] - mu) / sd;
}
static void dense(const float *x, int n, float *y, int m, const int8_t *w, const float *scale, const float *b, int relu) {
    for (int j = 0; j < m; j++) { float s = 0; const int8_t *r = w + j*n; for (int i = 0; i < n; i++) s += (float)r[i] * x[i]; s = s * scale[j] + b[j]; y[j] = relu && s < 0 ? 0 : s; }
}
int xv_kws_classify(const float *x, float *conf) {
    static float a[KWS_H1], b[KWS_H2]; float o[KWS_CLASSES];
    dense(x, KWS_INPUTS, a, KWS_H1, kws_w1, kws_s1, kws_b1, 1); dense(a, KWS_H1, b, KWS_H2, kws_w2, kws_s2, kws_b2, 1); dense(b, KWS_H2, o, KWS_CLASSES, kws_w3, kws_s3, kws_b3, 0);
    int k = 0; for (int i = 1; i < KWS_CLASSES; i++) if (o[i] > o[k]) k = i;
    float s = 0; for (int i = 0; i < KWS_CLASSES; i++) s += expf(o[i] - o[k]);
    *conf = 1.f / s; return k;
}
int xv_kws_run(const int16_t *pcm, float *conf) { static float f[KWS_INPUTS]; xv_kws_features(pcm, f); return xv_kws_classify(f, conf); }
const char *xv_kws_name(int k) { static const char *N[] = {"silence","unknown","stand","stop","walk","hello","dance"}; return k >= 0 && k < KWS_CLASSES ? N[k] : "?"; }
