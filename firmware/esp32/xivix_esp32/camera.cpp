#include "camera.h"
#include <esp_camera.h>
#include <esp_http_server.h>
static bool on; static httpd_handle_t srv;
static esp_err_t snap(httpd_req_t *r) {
  if (!on) return httpd_resp_send_err(r, HTTPD_403_FORBIDDEN, "camera is off");
  camera_fb_t *f = esp_camera_fb_get(); if (!f) return httpd_resp_send_500(r);
  httpd_resp_set_type(r, "image/jpeg"); esp_err_t e = httpd_resp_send(r, (const char *)f->buf, f->len); esp_camera_fb_return(f); return e;
}
bool cameraBegin() {
  camera_config_t c = {};
  c.pin_pwdn = -1; c.pin_reset = -1; c.pin_xclk = 15; c.pin_sccb_sda = 4; c.pin_sccb_scl = 5;
  c.pin_d7 = 16; c.pin_d6 = 17; c.pin_d5 = 18; c.pin_d4 = 12; c.pin_d3 = 10; c.pin_d2 = 8; c.pin_d1 = 9; c.pin_d0 = 11;
  c.pin_vsync = 6; c.pin_href = 7; c.pin_pclk = 13; c.xclk_freq_hz = 20000000; c.ledc_channel = LEDC_CHANNEL_0; c.ledc_timer = LEDC_TIMER_0;
  c.pixel_format = PIXFORMAT_JPEG; c.frame_size = FRAMESIZE_QVGA; c.jpeg_quality = 14; c.fb_count = 2; c.fb_location = CAMERA_FB_IN_PSRAM; c.grab_mode = CAMERA_GRAB_LATEST;
  return esp_camera_init(&c) == ESP_OK;
}
bool cameraEnable(bool v) {
  on = v;
  if (v && !srv) { httpd_config_t h = HTTPD_DEFAULT_CONFIG(); h.server_port = 81; if (httpd_start(&srv, &h) != ESP_OK) return false; httpd_uri_t u = {}; u.uri = "/snapshot.jpg"; u.method = HTTP_GET; u.handler = snap; httpd_register_uri_handler(srv, &u); }
  return true;
}
