// XIVIX Brain Rev A: ESP32-S3 pin map and build settings (matches electronics/brain/design.py)
#pragma once
#define FW_VERSION "1.0.0"
#define PIN_LINK_TX 47
#define PIN_LINK_RX 48
#define PIN_STM_BOOT0 14
#define PIN_STM_NRST 21
#define PIN_I2S_BCLK 41
#define PIN_I2S_WS 42
#define PIN_MIC_SD 2
#define PIN_AMP_DIN 1
#define PIN_AMP_SD 40
#define PIN_LED_STRIP 38
#define PIN_LED 39
#define PIN_BOOT 0
#define LINK_BAUD 921600
#define TELEMETRY_MS 100          // cloud rate; the STM32 sends at 20 Hz
#define LOCAL_MS 50
#define OFFLINE_FRAMES 600        // one frame per second is kept while the network is down (10 minutes)
