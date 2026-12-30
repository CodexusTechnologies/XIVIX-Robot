// UART link to the STM32 motion controller.
#pragma once
#include <Arduino.h>
extern "C" {
#include "xv_wire.h"
}
void linkBegin();
void linkPoll();                                   // call often; parses incoming frames
bool linkTelemetry(xv_telemetry_t &out);           // latest telemetry; false if none in the last second
bool linkCommand(uint8_t cmd, float a = 0, float b = 0, float c = 0);   // waits up to 60 ms for the acknowledgement
bool linkFlashStm32(Stream &image, size_t size);   // STM32 ROM bootloader update over the same UART
