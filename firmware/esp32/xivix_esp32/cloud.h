// MQTT over TLS, offline buffering, commands and OTA. Topics are documented in docs/06-mqtt-spec.md.
#pragma once
#include "store.h"
void cloudBegin(Settings &s);
void cloudLoop();
bool cloudOnline();
void cloudEvent(const char *type, const char *detail);
