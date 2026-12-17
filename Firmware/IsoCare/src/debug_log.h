// debug_log.h - DBG(...) prints to USB serial, but ONLY in the WiFi build.
//
// In the USB build UART0 carries the binary protocol, and a stray text line landing
// inside a frame would corrupt it. In the WiFi build the protocol is on TCP, so USB
// serial is free for human-readable logs (open the serial monitor at 115200).
#pragma once

#ifdef LINK_WIFI
#include <Arduino.h>
#define DBG(...) Serial.printf(__VA_ARGS__)
#else
#define DBG(...) ((void)0)
#endif
