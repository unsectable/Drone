#pragma once

#include <Arduino.h>

// For errors the device cannot work with: report forever, never continue.
[[noreturn]] inline void halt(const char *reason, int code = 0) {
    while (true) {
        Serial.printf("# FATAL: %s (code %d)\n", reason, code);
        delay(1000);
    }
}
