#pragma once

#include <Arduino.h>

namespace DebugConfig {

// GPS outage and recovery durations.
constexpr uint32_t START_DELAY_MS = 5000;
constexpr uint32_t OUTAGE_DURATION_MS = 5000;
constexpr uint32_t SIGNAL_DURATION_MS = 20000;

constexpr uint32_t CYCLE_DURATION_MS = OUTAGE_DURATION_MS + SIGNAL_DURATION_MS;

// Print one short status message per second.
constexpr uint32_t LOG_INTERVAL_MS = 1000;

inline bool isOutage(uint32_t elapsedMs) {
    if (elapsedMs < START_DELAY_MS) {
        return false;
    }

    return ((elapsedMs - START_DELAY_MS) % CYCLE_DURATION_MS) < OUTAGE_DURATION_MS;
}

} // namespace DebugConfig