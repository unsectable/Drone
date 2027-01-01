#pragma once

#include <Arduino.h>

// Shared by the tracker and base station: both must be built with the same
// values.
namespace TrackerConfig {
constexpr float RADIO_FREQUENCY_MHZ = 915.0;
constexpr float RADIO_BANDWIDTH_KHZ = 125.0;
constexpr uint8_t RADIO_SPREADING_FACTOR = 9;
constexpr uint8_t RADIO_CODING_RATE = 5; // 4/5
constexpr uint8_t RADIO_SYNC_WORD = 0x12;
constexpr int8_t RADIO_POWER_DBM = 14;
constexpr uint16_t RADIO_PREAMBLE_LENGTH = 8;
constexpr float RADIO_TCXO_VOLTAGE = 1.8;
constexpr float RADIO_CURRENT_LIMIT_MA = 140.0;

constexpr int RADIO_CS_PIN = 41;
constexpr int RADIO_DIO1_PIN = 39;
constexpr int RADIO_RESET_PIN = 42;
constexpr int RADIO_BUSY_PIN = 40;
constexpr int RADIO_RX_ENABLE_PIN = 38;

constexpr uint16_t REFERENCE_COUNT = 1000; // references run 0-999, then wrap
constexpr size_t PACKET_BUFFER_SIZE = 128;
constexpr size_t NODE_NAME_SIZE = 12; // if resized, update %11 in parse()
constexpr size_t UTC_TIME_SIZE = 28;

constexpr uint32_t POSITION_INTERVAL_MS = 1000;
constexpr uint32_t RESPONSE_WINDOW_MS = 550;
constexpr uint32_t RESEND_RESPONSE_DELAY_MS = 30;

constexpr uint8_t MAX_RESEND_ATTEMPTS = 5;

constexpr uint32_t SILENCE_WARNING_INTERVAL_MS = 5000;

constexpr uint32_t TRANSMIT_TIMEOUT_MS = 2000;
} // namespace TrackerConfig
