#pragma once

#include <Arduino.h>
#include <TinyGPSPlus.h>

class GnssReceiver {
public:
    void begin();
    void update();

    bool hasFix();

    double getLatitude();
    double getLongitude();

    double getSpeed();
    double getCourse();

    bool isSpeedUpdated();

    void formatTime(char *output, size_t outputSize);

private:
    TinyGPSPlus gps;

    static constexpr int RX_PIN = D7;
    static constexpr int TX_PIN = D6;
    static constexpr uint32_t BAUD_RATE = 9600;
    static constexpr uint32_t MAX_AGE_MS = 500;

    void configureModule();
    bool waitForAcknowledgement();
};