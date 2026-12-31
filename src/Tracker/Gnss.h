#pragma once

#include <Arduino.h>
#include <TinyGPSPlus.h>

class GnssReceiver {
public:
	GnssReceiver();
    void begin();
    void update();

    bool hasFix();

    double getLatitude();
    double getLongitude();

    double getSpeed();
    double getCourse();

    bool isSpeedUpdated();
	bool isLocationUpdated();

    void formatTime(char *output, size_t outputSize);

	float getHorizontalAccuracy() const;
	bool hasHorizontalAccuracy() const;

private:
    TinyGPSPlus gps;

    static constexpr int RX_PIN = D7;
    static constexpr int TX_PIN = D6;
    static constexpr uint32_t BAUD_RATE = 9600;
    static constexpr uint32_t MAX_AGE_MS = 500;

    void configureModule();
    bool waitForAcknowledgement();

	TinyGPSCustom horizontalAccuracy;

	float horizontalAccuracyMeters = 0.0f;
	bool horizontalAccuracyReceived = false;

	uint32_t lastAccuracyRequest = 0;
	uint32_t lastAccuracyUpdate = 0;
};