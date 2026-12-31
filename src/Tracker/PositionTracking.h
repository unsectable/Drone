#pragma once

#include <stdint.h>

#include "MotionSensors.h"
#include "ins.h"

class PositionTracking {
public:
    bool begin();

    void update(const MotionReading &reading, bool newMagSample);

    void setGnssPosition(double latitudeDeg,
                         double longitudeDeg,
                         float horizontalAccuracyM);

    void setGroundSpeed(float speedMps);

    bool isReady() const;

    bool getPosition(double &latitudeDeg,
                     double &longitudeDeg) const;

    bool getVelocity(float &northMps,
                     float &eastMps) const;

private:
    ins_t filter{};

    uint32_t previousTimeUs = 0;
    int64_t timestampUs = 0;

    ins_meas_gnss_pos_t gnssPosition{};
    ins_meas_speed_t gnssSpeed{};

    bool hasGnssPosition = false;
    bool hasGnssSpeed = false;
	bool magneticModelSet = false;
};