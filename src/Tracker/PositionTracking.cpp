#include "PositionTracking.h"

#include <Arduino.h>
#include <cmath>
#include <esp_timer.h>

bool PositionTracking::begin() {
    ins_init_t initial{};
    ins_options_t options{};

    timestampUs = esp_timer_get_time();
    previousTimeUs = micros();

    initial.time = timestampUs;

    options.auto_init = true;
    options.auto_zupt_disable = true;

    // vertical position is not measured, so ignore its uncertainty.
    options.gnss_max_vertical_pos_stddev_m = 10000.0f;
    options.gnss_start_max_vertical_pos_stddev_m = 10000.0f;
    options.gnss_stop_max_vertical_pos_stddev_m = 10000.0f;

    options.speed_min_mps = 0.5f;

    // (INSLIB defaults: 2 m to start, 5 m to stop).
    options.gnss_start_max_horizontal_pos_stddev_m = 10.0f;
    options.gnss_stop_max_horizontal_pos_stddev_m = 20.0f;

    options.max_deadreckoning_sec = 30.0f;

    return ins_init(&filter, &initial, &options) == 0;
}

void PositionTracking::update(const MotionReading &reading, bool newMagSample) {
    uint32_t deltaUs = reading.timeUs - previousTimeUs;
    previousTimeUs = reading.timeUs;

    if (deltaUs == 0)
        return;

    timestampUs += deltaUs;

    ins_measurements_t measurements{};

    measurements.timestamp = timestampUs;
    measurements.strapdown_dt_sec = deltaUs / 1000000.0f;

    measurements.acc.data[0] = reading.ax;
    measurements.acc.data[1] = reading.ay;
    measurements.acc.data[2] = reading.az;
    measurements.acc.is_valid = true;

    measurements.gyr.data[0] = reading.gx;
    measurements.gyr.data[1] = reading.gy;
    measurements.gyr.data[2] = reading.gz;
    measurements.gyr.is_valid = true;

    if (newMagSample) {
        measurements.mag.data[0] = reading.mx;
        measurements.mag.data[1] = reading.my;
        measurements.mag.data[2] = reading.mz;
        measurements.mag.is_valid = true;
    }

    if (hasGnssPosition) {
        measurements.gnss_pos = gnssPosition;
        hasGnssPosition = false;
    }

    if (hasGnssSpeed) {
        measurements.speed = gnssSpeed;
        hasGnssSpeed = false;
    }

    ins_update(&filter, &measurements);
}

void PositionTracking::setGnssPosition(double latitudeDeg, double longitudeDeg,
                                       float horizontalAccuracyM) {
    if (!std::isfinite(latitudeDeg) || !std::isfinite(longitudeDeg) ||
        !std::isfinite(horizontalAccuracyM) || latitudeDeg < -90.0 ||
        latitudeDeg > 90.0 || longitudeDeg < -180.0 || longitudeDeg > 180.0 ||
        horizontalAccuracyM <= 0.0f) {
        return;
    }

    gnssPosition = {};

    // convert latitude and longitude from degrees to radians; altitude is
    // unused.
    gnssPosition.llh[0] = latitudeDeg * PI / 180.0;
    gnssPosition.llh[1] = longitudeDeg * PI / 180.0;
    gnssPosition.llh[2] = 0.0;

    // store horizontal variance (standard deviation squared) in square metres;
    // vertical uncertainty is deliberately very large.
    gnssPosition.Qll_ned[0] = horizontalAccuracyM * horizontalAccuracyM;
    gnssPosition.Qll_ned[4] = horizontalAccuracyM * horizontalAccuracyM;
    gnssPosition.Qll_ned[8] = 100000000.0f;

    gnssPosition.is_valid = true;
    hasGnssPosition = true;

    if (!magneticModelSet) {
        ins_set_magnetic_model_from_position(&filter, gnssPosition.llh[0],
                                             gnssPosition.llh[1], 2027.0f);

        magneticModelSet = true;
    }
}

void PositionTracking::setGroundSpeed(float speedMps) {
    if (!std::isfinite(speedMps) || speedMps < 0.0f) {
        return;
    }

    gnssSpeed = {};

    gnssSpeed.speed_mps = speedMps;
    gnssSpeed.stddev_mps =
        0.0f; // use inslib's default speed measurement uncertainty.
    gnssSpeed.is_valid = true;

    hasGnssSpeed = true;
}

bool PositionTracking::isReady() const { return ins_is_ready(&filter); }

bool PositionTracking::getPosition(double &latitudeDeg,
                                   double &longitudeDeg) const {
    if (!isReady())
        return false;

    double llh[3];

    if (!ins_get_latlonh(&filter, llh))
        return false;

    latitudeDeg = llh[0] * 180.0 / PI;
    longitudeDeg = llh[1] * 180.0 / PI;

    return true;
}

bool PositionTracking::getVelocity(float &northMps, float &eastMps) const {
    if (!isReady())
        return false;

    float velocityNed[3];

    if (!ins_get_velocity_ned(&filter, velocityNed))
        return false;

    northMps = velocityNed[0];
    eastMps = velocityNed[1];

    return true;
}