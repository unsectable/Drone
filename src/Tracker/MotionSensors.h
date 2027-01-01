#pragma once

#include <Adafruit_LIS3MDL.h>
#include <Adafruit_LSM6DS3TRC.h>
#include <Arduino.h>

struct MotionReading {
    uint32_t timeUs;
    float ax, ay, az; // acceleration, m/s^2
    float gx, gy, gz; // rotation, rad/s
    float mx, my, mz; // magnetic field, uT
};

class MotionSensors {
  public:
    void begin();
    MotionReading read();
    bool isMagnetometerUpdated();
    bool isImuUpdated();

  private:
    Adafruit_LSM6DS3TRC imu;
    Adafruit_LIS3MDL magnetometer;
};
