// #pragma once

// #include <Arduino.h>
// #include "MotionSensors.h"
// #include <Fusion.h>

// struct OrientationReading {
//     float roll;
//     float pitch;
//     float yaw;

//     // acceleration in earth coordinates, with gravity removed (m/s²)
//     float ax;
//     float ay;
//     float az;
// };

// class Orientation {
// public:
//     void begin();
//     OrientationReading update(const MotionReading &sensors);

// private:
//     FusionAhrs ahrs;
//     uint32_t previousTimeUs = 0;
// };