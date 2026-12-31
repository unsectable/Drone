
// #include "Orientation.h"
// #include <math.h>

// void Orientation::begin() {
//     FusionAhrsInitialise(&ahrs);

//     FusionAhrsSettings settings = fusionAhrsDefaultSettings;

//     settings.sampleRate = 104.0f;
//     settings.convention = FusionConventionEnu;
//     settings.gain = 0.5f;
//     settings.gyroscopeRange = 500.0f;
//     settings.accelerationRejection = 10.0f;
//     settings.magneticRejection = 10.0f;
//     settings.rejectionTimeout = 5.0f;

//     FusionAhrsSetSettings(&ahrs, &settings);

//     previousTimeUs = 0;
// }

// OrientationReading Orientation::update(const MotionReading &sensors) {

//     // the imu and magnetometer axes must be aligned with the tracker's
//     // body coordinate system. this is a critical assumption: if the
//     // physical sensor axes do not match, the orientation will be incorrect.

//     // convert gyroscope from radians per second to degrees per second.
//     FusionVector gyroscope;
//     gyroscope.axis.x = sensors.gx * (180.0f / PI);
//     gyroscope.axis.y = sensors.gy * (180.0f / PI);
//     gyroscope.axis.z = sensors.gz * (180.0f / PI);

//     // convert accelerometer from metres per second squared to g.
//     FusionVector accelerometer;
//     accelerometer.axis.x = sensors.ax / 9.80665f;
//     accelerometer.axis.y = sensors.ay / 9.80665f;
//     accelerometer.axis.z = sensors.az / 9.80665f;

//     // pass magnetometer measurements to the filter.
//     // these are raw measurements for now and still need calibration.
//     FusionVector magnetometer;
//     magnetometer.axis.x = sensors.mx;
//     magnetometer.axis.y = sensors.my;
//     magnetometer.axis.z = sensors.mz;

//     // calculate the actual time between sensor readings.
//     float deltaTime;

//     if (previousTimeUs == 0) {
//         deltaTime = 1.0f / 104.0f;
//     } else {
//         deltaTime = (sensors.timeUs - previousTimeUs) / 1000000.0f;
//     }

//     previousTimeUs = sensors.timeUs;

//     FusionAhrsSetSamplePeriod(&ahrs, deltaTime);

//     // combine all three sensors to estimate orientation.
//     FusionAhrsUpdate(&ahrs, gyroscope, accelerometer, magnetometer);

//     // get the estimated orientation as roll, pitch and yaw.
//     FusionQuaternion quaternion = FusionAhrsGetQuaternion(&ahrs);
//     FusionEuler euler = FusionQuaternionToEuler(quaternion);

//     // get acceleration in earth coordinates with gravity removed.
//     FusionVector earthAcceleration = FusionAhrsGetEarthAcceleration(&ahrs);

//     OrientationReading result;

//     result.roll = euler.angle.roll;
//     result.pitch = euler.angle.pitch;
//     result.yaw = euler.angle.yaw;

//     // convert acceleration from g back to metres per second squared.
//     result.ax = earthAcceleration.axis.x * 9.80665f;
//     result.ay = earthAcceleration.axis.y * 9.80665f;
//     result.az = earthAcceleration.axis.z * 9.80665f;

//     return result;
// }
