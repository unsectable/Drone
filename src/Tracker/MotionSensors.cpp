#include "MotionSensors.h"
#include "Halt.h"

void MotionSensors::begin() {
    // Each chip has two possible I2C addresses, depending on how it is wired.
    if (!imu.begin_I2C(0x6A) && !imu.begin_I2C(0x6B)) {
        halt("IMU not found");
    }

    imu.setAccelRange(LSM6DS_ACCEL_RANGE_4_G);
    imu.setGyroRange(LSM6DS_GYRO_RANGE_500_DPS);
    imu.setAccelDataRate(LSM6DS_RATE_104_HZ);
    imu.setGyroDataRate(LSM6DS_RATE_104_HZ);

    if (!magnetometer.begin_I2C(0x1C) && !magnetometer.begin_I2C(0x1E)) {
        halt("magnetometer not found");
    }

    magnetometer.setPerformanceMode(LIS3MDL_MEDIUMMODE);
    magnetometer.setOperationMode(LIS3MDL_CONTINUOUSMODE);
    magnetometer.setDataRate(LIS3MDL_DATARATE_80_HZ);
    magnetometer.setRange(LIS3MDL_RANGE_4_GAUSS);
}

MotionReading MotionSensors::read() {
    sensors_event_t acceleration, rotation, temperature, magneticField;
    imu.getEvent(&acceleration, &rotation, &temperature);
    magnetometer.getEvent(&magneticField);

    return {(uint32_t)micros(),
            acceleration.acceleration.x,
            acceleration.acceleration.y,
            acceleration.acceleration.z,
            rotation.gyro.x,
            rotation.gyro.y,
            rotation.gyro.z,
            magneticField.magnetic.x,
            magneticField.magnetic.y,
            magneticField.magnetic.z};
}

bool MotionSensors::isMagnetometerUpdated() {
    return magnetometer.magneticFieldAvailable();
}
bool MotionSensors::isImuUpdated() {
    return imu.accelerationAvailable() && imu.gyroscopeAvailable();
}
