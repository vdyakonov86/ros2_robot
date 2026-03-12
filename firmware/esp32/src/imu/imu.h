#ifndef IMU_H
#define IMU_H

#include <Arduino.h>

// Initialize IMU (Wire, config). Call once from main setup().
void imu_begin();

// Poll/update IMU data. Call regularly from main loop().
void imu_update();

// Get fused angles (degrees)
float imu_get_roll();
float imu_get_pitch();
float imu_get_yaw();

#endif // IMU_H
