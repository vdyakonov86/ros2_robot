#include <Arduino.h>
#include "imu/imu.h"
// #include "motors/motors.h"  <-- подключается по аналогии

IMU imu;
// Motors motors;  <-- если есть

void setup() {
    Serial.begin(115200);
    imu.begin();
    // motors.begin();
}

void loop() {
    imu.update();
    Serial.print("Roll: "); Serial.print(imu.getRoll());
    Serial.print(" Pitch: "); Serial.print(imu.getPitch());
    Serial.print(" Yaw: "); Serial.println(imu.getYaw());

    // motors.update();
    delay(100);
}