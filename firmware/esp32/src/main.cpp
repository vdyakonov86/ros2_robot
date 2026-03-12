#include <Arduino.h>
#include "imu/imu.h"

void setup() {
  Serial.begin(115200);
  imu_begin();
}

void loop() {
  imu_update();
  delay(10); // ~100 Hz
}