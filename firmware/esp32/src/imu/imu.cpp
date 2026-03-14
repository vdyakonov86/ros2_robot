#include "imu/imu.h"
#include <Wire.h>

#include <math.h>
#include "mag/hmc5883.h"

#define MPU_ADDR 0x68

#define ACCEL_XOUT_H  0x3B
#define PWR_MGMT_1    0x6B
#define GYRO_CONFIG   0x1B
#define ACCEL_CONFIG  0x1C
#define SMPLRT_DIV    0x19
#define CONFIG        0x1A

#define RAD_TO_DEG 57.295f

static void writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

static void readRegs(uint8_t reg, uint8_t *buf, uint8_t len) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, len);
  for (int i = 0; i < len; i++) {
    buf[i] = Wire.read();
  }
}

// Internal state for filters and angles
static unsigned long last_us = 0;
static float accXf = 0, accYf = 0, accZf = 0; // low-passed accel
static float gyro_roll = 0, gyro_pitch = 0, gyro_yaw = 0;     // integrated gyro angles (deg)
static float fused_roll = 0, fused_pitch = 0, fused_yaw = 0;   // output fused angles (deg)
static bool mag_ok = false;

// helper: read raw sensor values (accelerations in g, gyros in deg/s)
static void read_raw(float &Ax, float &Ay, float &Az, float &Gx, float &Gy, float &Gz) {
  uint8_t buf[14];
  readRegs(ACCEL_XOUT_H, buf, 14);

  int16_t ax = (buf[0] << 8) | buf[1];
  int16_t ay = (buf[2] << 8) | buf[3];
  int16_t az = (buf[4] << 8) | buf[5];
  int16_t gx = (buf[8] << 8) | buf[9];
  int16_t gy = (buf[10] << 8) | buf[11];
  int16_t gz = (buf[12] << 8) | buf[13];

  Ax = ax / 16384.0f;
  Ay = ay / 16384.0f;
  Az = az / 16384.0f;
  Gx = gx / 131.0f; // deg/s
  Gy = gy / 131.0f;
  Gz = gz / 131.0f;
}

// Initialize IMU (call once from main setup)
void imu_begin() {
  Wire.begin(21, 22);

  // запуск датчика
  writeReg(PWR_MGMT_1, 0x00);
  writeReg(GYRO_CONFIG, 0x00);   // ±250 dps
  writeReg(ACCEL_CONFIG, 0x00);  // ±2g
  writeReg(CONFIG, 0x00);
  writeReg(SMPLRT_DIV, 0x07);

  // seed filters/angles from first reading
  float Ax, Ay, Az, Gx, Gy, Gz;
  delay(50);
  read_raw(Ax, Ay, Az, Gx, Gy, Gz);
  accXf = Ax; accYf = Ay; accZf = Az;

  // compute accel angles (deg)
  float acc_roll = atan2(accYf, sqrt(accXf*accXf + accZf*accZf)) * RAD_TO_DEG;
  float acc_pitch = atan2(-accXf, sqrt(accYf*accYf + accZf*accZf)) * RAD_TO_DEG;

  gyro_roll = acc_roll;
  gyro_pitch = acc_pitch;
  fused_roll = acc_roll;
  fused_pitch = acc_pitch;

  last_us = micros();

  // try to initialize magnetometer
  mag_ok = mag_begin();
}

// Poll IMU and compute fused angles; prints CSV: fused_roll,fused_pitch,acc_roll,acc_pitch,gyro_roll,gyro_pitch
void imu_update() {
  // time
  unsigned long now = micros();
  float dt = (now - last_us) * 1e-6f; // seconds
  if (dt <= 0) dt = 0.001f;
  last_us = now;

  // read raw
  float Ax, Ay, Az, Gx, Gy, Gz;
  read_raw(Ax, Ay, Az, Gx, Gy, Gz);

  // Low-pass filter on accel (exponential). Choose time constant tau (s)
  const float tau = 0.05f; // 50 ms time constant
  float alpha = dt / (tau + dt);
  accXf += alpha * (Ax - accXf);
  accYf += alpha * (Ay - accYf);
  accZf += alpha * (Az - accZf);

  // Accel-based angles (deg)
  float acc_roll = atan2(accYf, sqrt(accXf*accXf + accZf*accZf)) * RAD_TO_DEG;
  float acc_pitch = atan2(-accXf, sqrt(accYf*accYf + accZf*accZf)) * RAD_TO_DEG;

  // Integrate gyro to get angles (deg). Gyro rates are in deg/s
  gyro_roll += Gx * dt;
  gyro_pitch += Gy * dt;
  // Yaw from gyro Z (integrated). No magnetometer, so yaw will drift.
  gyro_yaw += Gz * dt;

  // Complementary filter: trust gyro 98%, accel 2%
  const float compl_alpha = 0.98f;
  fused_roll = compl_alpha * (gyro_roll) + (1.0f - compl_alpha) * acc_roll;
  fused_pitch = compl_alpha * (gyro_pitch) + (1.0f - compl_alpha) * acc_pitch;

  // If magnetometer available, read and compute mag heading (tilt-compensated)
  if (mag_ok) {
    float mx, my, mz;
    if (mag_read(mx, my, mz)) {
      float mag_heading = mag_get_heading(fused_roll, fused_pitch, mx, my, mz);
      // fuse yaw using shortest-angle difference
      auto ang_diff = [](float a, float b)->float {
        float d = a - b;
        while (d > 180.0f) d -= 360.0f;
        while (d <= -180.0f) d += 360.0f;
        return d;
      };
      float alpha_y = 0.98f; // trust gyro mostly
      // compute difference from gyro_yaw to mag_heading
      float diff = ang_diff(mag_heading, gyro_yaw);
      fused_yaw = gyro_yaw + (1.0f - alpha_y) * diff;
    } else {
      fused_yaw = gyro_yaw;
    }
  } else {
    // For yaw we only have gyro; use integrated value as fused_yaw (no accel contribution)
    fused_yaw = gyro_yaw;
  }

  // Normalize angles to -180..180
  auto wrap = [](float a)->float {
    while (a > 180.0f) a -= 360.0f;
    while (a <= -180.0f) a += 360.0f;
    return a;
  };
  gyro_roll = wrap(gyro_roll);
  gyro_pitch = wrap(gyro_pitch);
  gyro_yaw = wrap(gyro_yaw);
  fused_roll = wrap(fused_roll);
  fused_pitch = wrap(fused_pitch);
  fused_yaw = wrap(fused_yaw);

  // Optionally nudge gyro integrated angles to fused values to avoid drift buildup
  // (small correction)
  gyro_roll = fused_roll;
  gyro_pitch = fused_pitch;

  // Print CSV: fused_roll,fused_pitch,fused_yaw,acc_roll,acc_pitch,gyro_roll,gyro_pitch,gyro_yaw
  Serial.print("roll: "); Serial.print(fused_roll); Serial.print("\n");
  Serial.print("pitch: "); Serial.print(fused_pitch); Serial.print("\n");
  Serial.print("yaw: "); Serial.print(fused_yaw); Serial.print("\n");
}

float imu_get_roll() { return fused_roll; }
float imu_get_pitch() { return fused_pitch; }
float imu_get_yaw() { return fused_yaw; }