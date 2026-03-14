#include "mag/hmc5883.h"
#include <Wire.h>
#include <math.h>

// HMC5883 default I2C address
static const uint8_t HMC_ADDR = 0x1E;

static float off_x = 0.0f, off_y = 0.0f, off_z = 0.0f;
static bool available = false;

bool mag_begin() {
  Wire.beginTransmission(HMC_ADDR);
  Wire.write(0x0A); // ID register A
  if (Wire.endTransmission() != 0) return false;
  Wire.requestFrom(HMC_ADDR, (uint8_t)3);
  if (Wire.available() < 3) return false;
  char idA = Wire.read();
  char idB = Wire.read();
  char idC = Wire.read();
  if (!(idA == 'H' && idB == '4' && idC == '3')) {
    // Not the expected id, but still try to initialize
  }

  // Configuration: CRA = 0x70 (8-average, 15 Hz), CRB = 0xA0 (gain), MODE = 0x00 (continuous)
  Wire.beginTransmission(HMC_ADDR);
  Wire.write(0x00);
  Wire.write(0x70);
  Wire.endTransmission();

  Wire.beginTransmission(HMC_ADDR);
  Wire.write(0x01);
  Wire.write(0xA0);
  Wire.endTransmission();

  Wire.beginTransmission(HMC_ADDR);
  Wire.write(0x02);
  Wire.write(0x00);
  Wire.endTransmission();

  available = true;
  return true;
}

bool mag_read(float &mx, float &my, float &mz) {
  if (!available) return false;
  // data registers start at 0x03: X MSB, X LSB, Z MSB, Z LSB, Y MSB, Y LSB
  Wire.beginTransmission(HMC_ADDR);
  Wire.write(0x03);
  if (Wire.endTransmission() != 0) return false;
  Wire.requestFrom(HMC_ADDR, (uint8_t)6);
  if (Wire.available() < 6) return false;
  int16_t rx = (Wire.read() << 8) | Wire.read();
  int16_t rz = (Wire.read() << 8) | Wire.read();
  int16_t ry = (Wire.read() << 8) | Wire.read();

  mx = (float)rx - off_x;
  my = (float)ry - off_y;
  mz = (float)rz - off_z;
  return true;
}

float mag_get_heading(float roll_deg, float pitch_deg, float mx, float my, float mz) {
  // Convert to radians
  const float DEG2RAD = 0.017453292519943295f;
  float roll = roll_deg * DEG2RAD;
  float pitch = pitch_deg * DEG2RAD;

  // Tilt compensation
  float cosR = cosf(roll);
  float sinR = sinf(roll);
  float cosP = cosf(pitch);
  float sinP = sinf(pitch);

  float mx2 = mx * cosP + mz * sinP;
  float my2 = mx * sinR * sinP + my * cosR - mz * sinR * cosP;

  float heading = atan2f(-my2, mx2) * (180.0f / 3.14159265358979323846f);
  // wrap
  while (heading > 180.0f) heading -= 360.0f;
  while (heading <= -180.0f) heading += 360.0f;
  return heading;
}

void mag_set_offsets(float ox, float oy, float oz) {
  off_x = ox; off_y = oy; off_z = oz;
}
