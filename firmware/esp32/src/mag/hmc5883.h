#ifndef HMC5883_H
#define HMC5883_H

#include <Arduino.h>

// Initialize HMC5883. Returns true if device detected and initialized.
bool mag_begin();

// Read latest magnetometer values (raw ints converted to float). Returns true on success.
bool mag_read(float &mx, float &my, float &mz);

// Compute tilt-compensated heading (degrees) from mag vector and given roll/pitch (deg).
float mag_get_heading(float roll_deg, float pitch_deg, float mx, float my, float mz);

// Set simple offsets (hard-iron) in sensor units
void mag_set_offsets(float ox, float oy, float oz);

#endif // HMC5883_H
