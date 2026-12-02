// Sensor layer: BMP581 barometer (required) + LSM6DSOX IMU (optional)
// + BMP388 second barometer (optional, logged only - flight detection uses the BMP581).
#pragma once

#include <Arduino.h>
#include <math.h>

struct Sample {
  uint32_t t_ms;
  float pressure_hpa;
  float temp_c;
  float accel_g[3];   // x, y, z in g
  float gyro_dps[3];  // x, y, z in deg/s
  bool baro_ok;
  bool imu_ok;
  float pressure2_hpa;  // BMP388
  float temp2_c;
  bool baro2_ok;
};

namespace sensors {

// Initializes the I2C bus and the sensors. Returns true if the BMP581 was
// found (the IMU and BMP388 are optional - check imuPresent()/baro2Present()).
bool begin();

bool baroPresent();
bool imuPresent();
bool baro2Present();
uint8_t imuAddress();
uint8_t baroAddress();
uint8_t baro2Address();

// Which sensors were found: bit0 = BMP581, bit1 = IMU, bit2 = BMP388.
// Stored in each flight file's header.
uint8_t presentFlags();

// Lists every address that answers on the I2C bus, names the ones we expect,
// and prints a likely cause when the barometer is missing.
void scanBus(Stream& out);

// Reads all sensors into s. Returns false if the BMP581 read failed.
bool read(Sample& s);

}  // namespace sensors

// Barometric formula. With referenceHpa = ground pressure this gives height
// above the pad; with 1013.25 it gives approximate height above sea level.
inline float pressureToAltitudeM(float pressureHpa, float referenceHpa) {
  return 44330.0f * (1.0f - powf(pressureHpa / referenceHpa, 0.1903f));
}
