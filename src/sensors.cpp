#include "sensors.h"

#include <Wire.h>
#include <Adafruit_BMP5xx.h>
#include <Adafruit_LSM6DSOX.h>

// Bosch's BMP3 driver, which ships inside the Adafruit BMP3XX library. We use it
// directly instead of the Adafruit_BMP3XX class: that class switches the sensor
// to one-shot (forced) mode on every reading, can block for 5 ms, and returns
// the previous measurement. Here the BMP388 runs continuously at 50 Hz and each
// read is a short register read.
#include "bmp3.h"

namespace {

constexpr float STANDARD_GRAVITY = 9.80665f;  // m/s^2 per g
constexpr float RAD_TO_DPS = 57.29578f;

Adafruit_BMP5xx bmp;
Adafruit_LSM6DSOX imu;
bool baroOk = false;
bool imuOk = false;
uint8_t imuAddr = 0;
uint8_t baroAddr = 0;

bmp3_dev bmp388 = {};
bool baro2Ok = false;
uint8_t baro2Addr = 0;
uint8_t baro2Bus = 0;  // address the driver talks to (intf_ptr points here)

// I2C glue for the Bosch driver.
BMP3_INTF_RET_TYPE bmp3Read(uint8_t reg, uint8_t* data, uint32_t len, void* intf) {
  uint8_t addr = *static_cast<uint8_t*>(intf);
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return -1;
  if (Wire.requestFrom(addr, (uint8_t)len) != len) return -1;
  for (uint32_t i = 0; i < len; i++) data[i] = (uint8_t)Wire.read();
  return BMP3_INTF_RET_SUCCESS;
}

BMP3_INTF_RET_TYPE bmp3Write(uint8_t reg, const uint8_t* data, uint32_t len, void* intf) {
  uint8_t addr = *static_cast<uint8_t*>(intf);
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(data, len);
  return Wire.endTransmission() == 0 ? BMP3_INTF_RET_SUCCESS : -1;
}

void bmp3DelayUs(uint32_t us, void*) { delayMicroseconds(us); }

bool initBaro() {
  // Adafruit BMP581 breakout answers at 0x47; 0x46 if its address jumper is cut.
  const uint8_t candidates[] = {0x47, 0x46};
  for (uint8_t addr : candidates) {
    if (bmp.begin(addr, &Wire)) {
      baroAddr = addr;
      break;
    }
  }
  if (baroAddr == 0) {
    return false;
  }
  // 50 Hz logging. 4x pressure oversampling is comfortably within what the
  // BMP581 supports at 50 Hz; a light IIR filter takes the edge off noise
  // without adding meaningful lag.
  bool ok = true;
  ok &= bmp.setTemperatureOversampling(BMP5XX_OVERSAMPLING_1X);
  ok &= bmp.setPressureOversampling(BMP5XX_OVERSAMPLING_4X);
  ok &= bmp.setIIRFilterCoeff(BMP5XX_IIR_FILTER_COEFF_1);
  ok &= bmp.setOutputDataRate(BMP5XX_ODR_50_HZ);
  ok &= bmp.setPowerMode(BMP5XX_POWERMODE_NORMAL);
  if (!ok) {
    Serial.println("# WARNING: BMP581 rejected a configuration setting");
  }
  return true;
}

bool initImu() {
  // Adafruit breakout defaults to 0x6A; 0x6B if the address jumper is bridged.
  const uint8_t candidates[] = {0x6A, 0x6B};
  for (uint8_t addr : candidates) {
    if (imu.begin_I2C(addr, &Wire)) {
      imuAddr = addr;
      break;
    }
  }
  if (imuAddr == 0) {
    return false;
  }
  imu.setAccelRange(LSM6DS_ACCEL_RANGE_16_G);
  imu.setGyroRange(LSM6DS_GYRO_RANGE_2000_DPS);
  imu.setAccelDataRate(LSM6DS_RATE_208_HZ);
  imu.setGyroDataRate(LSM6DS_RATE_208_HZ);

  // Read the ranges back so a mismatch is caught on the bench, not in flight data.
  if (imu.getAccelRange() != LSM6DS_ACCEL_RANGE_16_G) {
    Serial.println("# WARNING: IMU accel range readback is not 16 g!");
  }
  if (imu.getGyroRange() != LSM6DS_GYRO_RANGE_2000_DPS) {
    Serial.println("# WARNING: IMU gyro range readback is not 2000 dps!");
  }
  return true;
}

bool initBaro2() {
  // Adafruit BMP388 breakout answers at 0x77; 0x76 if SDO is tied to GND.
  const uint8_t candidates[] = {0x77, 0x76};
  bool found = false;
  for (uint8_t addr : candidates) {
    bmp388 = bmp3_dev{};
    baro2Bus = addr;
    bmp388.intf = BMP3_I2C_INTF;
    bmp388.intf_ptr = &baro2Bus;
    bmp388.read = bmp3Read;
    bmp388.write = bmp3Write;
    bmp388.delay_us = bmp3DelayUs;
    if (bmp3_init(&bmp388) == BMP3_OK) {  // checks the chip ID, resets, reads calibration
      found = true;
      break;
    }
  }
  if (!found) return false;

  // Same recipe as the BMP581: 4x pressure oversampling, 1x temperature, light
  // IIR filter, 50 Hz continuous. Conversion takes ~11 ms, inside the 20 ms period.
  bmp388.settings.press_en = BMP3_ENABLE;
  bmp388.settings.temp_en = BMP3_ENABLE;
  bmp388.settings.odr_filter.press_os = BMP3_OVERSAMPLING_4X;
  bmp388.settings.odr_filter.temp_os = BMP3_NO_OVERSAMPLING;
  bmp388.settings.odr_filter.iir_filter = BMP3_IIR_FILTER_COEFF_1;
  bmp388.settings.odr_filter.odr = BMP3_ODR_50_HZ;
  uint32_t sel = BMP3_SEL_PRESS_EN | BMP3_SEL_TEMP_EN | BMP3_SEL_PRESS_OS | BMP3_SEL_TEMP_OS |
                 BMP3_SEL_IIR_FILTER | BMP3_SEL_ODR;
  if (bmp3_set_sensor_settings(sel, &bmp388) != BMP3_OK) {
    Serial.println("# WARNING: BMP388 rejected its settings - logging without it");
    return false;
  }
  bmp388.settings.op_mode = BMP3_MODE_NORMAL;
  int8_t rslt = bmp3_set_op_mode(&bmp388);
  if (rslt != BMP3_OK) {
    Serial.printf("# WARNING: BMP388 wouldn't start continuous mode (%d) - logging without it\n",
                  rslt);
    return false;
  }
  delay(50);  // let the first conversions finish so the first reading is real
  baro2Addr = baro2Bus;
  return true;
}

}  // namespace

namespace sensors {

bool begin() {
  static bool wireStarted = false;
  if (!wireStarted) {
    Wire.begin(D4, D5);
    Wire.setClock(400000);
    wireStarted = true;
  }
  if (!baroOk) baroOk = initBaro();
  if (!imuOk) imuOk = initImu();
  if (!baro2Ok) baro2Ok = initBaro2();
  return baroOk;
}

bool baroPresent() { return baroOk; }
bool imuPresent() { return imuOk; }
bool baro2Present() { return baro2Ok; }
uint8_t imuAddress() { return imuAddr; }
uint8_t baroAddress() { return baroAddr; }
uint8_t baro2Address() { return baro2Addr; }

uint8_t presentFlags() {
  return (baroOk ? 0x01 : 0) | (imuOk ? 0x02 : 0) | (baro2Ok ? 0x04 : 0);
}

void scanBus(Stream& out) {
  bool seenBaro = false, seenImu = false, seenOther = false;
  int found = 0;
  out.print("# I2C scan:");
  for (uint8_t addr = 0x08; addr < 0x78; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() != 0) continue;
    found++;
    const char* what = "unknown";
    if (addr == 0x46 || addr == 0x47) { what = "BMP581"; seenBaro = true; }
    else if (addr == 0x6A || addr == 0x6B) { what = "LSM6DSOX"; seenImu = true; }
    else if (addr == 0x76 || addr == 0x77) { what = "BMP388"; seenOther = true; }
    else { seenOther = true; }
    out.printf(" 0x%02X (%s)", addr, what);
  }
  if (found == 0) out.print(" nothing answered");
  out.println();

  if (found == 0) {
    out.println("#   -> No device answers at all, but power LEDs can still be lit.");
    out.println("#      Suspect the data wires: SDA (blue) must be in the D4 column and");
    out.println("#      SCL (yellow) in the D5 column. Try swapping them.");
  } else if (!seenBaro && (seenImu || seenOther)) {
    out.println("#   -> The bus works but the BMP581 isn't answering. Reseat both QT plugs");
    out.println("#      on the BMP581 (they must click in) and check its power LED.");
  } else if (seenBaro) {
    out.println("#   -> The BMP581 answers the scan but didn't initialize. Power-cycle the");
    out.println("#      board (unplug USB for a few seconds) and try again.");
  }
}

bool read(Sample& s) {
  s.t_ms = millis();

  s.baro_ok = baroOk && bmp.performReading();
  if (s.baro_ok) {
    s.pressure_hpa = bmp.pressure;   // library reports hPa
    s.temp_c = bmp.temperature;
  } else {
    s.pressure_hpa = NAN;
    s.temp_c = NAN;
  }

  sensors_event_t accel, gyro, imuTemp;
  s.imu_ok = imuOk && imu.getEvent(&accel, &gyro, &imuTemp);
  if (s.imu_ok) {
    s.accel_g[0] = accel.acceleration.x / STANDARD_GRAVITY;
    s.accel_g[1] = accel.acceleration.y / STANDARD_GRAVITY;
    s.accel_g[2] = accel.acceleration.z / STANDARD_GRAVITY;
    s.gyro_dps[0] = gyro.gyro.x * RAD_TO_DPS;
    s.gyro_dps[1] = gyro.gyro.y * RAD_TO_DPS;
    s.gyro_dps[2] = gyro.gyro.z * RAD_TO_DPS;
  } else {
    for (int i = 0; i < 3; i++) {
      s.accel_g[i] = NAN;
      s.gyro_dps[i] = NAN;
    }
  }

  s.baro2_ok = false;
  s.pressure2_hpa = NAN;
  s.temp2_c = NAN;
  if (baro2Ok) {
    bmp3_data d;
    if (bmp3_get_sensor_data(BMP3_PRESS | BMP3_TEMP, &d, &bmp388) == BMP3_OK) {
      float p = (float)(d.pressure / 100.0);  // driver reports Pa
      // Reject impossible values (e.g. a glitched read) rather than log them.
      if (p > 300.0f && p < 1200.0f) {
        s.pressure2_hpa = p;
        s.temp2_c = (float)d.temperature;
        s.baro2_ok = true;
      }
    }
  }
  return s.baro_ok;
}

}  // namespace sensors
