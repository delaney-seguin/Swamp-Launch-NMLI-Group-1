// Bench tool: live sensor readout (BMP581 + LSM6DSOX), no logging.
// Build env: sensor_readout   (pio run -e sensor_readout -t upload)
// The flight logger has the same readout built in - type 'live'.

// NMLI AVBOARD - BMP581 + LSM6DSOX sensor read (step 5 + IMU)
// Board: Seeed XIAO ESP32-C3
// I2C bus: SDA -> D4 (GPIO6), SCL -> D5 (GPIO7), V+ -> 3V3, GND -> GND
//   XIAO --(QT-to-header cable)--> BMP581 --(QT-to-QT cable)--> LSM6DSOX
//
// Prints pressure, temperature, altitude, acceleration and rotation at 5 Hz:
//   - MSL altitude uses the standard sea-level pressure (1013.25 hPa), so it is
//     only approximate - it drifts with the weather.
//   - AGL altitude is relative to the pressure averaged at power-on. This is the
//     number that matters for the flight logger.
//   - Acceleration is in g, rotation in deg/s. |a| is the total acceleration.
//
// Sanity checks:
//   - Pressure ~1013 hPa near sea level; AGL near 0 m on the bench.
//   - IMU flat on the table: az ~ +1.00 g, ax/ay ~ 0, |a| ~ 1.00 g.
//     |a| reading ~0.5 g or ~2 g means the configured accel range doesn't match
//     what the code assumes - stop and fix before flying.
//   - Gyro near 0 deg/s when still; rotate the board and the matching axis moves.
//
// If the IMU isn't found the barometer keeps running and IMU columns read "--".

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_BMP5xx.h>
#include <Adafruit_LSM6DSOX.h>

static const float SEA_LEVEL_HPA = 1013.25f;
static const uint32_t PRINT_INTERVAL_MS = 200;   // 5 Hz output
static const int BASELINE_SAMPLES = 50;
static const float M_TO_FT = 3.28084f;
static const float STANDARD_GRAVITY = 9.80665f;  // m/s^2 per g
static const float RAD_TO_DPS = 57.29578f;

Adafruit_BMP5xx bmp;
Adafruit_LSM6DSOX imu;
bool imuOk = false;
uint8_t imuAddress = 0;

float groundPressureHpa = SEA_LEVEL_HPA;
float groundAltitudeM = 0.0f;

// Barometric formula (same as the library's readAltitude), but applied to a
// pressure we already have instead of triggering a new reading.
static float pressureToAltitudeM(float pressureHpa, float referenceHpa) {
  return 44330.0f * (1.0f - powf(pressureHpa / referenceHpa, 0.1903f));
}

static bool initBaro() {
  if (!bmp.begin(BMP5XX_ALTERNATIVE_ADDRESS, &Wire)) {  // 0x47 (library default is 0x46)
    return false;
  }
  bmp.setTemperatureOversampling(BMP5XX_OVERSAMPLING_2X);
  bmp.setPressureOversampling(BMP5XX_OVERSAMPLING_8X);
  bmp.setIIRFilterCoeff(BMP5XX_IIR_FILTER_COEFF_3);
  bmp.setOutputDataRate(BMP5XX_ODR_25_HZ);
  bmp.setPowerMode(BMP5XX_POWERMODE_NORMAL);
  return true;
}

static bool initImu() {
  // Adafruit breakout defaults to 0x6A; 0x6B if the address jumper is bridged.
  const uint8_t candidates[] = {0x6A, 0x6B};
  for (uint8_t addr : candidates) {
    if (imu.begin_I2C(addr, &Wire)) {
      imuAddress = addr;
      break;
    }
  }
  if (imuAddress == 0) {
    return false;
  }

  imu.setAccelRange(LSM6DS_ACCEL_RANGE_16_G);      // max for this chip
  imu.setGyroRange(LSM6DS_GYRO_RANGE_2000_DPS);
  imu.setAccelDataRate(LSM6DS_RATE_104_HZ);        // bench rate; raise for flight
  imu.setGyroDataRate(LSM6DS_RATE_104_HZ);

  // Read the range back so a config mismatch is caught here, not in flight data.
  if (imu.getAccelRange() != LSM6DS_ACCEL_RANGE_16_G) {
    Serial.println("WARNING: IMU accel range readback is not 16 g!");
  }
  if (imu.getGyroRange() != LSM6DS_GYRO_RANGE_2000_DPS) {
    Serial.println("WARNING: IMU gyro range readback is not 2000 dps!");
  }
  return true;
}

static void measureBaseline() {
  Serial.print("Measuring ground pressure baseline");
  delay(500);  // let the IIR filter settle

  double sum = 0;
  int good = 0;
  for (int i = 0; i < BASELINE_SAMPLES; i++) {
    if (bmp.performReading()) {
      sum += bmp.pressure;
      good++;
    }
    if (i % 10 == 0) Serial.print(".");
    delay(40);
  }
  Serial.println();

  if (good > 0) {
    groundPressureHpa = (float)(sum / good);
  }
  groundAltitudeM = pressureToAltitudeM(groundPressureHpa, SEA_LEVEL_HPA);
  Serial.printf("Ground pressure: %.2f hPa (%d samples), approx %.1f m MSL\n\n",
                groundPressureHpa, good, groundAltitudeM);
}

static void printHeader() {
  Serial.println("  Press    Temp    AGL   |  ax     ay     az    |a|  |  gx      gy      gz");
  Serial.println("  (hPa)    (C)     (m)   |  (g)    (g)    (g)   (g)  |  (dps)   (dps)   (dps)");
}

void setup() {
  Serial.begin(115200);
  uint32_t start = millis();
  while (!Serial && (millis() - start) < 3000) {
    delay(10);
  }

  Serial.println();
  Serial.println("=========================================");
  Serial.println(" NMLI AVBOARD - BMP581 + LSM6DSOX readout");
  Serial.println("=========================================");

  Wire.begin(D4, D5);
  Wire.setClock(400000);

  while (!initBaro()) {
    Serial.println("BMP581 not found at 0x47 - check wiring. Retrying in 1 s...");
    delay(1000);
  }
  Serial.println("BMP581 found at 0x47.");

  imuOk = initImu();
  if (imuOk) {
    Serial.printf("LSM6DSOX found at 0x%02X (accel +/-16 g, gyro +/-2000 dps).\n",
                  imuAddress);
  } else {
    Serial.println("LSM6DSOX not found at 0x6A/0x6B - continuing with barometer only.");
    Serial.println("  Check the QT-to-QT cable between the BMP581 and the IMU.");
  }

  measureBaseline();
}

void loop() {
  static uint32_t lastPrint = 0;
  static uint32_t lines = 0;

  if (millis() - lastPrint < PRINT_INTERVAL_MS) return;
  lastPrint = millis();

  if (!bmp.performReading()) {
    Serial.println("Baro read failed");
    return;
  }

  float pressure = bmp.pressure;       // hPa
  float temperature = bmp.temperature; // deg C
  float altAglM = pressureToAltitudeM(pressure, SEA_LEVEL_HPA) - groundAltitudeM;

  if (lines % 25 == 0) printHeader();  // keep the header visible while scrolling
  lines++;

  Serial.printf("  %7.2f  %5.1f  %6.2f |", pressure, temperature, altAglM);

  sensors_event_t accel, gyro, imuTemp;
  if (imuOk && imu.getEvent(&accel, &gyro, &imuTemp)) {
    float ax = accel.acceleration.x / STANDARD_GRAVITY;
    float ay = accel.acceleration.y / STANDARD_GRAVITY;
    float az = accel.acceleration.z / STANDARD_GRAVITY;
    float amag = sqrtf(ax * ax + ay * ay + az * az);
    Serial.printf(" %6.2f %6.2f %6.2f %5.2f | %7.1f %7.1f %7.1f\n",
                  ax, ay, az, amag,
                  gyro.gyro.x * RAD_TO_DPS,
                  gyro.gyro.y * RAD_TO_DPS,
                  gyro.gyro.z * RAD_TO_DPS);
  } else {
    Serial.println("   --     --     --    --  |    --      --      --");
  }

  if (pressure > 2000.0f) {
    Serial.println("  WARNING: pressure looks like Pa, not hPa - check units");
  }
}
