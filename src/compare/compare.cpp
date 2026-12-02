// NMLI AVBOARD - barometer comparison: BMP581 vs BMP388
// Board: Seeed XIAO ESP32-C3. Build env: sensor_compare
//   pio run -e sensor_compare -t upload   (or pick env:sensor_compare in VS Code)
//
// Both sensors share the I2C bus: SDA -> D4, SCL -> D5, 3V3, GND.
//   BMP581   at 0x47
//   BMP388   at 0x77 (default) or 0x76 (SDO tied to GND)
//
// Both sensors use the same settings so the comparison is fair:
//   pressure oversampling 8x, temperature 2x, IIR filter OFF, 25 Hz.
// IIR is off on purpose: we want each sensor's raw noise, not smoothed data.
//
// Output (115200 baud):
//   - CSV data lines:  t_ms,p581_hPa,p388_hPa,t581_C,t388_C
//   - Lines starting with '#' are comments/stats (ignored by the plot script).
//   - Every ~10 s a '# stats' line reports each sensor's noise and the offset
//     between them.
//
// UNITS TRAP (worth showing new members): the two Adafruit libraries disagree.
//   Adafruit_BMP5xx  .pressure is in hPa
//   Adafruit_BMP3XX  .pressure is in Pa
// This sketch converts the BMP388 to hPa before printing.
//
// Tips for clean data: keep both boards side by side, out of drafts (an
// upside-down cup over the breadboard helps), and don't touch them while
// logging. Lift both together ~1 m to see them respond to a known height change.

#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <Adafruit_BMP5xx.h>
#include <Adafruit_BMP3XX.h>

static const uint32_t SAMPLE_INTERVAL_MS = 40;  // 25 Hz
static const uint32_t STATS_EVERY = 250;        // samples per stats line (~10 s)
static const uint32_t WARMUP_SAMPLES = 25;      // discard the first ~1 s
static const float SEA_LEVEL_HPA = 1013.25f;

Adafruit_BMP5xx bmp581;
Adafruit_BMP3XX bmp388;
uint8_t addr388 = 0;

// Running mean / standard deviation (Welford's method: numerically stable even
// when the mean is large, like ~101,300 Pa).
struct RunningStats {
  uint32_t n = 0;
  double mean = 0.0;
  double m2 = 0.0;

  void add(double x) {
    n++;
    double delta = x - mean;
    mean += delta / n;
    m2 += delta * (x - mean);
  }
  double stddev() const { return (n > 1) ? sqrt(m2 / (n - 1)) : 0.0; }
  void reset() { n = 0; mean = 0.0; m2 = 0.0; }
};

RunningStats p581Pa, p388Pa, alt581, alt388, diffPa;

static double pressureToAltitudeM(double pressureHpa) {
  return 44330.0 * (1.0 - pow(pressureHpa / SEA_LEVEL_HPA, 0.1903));
}

static bool init581() {
  if (!bmp581.begin(BMP5XX_ALTERNATIVE_ADDRESS, &Wire)) {  // 0x47
    return false;
  }
  bmp581.setTemperatureOversampling(BMP5XX_OVERSAMPLING_2X);
  bmp581.setPressureOversampling(BMP5XX_OVERSAMPLING_8X);
  bmp581.setIIRFilterCoeff(BMP5XX_IIR_FILTER_BYPASS);
  bmp581.setOutputDataRate(BMP5XX_ODR_25_HZ);
  bmp581.setPowerMode(BMP5XX_POWERMODE_NORMAL);
  return true;
}

static bool init388() {
  const uint8_t candidates[] = {0x77, 0x76};
  for (uint8_t addr : candidates) {
    if (bmp388.begin_I2C(addr, &Wire)) {
      addr388 = addr;
      break;
    }
  }
  if (addr388 == 0) {
    return false;
  }
  bmp388.setTemperatureOversampling(BMP3_OVERSAMPLING_2X);
  bmp388.setPressureOversampling(BMP3_OVERSAMPLING_8X);
  bmp388.setIIRFilterCoeff(BMP3_IIR_FILTER_DISABLE);
  bmp388.setOutputDataRate(BMP3_ODR_25_HZ);
  return true;
}

static void printStats() {
  Serial.printf(
      "# stats n=%lu | BMP581 noise: %.1f cm (%.2f Pa) | BMP388 noise: %.1f cm (%.2f Pa)"
      " | mean offset 581-388: %+.1f Pa (%+.2f m)\n",
      (unsigned long)alt581.n,
      alt581.stddev() * 100.0, p581Pa.stddev(),
      alt388.stddev() * 100.0, p388Pa.stddev(),
      diffPa.mean, alt581.mean - alt388.mean);
  p581Pa.reset();
  p388Pa.reset();
  alt581.reset();
  alt388.reset();
  diffPa.reset();
}

void setup() {
  Serial.begin(115200);
  uint32_t start = millis();
  while (!Serial && (millis() - start) < 3000) {
    delay(10);
  }

  Serial.println("# NMLI AVBOARD - barometer comparison (BMP581 vs BMP388)");

  Wire.begin(D4, D5);
  Wire.setClock(400000);

  while (!init581()) {
    Serial.println("# BMP581 not found at 0x47 - check wiring. Retrying in 1 s...");
    delay(1000);
  }
  Serial.println("# BMP581 found at 0x47");

  while (!init388()) {
    Serial.println("# BMP388 not found at 0x77/0x76 - check wiring. Retrying in 1 s...");
    delay(1000);
  }
  Serial.printf("# BMP388 found at 0x%02X\n", addr388);
  Serial.println("# settings: pressure OSR 8x, temp OSR 2x, IIR off, 25 Hz");
  Serial.println("t_ms,p581_hPa,p388_hPa,t581_C,t388_C");
}

void loop() {
  static uint32_t lastSample = 0;
  static uint32_t samples = 0;

  uint32_t now = millis();
  if (now - lastSample < SAMPLE_INTERVAL_MS) return;
  lastSample = now;

  bool ok581 = bmp581.performReading();
  bool ok388 = bmp388.performReading();
  if (!ok581 || !ok388) {
    Serial.printf("# read error (581 %s, 388 %s)\n", ok581 ? "ok" : "FAIL",
                  ok388 ? "ok" : "FAIL");
    return;
  }

  double p581Hpa = bmp581.pressure;           // already hPa
  double p388Hpa = bmp388.pressure / 100.0;   // Pa -> hPa (units trap!)

  samples++;
  if (samples <= WARMUP_SAMPLES) return;

  Serial.printf("%lu,%.4f,%.4f,%.2f,%.2f\n", (unsigned long)now, p581Hpa,
                p388Hpa, bmp581.temperature, bmp388.temperature);

  p581Pa.add(p581Hpa * 100.0);
  p388Pa.add(p388Hpa * 100.0);
  alt581.add(pressureToAltitudeM(p581Hpa));
  alt388.add(pressureToAltitudeM(p388Hpa));
  diffPa.add((p581Hpa - p388Hpa) * 100.0);

  if (alt581.n >= STATS_EVERY) {
    printStats();
  }
}
