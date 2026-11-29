// NMLI AVBOARD - hello world + I2C scanner
// Board: Seeed XIAO ESP32-C3
// BMP581 wiring: SDA -> D4 (GPIO6), SCL -> D5 (GPIO7), V+ -> 3V3, GND -> GND
//
// Expected scan result: 0x47 (BMP581), plus 0x6A if the LSM6DSOX IMU is fitted.

#include <Arduino.h>
#include <Wire.h>

static const uint32_t SCAN_INTERVAL_MS = 5000;

static void scanI2C() {
  Serial.println("Scanning I2C bus...");
  uint8_t found = 0;

  for (uint8_t addr = 0x08; addr < 0x78; addr++) {
    Wire.beginTransmission(addr);
    uint8_t err = Wire.endTransmission();

    if (err == 0) {
      Serial.printf("  Device found at 0x%02X", addr);
      if (addr == 0x47) Serial.print("  <- BMP581");
      if (addr == 0x46) Serial.print("  <- BMP581 (alternate address, SDO pulled low)");
      if (addr == 0x6A) Serial.print("  <- LSM6DSOX IMU");
      if (addr == 0x6B) Serial.print("  <- LSM6DSOX IMU (alternate address)");
      Serial.println();
      found++;
    } else if (err == 4) {
      Serial.printf("  Unknown error at 0x%02X\n", addr);
    }
  }

  if (found == 0) {
    Serial.println("  No I2C devices found. Check wiring: SDA=D4, SCL=D5, 3V3, GND.");
  } else {
    Serial.printf("  %u device(s) found.\n", found);
  }
  Serial.println();
}

void setup() {
  Serial.begin(115200);

  // USB CDC: wait up to 3 s for the serial monitor so the first lines aren't lost.
  uint32_t start = millis();
  while (!Serial && (millis() - start) < 3000) {
    delay(10);
  }

  Serial.println();
  Serial.println("=================================");
  Serial.println(" NMLI AVBOARD - hello world");
  Serial.println(" Seeed XIAO ESP32-C3");
  Serial.println("=================================");
  Serial.printf("Chip: %s rev %d, %d core(s), %lu MHz\n",
                ESP.getChipModel(), ESP.getChipRevision(),
                ESP.getChipCores(), (unsigned long)ESP.getCpuFreqMHz());
  Serial.printf("Flash: %lu bytes\n", (unsigned long)ESP.getFlashChipSize());
  Serial.println();

  Wire.begin(D4, D5);  // SDA = D4 (GPIO6), SCL = D5 (GPIO7)
  Wire.setClock(100000);

  scanI2C();
}

void loop() {
  static uint32_t lastScan = 0;
  if (millis() - lastScan >= SCAN_INTERVAL_MS) {
    lastScan = millis();
    Serial.printf("[%lu s] alive\n", (unsigned long)(millis() / 1000));
    scanI2C();
  }
}
