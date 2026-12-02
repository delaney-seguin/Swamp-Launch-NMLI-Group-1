// NMLI AVBOARD - flight data logger
// Board: Seeed XIAO ESP32-C3
// I2C bus: SDA -> D4, SCL -> D5, V+ -> 3V3, GND -> GND
//   BMP581 (0x47, flight detection) + LSM6DSOX (0x6A) + BMP388 (0x77, optional
//   second barometer, logged only) all share the one bus.
//
// Samples the barometer and IMU at 50 Hz. On power-up the board ARMS itself:
// it waits on the pad, detects the launch, records the flight (including the
// 2 s before launch) to onboard flash, and closes the file after landing.
// No laptop is needed at the field. See flight.h for the detection rules and
// flightlog.h for the storage rules.
//
// Serial commands (115200 baud, press Enter after each):
//   help             this list
//   status           sensors, flight state, storage space
//   arm              wait for a launch and record it automatically (pad mode:
//                    a bump that never climbs above 10 m is kept as a file,
//                    then the board re-arms itself)
//   arm test         same, but every trigger ends in LANDED - for shake tests
//   disarm           bench mode: no automatic recording
//   launch           (armed) pretend a launch was just detected - for bench tests
//   start / stop     (disarmed) record manually
//   list             list saved flights
//   dump [n]         print flight n (or the latest) as CSV
//   delete <n>       delete flight n
//   live             toggle a 5 Hz live readout
//   format YES       ERASE ALL FLIGHTS and re-initialize storage

#include <Arduino.h>

#include "flight.h"
#include "flightlog.h"
#include "sensors.h"

namespace {

constexpr uint32_t SAMPLE_PERIOD_MS = flight::SAMPLE_PERIOD_MS;  // 50 Hz
constexpr uint32_t LIVE_PERIOD_MS = 200;                         // 5 Hz readout
constexpr int BASELINE_SAMPLES = 25;                             // 0.5 s average

bool liveMode = false;
uint32_t nextSampleMs = 0;
uint32_t lateSamples = 0;  // samples taken more than one period late
uint32_t baroErrors = 0;
uint32_t baro2Errors = 0;

bool manualAllowed() {
  return flight::state() == flight::State::DISARMED || flight::state() == flight::State::LANDED;
}

void printHelp() {
  Serial.println("# commands: help | status | arm | arm test | disarm | launch | start | stop |"
                 " list | dump [n] | delete <n> | live | format YES");
}

// Averages pressure over BASELINE_SAMPLES readings (blocks ~0.5 s).
float measureGroundPressure() {
  double sum = 0;
  int good = 0;
  for (int i = 0; i < BASELINE_SAMPLES; i++) {
    Sample s;
    if (sensors::read(s)) {
      sum += s.pressure_hpa;
      good++;
    }
    delay(SAMPLE_PERIOD_MS);
  }
  return good > 0 ? (float)(sum / good) : NAN;
}

void printStatus() {
  Serial.printf("# sensors: BMP581 %s, IMU %s", sensors::baroPresent() ? "OK" : "MISSING",
                sensors::imuPresent() ? "OK" : "not found");
  if (sensors::imuPresent()) Serial.printf(" (0x%02X)", sensors::imuAddress());
  Serial.printf(", BMP388 %s", sensors::baro2Present() ? "OK" : "not found");
  if (sensors::baro2Present()) Serial.printf(" (0x%02X)", sensors::baro2Address());
  Serial.println();
  Serial.printf("# sampling: 50 Hz, %lu late samples, %lu BMP581 read errors", (unsigned long)lateSamples,
                (unsigned long)baroErrors);
  if (sensors::baro2Present()) Serial.printf(", %lu BMP388 read errors", (unsigned long)baro2Errors);
  Serial.println(" since boot");
  flight::printStatus(Serial);
  flightlog::printStatus(Serial);
}

void startRecording() {
  if (!manualAllowed()) {
    Serial.println("# the board is ARMED or in flight - type 'disarm' first for manual recording");
    return;
  }
  if (!flightlog::mounted()) {
    Serial.println("# can't record: storage not mounted (see 'status')");
    return;
  }
  if (flightlog::logging()) {
    Serial.printf("# already recording %s\n", flightlog::currentName());
    return;
  }
  Serial.println("# measuring ground pressure - keep the board still...");
  float ground = measureGroundPressure();
  if (isnan(ground)) {
    Serial.println("# can't record: barometer not reading");
    return;
  }
  if (flightlog::start(SAMPLE_PERIOD_MS, ground, sensors::presentFlags())) {
    Serial.printf("# RECORDING %s (ground %.2f hPa)\n", flightlog::currentName(), ground);
    nextSampleMs = millis();
  } else {
    Serial.println("# couldn't create a flight file");
  }
}

void stopRecording() {
  if (!manualAllowed()) {
    Serial.println("# a flight is being recorded automatically - it stops on landing");
    return;
  }
  if (!flightlog::logging()) {
    Serial.println("# not recording");
    return;
  }
  uint32_t n = flightlog::recordsWritten();
  uint32_t maxMs = flightlog::maxWriteMs();
  if (flightlog::stop()) {
    Serial.printf("# stopped: %lu records saved (longest flash write %lu ms)\n",
                  (unsigned long)n, (unsigned long)maxMs);
  } else {
    Serial.println("# stopped, but the last write failed - check 'list'");
  }
}

void handleCommand(char* line) {
  // Split "cmd arg"
  char* cmd = line;
  while (*cmd == ' ') cmd++;
  char* arg = strchr(cmd, ' ');
  if (arg) {
    *arg++ = '\0';
    while (*arg == ' ') arg++;
  }
  for (char* c = cmd; *c; c++) *c = tolower(*c);
  if (*cmd == '\0') return;

  bool inFlight = flight::state() == flight::State::FLIGHT;

  if (strcmp(cmd, "help") == 0) {
    printHelp();
  } else if (strcmp(cmd, "status") == 0) {
    printStatus();
  } else if (strcmp(cmd, "arm") == 0) {
    bool test = arg && (strcmp(arg, "test") == 0 || strcmp(arg, "TEST") == 0);
    if (inFlight) {
      Serial.println("# already in flight");
    } else if (arg && *arg && !test) {
      Serial.println("# usage: arm   or   arm test");
    } else {
      flight::arm(test);
      if (flight::state() == flight::State::PAD) {
        Serial.println(test ? "# ARMED (TEST MODE) - any trigger ends in LANDED. 'arm' or a power"
                              " cycle returns to normal pad mode."
                            : "# ARMED - settling for 2 s, then watching for launch");
      }
    }
  } else if (strcmp(cmd, "disarm") == 0) {
    if (inFlight) {
      Serial.println("# can't disarm in flight - recording stops on landing");
    } else {
      flight::disarm();
      Serial.println("# DISARMED - bench mode, nothing records automatically");
    }
  } else if (strcmp(cmd, "launch") == 0) {
    if (flight::forceLaunch()) {
      Serial.println("# simulated launch on the next sample");
    } else {
      Serial.println("# 'launch' only works while ARMED on the pad (type 'arm')");
    }
  } else if (strcmp(cmd, "start") == 0) {
    startRecording();
  } else if (strcmp(cmd, "stop") == 0) {
    stopRecording();
  } else if (strcmp(cmd, "list") == 0) {
    Serial.println("# flights:");
    flightlog::list(Serial);
  } else if (strcmp(cmd, "dump") == 0) {
    if (flight::state() == flight::State::PAD) {
      Serial.println("# note: launch detection pauses while dumping");
    }
    // The USB serial port drops output if the PC doesn't collect it within the
    // TX timeout (100 ms by default). Wait longer during a dump so no lines are
    // lost, then restore the short timeout: with no PC attached (in flight), a
    // long timeout would stall the logger on every print.
    Serial.setTxTimeoutMs(1000);
    flightlog::dump(arg, Serial);
    Serial.setTxTimeoutMs(100);
  } else if (strcmp(cmd, "delete") == 0) {
    if (arg == nullptr || *arg == '\0') {
      Serial.println("# usage: delete <n>   (e.g. delete 3)");
    } else if (inFlight) {
      Serial.println("# not during a flight");
    } else if (flightlog::remove(arg)) {
      Serial.printf("# deleted %s\n", arg);
    } else {
      Serial.println("# couldn't delete (no such flight, or it's recording)");
    }
  } else if (strcmp(cmd, "live") == 0) {
    liveMode = !liveMode;
    Serial.printf("# live readout %s\n", liveMode ? "ON" : "OFF");
  } else if (strcmp(cmd, "format") == 0) {
    if (arg && strcmp(arg, "YES") == 0) {
      if (!manualAllowed() || flightlog::logging()) {
        Serial.println("# 'disarm' (and 'stop' any recording) first");
      } else {
        Serial.println("# formatting - all flights will be erased...");
        Serial.println(flightlog::format() ? "# storage formatted and mounted - type 'arm' to arm"
                                           : "# FORMAT FAILED");
      }
    } else {
      Serial.println("# this ERASES ALL FLIGHTS. Type 'format YES' (capital YES) to confirm.");
    }
  } else {
    Serial.printf("# unknown command '%s'\n", cmd);
    printHelp();
  }
}

void pollSerial() {
  static char line[64];
  static size_t len = 0;
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n') {
      if (len > 0) {
        line[len] = '\0';
        handleCommand(line);
        len = 0;
      }
    } else if (len < sizeof(line) - 1) {
      line[len++] = c;
    }
  }
}

void printLive(const Sample& s) {
  static uint32_t lines = 0;
  if (lines++ % 25 == 0) {
    Serial.println("#  Press    Temp    AGL   |  ax     ay     az    |a|  |  gx      gy      gz    | BMP388");
    Serial.println("#  (hPa)    (C)     (m)   |  (g)    (g)    (g)   (g)  |  (dps)   (dps)   (dps) | (hPa)");
  }
  bool manualRec = flightlog::logging() && manualAllowed();
  float ref = manualRec ? flightlog::groundPressureHpa() : flight::groundPressureHpa();
  if (isnan(ref)) ref = s.pressure_hpa;
  float agl = pressureToAltitudeM(s.pressure_hpa, ref);
  const char* tag = flightlog::logging() ? "  [REC]" : "";
  Serial.printf("#  %7.2f  %5.1f  %6.2f |", s.pressure_hpa, s.temp_c, agl);
  if (s.imu_ok) {
    float amag = sqrtf(s.accel_g[0] * s.accel_g[0] + s.accel_g[1] * s.accel_g[1] +
                       s.accel_g[2] * s.accel_g[2]);
    Serial.printf(" %6.2f %6.2f %6.2f %5.2f | %7.1f %7.1f %7.1f |", s.accel_g[0], s.accel_g[1],
                  s.accel_g[2], amag, s.gyro_dps[0], s.gyro_dps[1], s.gyro_dps[2]);
  } else {
    Serial.print("   --     --     --    --  |    --      --      --   |");
  }
  if (s.baro2_ok) {
    Serial.printf(" %7.2f%s\n", s.pressure2_hpa, tag);
  } else {
    Serial.printf("    --  %s\n", tag);
  }
}

}  // namespace

void setup() {
  Serial.begin(115200);
  uint32_t start = millis();
  while (!Serial && (millis() - start) < 3000) {
    delay(10);
  }

  Serial.println();
  Serial.println("# =========================================");
  Serial.println("#  NMLI AVBOARD flight logger");
  Serial.println("# =========================================");

  uint32_t attempts = 0;
  while (!sensors::begin()) {
    // Scan on the first failure and every 5th retry after that, so the output
    // explains what's wrong without flooding the monitor.
    if (attempts % 5 == 0) {
      Serial.println("# BMP581 not found at 0x47/0x46.");
      sensors::scanBus(Serial);
    }
    attempts++;
    Serial.println("# retrying in 1 s...");
    delay(1000);
  }
  Serial.printf("# BMP581 OK at 0x%02X\n", sensors::baroAddress());
  if (sensors::imuPresent()) {
    Serial.printf("# LSM6DSOX OK at 0x%02X (+/-16 g, +/-2000 dps)\n", sensors::imuAddress());
  } else {
    Serial.println("# LSM6DSOX not found - launch detection will use altitude only");
  }
  if (sensors::baro2Present()) {
    Serial.printf("# BMP388 OK at 0x%02X (second barometer - logged, not used for detection)\n",
                  sensors::baro2Address());
  } else {
    Serial.println("# BMP388 not found - logging without it");
  }

  if (flightlog::begin()) {
    Serial.println("# storage mounted");
    flight::arm();
    Serial.println("# ARMED - will record automatically on launch. Type 'disarm' for bench work,");
    Serial.println("#   or 'arm test' for shake tests (a bump then stays LANDED instead of re-arming).");
  } else {
    Serial.println("# storage NOT mounted. If this is a new board, type 'format YES'.");
    Serial.println("#   (The logger never formats on its own, so a reset can't erase a flight.)");
    Serial.println("# NOT ARMED - nothing will be recorded until storage is set up");
  }

  printStatus();
  printHelp();
  nextSampleMs = millis();
}

void loop() {
  pollSerial();

  uint32_t now = millis();
  if ((int32_t)(now - nextSampleMs) < 0) return;

  // Keep a fixed 50 Hz schedule. If a flash write stalled us by more than a
  // period, count it and resync instead of firing a burst of catch-up samples.
  // Each record carries its own timestamp, so gaps show up in the data.
  nextSampleMs += SAMPLE_PERIOD_MS;
  if ((int32_t)(now - nextSampleMs) > (int32_t)SAMPLE_PERIOD_MS) {
    lateSamples++;
    nextSampleMs = now + SAMPLE_PERIOD_MS;
  }

  Sample s;
  if (!sensors::read(s)) baroErrors++;
  if (sensors::baro2Present() && !s.baro2_ok) baro2Errors++;

  // Automatic detection and recording (pad / flight / landed).
  flight::update(s);

  // Manual recording from 'start' (only possible while disarmed or landed).
  if (manualAllowed() && flightlog::logging()) {
    flightlog::append(s);
  }

  static uint32_t lastLive = 0;
  if (liveMode && now - lastLive >= LIVE_PERIOD_MS) {
    lastLive = now;
    printLive(s);
  }
}
