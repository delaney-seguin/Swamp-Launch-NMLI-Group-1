// Flight log storage on the XIAO's onboard flash (LittleFS).
//
// Rules this module follows:
//   - It NEVER formats or erases on its own. A brownout reset from the ejection
//     charge must not wipe the flight. Erasing only happens on explicit command.
//     (The one exception lives in flight.cpp: a false-trigger file that never
//     got above 10 m is deleted if storage is nearly full, to make room.)
//   - Every recording goes to a new file: flight_001.bin, flight_002.bin, ...
//   - Samples are buffered in RAM and written about every 0.5 s, followed by a
//     flush so the data survives a sudden power loss (at most ~0.5 s is lost).
//
// File format (little-endian, packed):
//   Header (32 bytes) followed by Record repeated.
//   Version 2 (current): 48-byte records with the BMP388 at the end.
//   Version 1 (before the BMP388): 40-byte records = the first 40 bytes of a
//   version 2 record. 'list' and 'dump' still read version 1 files.
#pragma once

#include <Arduino.h>
#include "sensors.h"

namespace flightlog {

constexpr uint16_t FORMAT_VERSION = 2;
constexpr uint16_t RECORD_SIZE_V1 = 40;

struct __attribute__((packed)) Header {
  char magic[4];               // "NMLI"
  uint16_t version;            // FORMAT_VERSION
  uint16_t record_size;        // sizeof(Record)
  uint32_t sample_period_ms;   // nominal time between samples
  uint32_t start_ms;           // millis() when recording started
  float ground_pressure_hpa;   // pad baseline, for altitude above ground
  uint8_t sensors;             // bit0 = BMP581, bit1 = IMU, bit2 = BMP388
  uint8_t reserved[11];
};

struct __attribute__((packed)) Record {
  uint32_t t_ms;               // millis() at the sample
  float pressure_hpa;
  float temp_c;
  float accel_g[3];
  float gyro_dps[3];
  uint8_t flags;               // bit0 = BMP581 ok, bit1 = IMU ok, bit2 = BMP388 ok
  uint8_t reserved[3];
  // ---- version 2 additions ----
  float pressure2_hpa;         // BMP388
  float temp2_c;
};

static_assert(sizeof(Header) == 32, "Header must stay 32 bytes");
static_assert(sizeof(Record) == 48, "Record must stay 48 bytes");

// Mounts the filesystem. Never formats. Returns false if the flash isn't
// formatted yet (or is corrupted) - use format() after confirming with the user.
bool begin();
bool mounted();

// Erases EVERYTHING and creates an empty filesystem. Refuses while logging.
bool format();

// Starts a new flight file. Returns false if not mounted, already logging, or
// the file can't be created.
bool start(uint32_t samplePeriodMs, float groundPressureHpa, uint8_t sensorFlags);

// Adds a sample. Writes to flash when the RAM buffer fills (~0.5 s).
// Returns false if not logging, or if storage filled up (logging then stops).
bool append(const Sample& s);

// Batch mode: between beginBatch() and endBatch(), appends are written without
// committing to flash after each buffer; endBatch() commits once. Used at launch
// to write the pre-launch samples with a single short pause instead of several.
void beginBatch();
bool endBatch();

// Writes any buffered samples and closes the file.
bool stop();

// Ground pressure stored in the current (or last) flight's header.
float groundPressureHpa();

bool logging();
bool stoppedBecauseFull();
size_t freeBytes();          // free space on the filesystem (0 if not mounted)
const char* currentName();
uint32_t recordsWritten();
uint32_t maxWriteMs();       // longest single flash write+flush seen this flight

void printStatus(Stream& out);
void list(Stream& out);
// Dumps a flight as CSV. name may be a file name ("flight_003.bin") or nullptr
// for the most recent flight.
bool dump(const char* name, Stream& out);
bool remove(const char* name);

}  // namespace flightlog
