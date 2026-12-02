#include "flightlog.h"

#include <FS.h>
#include <LittleFS.h>
#include <string.h>

namespace flightlog {
namespace {

constexpr size_t BUFFER_RECORDS = 25;       // 0.5 s at 50 Hz
constexpr size_t RESERVE_BYTES = 32 * 1024; // keep free so the filesystem stays healthy
constexpr const char* PREFIX = "flight_";
constexpr const char* SUFFIX = ".bin";

bool isMounted = false;
bool isLogging = false;
bool fullStop = false;
File file;
char name[24] = "";
Header header;
Record buffer[BUFFER_RECORDS];
size_t buffered = 0;
uint32_t records = 0;
uint32_t bytesInFile = 0;
uint32_t capacityBytes = 0;
uint32_t maxWrite = 0;
bool batching = false;     // defer the flash commit (flush) until endBatch()

// Returns the flight number in a name like "flight_007.bin", or -1.
int flightNumber(const char* n) {
  if (n == nullptr) return -1;
  if (n[0] == '/') n++;
  size_t prefixLen = strlen(PREFIX);
  size_t len = strlen(n);
  size_t suffixLen = strlen(SUFFIX);
  if (len <= prefixLen + suffixLen) return -1;
  if (strncmp(n, PREFIX, prefixLen) != 0) return -1;
  if (strcmp(n + len - suffixLen, SUFFIX) != 0) return -1;
  int num = 0;
  for (size_t i = prefixLen; i < len - suffixLen; i++) {
    if (n[i] < '0' || n[i] > '9') return -1;
    num = num * 10 + (n[i] - '0');
  }
  return num;
}

// Highest flight number on the filesystem, or 0 if there are none.
int highestFlightNumber() {
  int highest = 0;
  File root = LittleFS.open("/");
  if (!root || !root.isDirectory()) return 0;
  File f = root.openNextFile();
  while (f) {
    int num = flightNumber(f.name());
    if (num > highest) highest = num;
    f = root.openNextFile();
  }
  return highest;
}

// True for headers this firmware can read: version 2, or version 1 (pre-BMP388).
bool readableHeader(const Header& h) {
  if (memcmp(h.magic, "NMLI", 4) != 0) return false;
  if (h.version == FORMAT_VERSION && h.record_size == sizeof(Record)) return true;
  if (h.version == 1 && h.record_size == RECORD_SIZE_V1) return true;
  return false;
}

// Reads one record of either version. Version 1 records get no BMP388 data.
bool readRecord(File& f, const Header& h, Record& r) {
  memset(&r, 0, sizeof(r));
  if (f.read(reinterpret_cast<uint8_t*>(&r), h.record_size) != h.record_size) return false;
  if (h.record_size == RECORD_SIZE_V1) {
    r.pressure2_hpa = NAN;
    r.temp2_c = NAN;
    r.flags &= 0x03;
  }
  return true;
}

void makeName(char* out, size_t outSize, int number) {
  snprintf(out, outSize, "%s%03d%s", PREFIX, number, SUFFIX);
}

// Builds "/<name>" from a user-supplied name; accepts "3", "flight_003",
// "flight_003.bin" or "/flight_003.bin".
bool resolvePath(const char* requested, char* path, size_t pathSize) {
  char fname[24];
  if (requested == nullptr || requested[0] == '\0') {
    int latest = highestFlightNumber();
    if (latest == 0) return false;
    makeName(fname, sizeof(fname), latest);
  } else {
    if (requested[0] == '/') requested++;
    bool allDigits = true;
    for (const char* c = requested; *c; c++) {
      if (*c < '0' || *c > '9') allDigits = false;
    }
    if (allDigits) {
      makeName(fname, sizeof(fname), atoi(requested));
    } else if (flightNumber(requested) >= 0) {
      snprintf(fname, sizeof(fname), "%s", requested);
    } else {
      // "flight_003" without the extension
      snprintf(fname, sizeof(fname), "%s%s", requested, SUFFIX);
      if (flightNumber(fname) < 0) return false;
    }
  }
  snprintf(path, pathSize, "/%s", fname);
  return true;
}

bool flushBuffer() {
  if (buffered == 0) return true;
  uint32_t t0 = millis();
  size_t want = buffered * sizeof(Record);
  size_t wrote = file.write(reinterpret_cast<const uint8_t*>(buffer), want);
  // Commit to flash so a reset can't lose more than one buffer (skipped while
  // batching - endBatch() commits once for the whole batch).
  if (!batching) file.flush();
  uint32_t dt = millis() - t0;
  if (dt > maxWrite) maxWrite = dt;

  bytesInFile += wrote;
  records += wrote / sizeof(Record);
  buffered = 0;
  if (wrote != want) {
    Serial.println("# ERROR: flash write came up short - stopping log");
    return false;
  }
  return true;
}

void closeFile() {
  if (file) file.close();
  isLogging = false;
}

}  // namespace

bool begin() {
  // formatOnFail = false: never erase automatically.
  isMounted = LittleFS.begin(false);
  return isMounted;
}

bool mounted() { return isMounted; }

bool format() {
  if (isLogging) return false;
  if (isMounted) {
    LittleFS.end();
    isMounted = false;
  }
  if (!LittleFS.format()) return false;
  return begin();
}

bool start(uint32_t samplePeriodMs, float groundPressureHpa, uint8_t sensorFlags) {
  if (!isMounted || isLogging) return false;

  makeName(name, sizeof(name), highestFlightNumber() + 1);
  char path[28];
  snprintf(path, sizeof(path), "/%s", name);
  file = LittleFS.open(path, FILE_WRITE);
  if (!file) {
    name[0] = '\0';
    return false;
  }

  memset(&header, 0, sizeof(header));
  memcpy(header.magic, "NMLI", 4);
  header.version = FORMAT_VERSION;
  header.record_size = sizeof(Record);
  header.sample_period_ms = samplePeriodMs;
  header.start_ms = millis();
  header.ground_pressure_hpa = groundPressureHpa;
  header.sensors = sensorFlags;
  file.write(reinterpret_cast<const uint8_t*>(&header), sizeof(header));
  file.flush();

  size_t total = LittleFS.totalBytes();
  size_t used = LittleFS.usedBytes();
  capacityBytes = (total > used + RESERVE_BYTES) ? (total - used - RESERVE_BYTES) : 0;

  buffered = 0;
  records = 0;
  bytesInFile = sizeof(header);
  maxWrite = 0;
  fullStop = false;
  isLogging = true;
  return true;
}

bool append(const Sample& s) {
  if (!isLogging) return false;

  if (bytesInFile + (buffered + 1) * sizeof(Record) > capacityBytes) {
    flushBuffer();
    closeFile();
    fullStop = true;
    Serial.println("# STORAGE FULL - logging stopped");
    return false;
  }

  Record& r = buffer[buffered++];
  r.t_ms = s.t_ms;
  r.pressure_hpa = s.pressure_hpa;
  r.temp_c = s.temp_c;
  for (int i = 0; i < 3; i++) {
    r.accel_g[i] = s.accel_g[i];
    r.gyro_dps[i] = s.gyro_dps[i];
  }
  r.flags = (s.baro_ok ? 0x01 : 0) | (s.imu_ok ? 0x02 : 0) | (s.baro2_ok ? 0x04 : 0);
  r.reserved[0] = r.reserved[1] = r.reserved[2] = 0;
  r.pressure2_hpa = s.pressure2_hpa;
  r.temp2_c = s.temp2_c;

  if (buffered >= BUFFER_RECORDS) {
    if (!flushBuffer()) {
      closeFile();
      return false;
    }
  }
  return true;
}

void beginBatch() { batching = true; }

bool endBatch() {
  batching = false;
  if (!isLogging) return false;
  bool ok = flushBuffer();
  file.flush();
  return ok;
}

bool stop() {
  if (!isLogging) return false;
  batching = false;
  bool ok = flushBuffer();
  closeFile();
  return ok;
}

float groundPressureHpa() { return header.ground_pressure_hpa; }
bool logging() { return isLogging; }
bool stoppedBecauseFull() { return fullStop; }

size_t freeBytes() {
  if (!isMounted) return 0;
  size_t total = LittleFS.totalBytes();
  size_t used = LittleFS.usedBytes();
  return total > used ? total - used : 0;
}
const char* currentName() { return name; }
uint32_t recordsWritten() { return records + buffered; }
uint32_t maxWriteMs() { return maxWrite; }

void printStatus(Stream& out) {
  if (!isMounted) {
    out.println("# storage: NOT MOUNTED (type 'format YES' to initialize - erases everything)");
    return;
  }
  size_t total = LittleFS.totalBytes();
  size_t used = LittleFS.usedBytes();
  size_t freeBytes = total > used ? total - used : 0;
  float bytesPerMin = sizeof(Record) * (60000.0f / (header.sample_period_ms ? header.sample_period_ms : 20));
  out.printf("# storage: %u KB used / %u KB total, %u KB free (~%.0f min of logging at 50 Hz)\n",
             (unsigned)(used / 1024), (unsigned)(total / 1024), (unsigned)(freeBytes / 1024),
             freeBytes > RESERVE_BYTES ? (freeBytes - RESERVE_BYTES) / bytesPerMin : 0.0f);
  if (isLogging) {
    out.printf("# logging: YES -> %s, %lu records, longest flash write %lu ms\n", name,
               (unsigned long)recordsWritten(), (unsigned long)maxWrite);
  } else {
    out.printf("# logging: no%s\n", fullStop ? " (last flight stopped: storage full)" : "");
  }
}

void list(Stream& out) {
  if (!isMounted) {
    out.println("# storage not mounted");
    return;
  }
  File root = LittleFS.open("/");
  if (!root || !root.isDirectory()) {
    out.println("# can't open root directory");
    return;
  }
  int count = 0;
  File f = root.openNextFile();
  while (f) {
    if (flightNumber(f.name()) >= 0) {
      Header h;
      size_t size = f.size();
      bool ok = f.read(reinterpret_cast<uint8_t*>(&h), sizeof(h)) == sizeof(h) &&
                readableHeader(h);
      if (ok) {
        uint32_t n = (size - sizeof(Header)) / h.record_size;
        out.printf("#   %s  %7u bytes  %6lu records  ~%.1f s\n", f.name(), (unsigned)size,
                   (unsigned long)n, n * h.sample_period_ms / 1000.0f);
      } else {
        out.printf("#   %s  %7u bytes  (unrecognized header)\n", f.name(), (unsigned)size);
      }
      count++;
    }
    f = root.openNextFile();
  }
  if (count == 0) out.println("#   (no flights)");
}

bool dump(const char* requested, Stream& out) {
  if (!isMounted) {
    out.println("# storage not mounted");
    return false;
  }
  char path[28];
  if (!resolvePath(requested, path, sizeof(path))) {
    out.println("# no such flight");
    return false;
  }
  if (isLogging && strcmp(path + 1, name) == 0) {
    out.println("# that flight is still recording - 'stop' first");
    return false;
  }
  File f = LittleFS.open(path, FILE_READ);
  if (!f) {
    out.printf("# can't open %s\n", path + 1);
    return false;
  }

  Header h;
  if (f.read(reinterpret_cast<uint8_t*>(&h), sizeof(h)) != sizeof(h) ||
      memcmp(h.magic, "NMLI", 4) != 0) {
    out.println("# not a flight log (bad header)");
    f.close();
    return false;
  }
  if (!readableHeader(h)) {
    out.printf("# unsupported log version %u / record size %u\n", h.version, h.record_size);
    f.close();
    return false;
  }

  // The BMP388 reads a slightly different absolute pressure than the BMP581, so
  // its altitude needs its own ground reference: the average of its first
  // GROUND2_SAMPLES readings (the pre-launch buffer, i.e. sitting on the pad).
  constexpr int GROUND2_SAMPLES = 50;
  Record r;
  double sum2 = 0;
  int n2 = 0;
  while (n2 < GROUND2_SAMPLES && readRecord(f, h, r)) {
    if ((r.flags & 0x04) && !isnan(r.pressure2_hpa)) {
      sum2 += r.pressure2_hpa;
      n2++;
    }
  }
  float ground2 = n2 > 0 ? (float)(sum2 / n2) : NAN;
  f.seek(sizeof(Header));

  out.printf("# file %s\n", path + 1);
  out.printf("# format_version %u\n", h.version);
  out.printf("# sample_period_ms %lu\n", (unsigned long)h.sample_period_ms);
  out.printf("# ground_pressure_hpa %.3f\n", h.ground_pressure_hpa);
  out.printf("# ground2_pressure_hpa %.3f (BMP388, average of its first %d readings)\n", ground2,
             n2);
  out.printf("# sensors baro=%d imu=%d baro2=%d\n", (h.sensors & 1) ? 1 : 0,
             (h.sensors & 2) ? 1 : 0, (h.sensors & 4) ? 1 : 0);
  out.println("# each data line ends with *XX = XOR of every character before the '*'");
  out.println("t_s,p_hPa,temp_C,agl_m,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,baro_ok,imu_ok,"
              "p2_hPa,temp2_C,agl2_m,baro2_ok");

  uint32_t n = 0;
  uint32_t t0 = 0;
  char line[256];
  while (readRecord(f, h, r)) {
    if (n == 0) t0 = r.t_ms;
    float agl = pressureToAltitudeM(r.pressure_hpa, h.ground_pressure_hpa);
    float agl2 = pressureToAltitudeM(r.pressure2_hpa, ground2);
    int len = snprintf(line, sizeof(line),
                       "%.3f,%.4f,%.2f,%.2f,%.3f,%.3f,%.3f,%.1f,%.1f,%.1f,%d,%d,%.4f,%.2f,%.2f,%d",
                       (r.t_ms - t0) / 1000.0f, r.pressure_hpa, r.temp_c, agl,
                       r.accel_g[0], r.accel_g[1], r.accel_g[2],
                       r.gyro_dps[0], r.gyro_dps[1], r.gyro_dps[2],
                       (r.flags & 1) ? 1 : 0, (r.flags & 2) ? 1 : 0,
                       r.pressure2_hpa, r.temp2_c, agl2, (r.flags & 4) ? 1 : 0);
    if (len < 0) len = 0;
    if (len >= (int)sizeof(line)) len = sizeof(line) - 1;
    // NMEA-style checksum so the PC can reject lines damaged in transit.
    uint8_t checksum = 0;
    for (int i = 0; i < len; i++) checksum ^= (uint8_t)line[i];
    out.printf("%s*%02X\n", line, checksum);
    n++;
    if (n % 200 == 0) delay(1);  // let background tasks run during long dumps
  }
  f.close();
  out.printf("# END %lu records\n", (unsigned long)n);
  return true;
}

bool remove(const char* requested) {
  if (!isMounted) return false;
  char path[28];
  if (!resolvePath(requested, path, sizeof(path))) return false;
  if (isLogging && strcmp(path + 1, name) == 0) return false;
  return LittleFS.remove(path);
}

}  // namespace flightlog
