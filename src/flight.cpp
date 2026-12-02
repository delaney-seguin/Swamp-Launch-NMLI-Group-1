#include "flight.h"

#include "flightlog.h"

namespace flight {
namespace {

constexpr int PRE_SAMPLES = (int)(PRE_LAUNCH_S * 1000 / SAMPLE_PERIOD_MS);       // 100
constexpr int WINDOW_SAMPLES = (int)(LANDED_WINDOW_S * 1000 / SAMPLE_PERIOD_MS); // 250
constexpr float BASELINE_ALPHA = (SAMPLE_PERIOD_MS / 1000.0f) / BASELINE_TAU_S;

State st = State::DISARMED;

// Pad state
Sample pre[PRE_SAMPLES];
int preHead = 0;      // next slot to write
int preCount = 0;
float baseline = NAN;
int accelCount = 0;
int baroCount = 0;
bool forced = false;
bool settled = false;   // skip the 2 s settle (set when re-arming after a false trigger)
bool testArm = false;   // 'arm test': every detected flight ends in LANDED
uint32_t falseCount = 0;

// Flight state
uint32_t launchMs = 0;
float groundHpa = NAN;
float maxAgl = 0.0f;
float maxAccel = 0.0f;
float window[WINDOW_SAMPLES];
int winHead = 0;
int winCount = 0;
uint32_t lastLandingCheck = 0;
bool flightForced = false;     // started by the 'launch' command
uint32_t flightSamples = 0;    // samples logged since launch (pre-launch buffer excluded)
uint32_t flightBaroBad = 0;    // ...of which the barometer failed

void resetPad() {
  preHead = 0;
  preCount = 0;
  accelCount = 0;
  baroCount = 0;
  forced = false;
  settled = false;
}

void updateBaseline(const Sample& s) {
  if (!s.baro_ok) return;
  if (isnan(baseline)) {
    baseline = s.pressure_hpa;
  } else {
    baseline += BASELINE_ALPHA * (s.pressure_hpa - baseline);
  }
}

void beginFlight(const Sample& s, const char* reason) {
  groundHpa = baseline;
  if (!flightlog::start(SAMPLE_PERIOD_MS, groundHpa, sensors::presentFlags())) {
    Serial.println("# LAUNCH detected but the flight file couldn't be created - DISARMED");
    st = State::DISARMED;
    return;
  }

  // Write the buffered pre-launch samples, oldest first. The current sample is
  // already the newest entry in the buffer.
  int oldest = (preHead - preCount + PRE_SAMPLES) % PRE_SAMPLES;
  int written = 0;
  flightlog::beginBatch();
  for (int i = 0; i < preCount; i++) {
    if (flightlog::append(pre[(oldest + i) % PRE_SAMPLES])) written++;
  }
  flightlog::endBatch();

  launchMs = s.t_ms;
  flightForced = forced;
  flightSamples = 0;
  flightBaroBad = 0;
  maxAgl = 0.0f;
  maxAccel = 0.0f;
  winHead = 0;
  winCount = 0;
  lastLandingCheck = s.t_ms;
  st = State::FLIGHT;
  Serial.printf("# LAUNCH detected (%s) -> recording %s, %d pre-launch samples, ground %.2f hPa\n",
                reason, flightlog::currentName(), written, groundHpa);
}

// A "flight" that never got above FALSE_TRIGGER_MAX_AGL_M with a working
// barometer was a bump, not a launch. Bench tests ('arm test', 'launch') are
// never classed as false so they end in LANDED as usual.
bool wasFalseTrigger() {
  if (testArm || flightForced) return false;
  if (flightSamples == 0) return false;
  // Barometer failed on more than 5% of samples: we can't trust maxAgl, so
  // assume it was real.
  if (flightBaroBad * 20 > flightSamples) return false;
  return maxAgl < FALSE_TRIGGER_MAX_AGL_M;
}

void endFlight(const char* reason) {
  uint32_t n = flightlog::recordsWritten();
  uint32_t maxMs = flightlog::maxWriteMs();
  bool ok = flightlog::stop();

  if (wasFalseTrigger()) {
    falseCount++;
    Serial.printf("# FALSE TRIGGER: never got above %.0f m (max %.1f m, max accel %.1f g)\n",
                  FALSE_TRIGGER_MAX_AGL_M, maxAgl, maxAccel);
    if (flightlog::freeBytes() < FALSE_TRIGGER_KEEP_MIN_FREE) {
      bool gone = flightlog::remove(flightlog::currentName());
      Serial.printf("# storage nearly full - %s %s to keep room for the real flight\n",
                    flightlog::currentName(), gone ? "deleted" : "could NOT be deleted");
    } else {
      Serial.printf("# %s kept (%lu records) so you can look at what set it off\n",
                    flightlog::currentName(), (unsigned long)n);
    }
    // Back to the pad immediately. The baseline is still good (it was frozen
    // at the trigger), so skip the 2 s settle and watch for launch right away.
    resetPad();
    settled = true;
    st = State::PAD;
    Serial.println("# RE-ARMED - watching for launch");
    return;
  }

  st = State::LANDED;
  Serial.printf("# LANDED (%s): %s closed, %lu records, max altitude %.1f m, max accel %.1f g,"
                " longest flash write %lu ms%s\n",
                reason, flightlog::currentName(), (unsigned long)n, maxAgl, maxAccel,
                (unsigned long)maxMs, ok ? "" : " - LAST WRITE FAILED");
  Serial.println("# board stays LANDED until 'arm' or a power cycle");
}

void updatePad(const Sample& s) {
  updateBaseline(s);

  pre[preHead] = s;
  preHead = (preHead + 1) % PRE_SAMPLES;
  if (preCount < PRE_SAMPLES) preCount++;

  // Don't look for a launch until the pre-launch buffer is full (2 s after
  // arming): the baseline needs a moment to settle.
  if (preCount < PRE_SAMPLES && !forced && !settled) return;

  if (s.imu_ok) {
    float amag = sqrtf(s.accel_g[0] * s.accel_g[0] + s.accel_g[1] * s.accel_g[1] +
                       s.accel_g[2] * s.accel_g[2]);
    accelCount = (amag > LAUNCH_ACCEL_G) ? accelCount + 1 : 0;
  } else {
    accelCount = 0;
  }
  if (s.baro_ok && !isnan(baseline)) {
    float agl = pressureToAltitudeM(s.pressure_hpa, baseline);
    baroCount = (agl > LAUNCH_AGL_M) ? baroCount + 1 : 0;
  } else {
    baroCount = 0;
  }

  if (forced) {
    beginFlight(s, "manual 'launch' command");
  } else if (accelCount >= LAUNCH_CONFIRM_SAMPLES) {
    beginFlight(s, "acceleration");
  } else if (baroCount >= LAUNCH_CONFIRM_SAMPLES) {
    beginFlight(s, "altitude");
  }
}

void updateFlight(const Sample& s) {
  if (!flightlog::append(s)) {
    // Storage filled up (or a write failed) - flightlog already stopped.
    st = State::LANDED;
    Serial.printf("# recording stopped early after %lu records (storage full or write error)\n",
                  (unsigned long)flightlog::recordsWritten());
    return;
  }

  flightSamples++;
  if (!s.baro_ok) flightBaroBad++;

  if (s.imu_ok) {
    float amag = sqrtf(s.accel_g[0] * s.accel_g[0] + s.accel_g[1] * s.accel_g[1] +
                       s.accel_g[2] * s.accel_g[2]);
    if (amag > maxAccel) maxAccel = amag;
  }
  if (s.baro_ok) {
    float agl = pressureToAltitudeM(s.pressure_hpa, groundHpa);
    if (agl > maxAgl) maxAgl = agl;
    window[winHead] = agl;
    winHead = (winHead + 1) % WINDOW_SAMPLES;
    if (winCount < WINDOW_SAMPLES) winCount++;
  }

  float elapsed = (s.t_ms - launchMs) / 1000.0f;
  if (elapsed > MAX_FLIGHT_S) {
    endFlight("time limit");
    return;
  }

  // Check for landing four times a second.
  if (s.t_ms - lastLandingCheck < 250) return;
  lastLandingCheck = s.t_ms;
  if (elapsed < MIN_FLIGHT_S || winCount < WINDOW_SAMPLES) return;

  float lo = window[0], hi = window[0];
  for (int i = 1; i < WINDOW_SAMPLES; i++) {
    if (window[i] < lo) lo = window[i];
    if (window[i] > hi) hi = window[i];
  }
  float newest = window[(winHead - 1 + WINDOW_SAMPLES) % WINDOW_SAMPLES];
  float nearGround = fmaxf(LANDED_MAX_AGL_M, 0.25f * maxAgl);
  if (hi - lo < LANDED_RANGE_M && newest < nearGround) {
    endFlight("altitude steady");
  }
}

}  // namespace

void arm(bool test) {
  if (st == State::FLIGHT) return;
  if (!flightlog::mounted()) {
    Serial.println("# can't arm: storage not mounted");
    return;
  }
  if (flightlog::logging()) flightlog::stop();  // end any manual recording
  resetPad();
  testArm = test;
  falseCount = 0;
  st = State::PAD;
}

bool testMode() { return testArm; }
uint32_t falseTriggers() { return falseCount; }

void disarm() {
  if (st == State::FLIGHT) return;
  resetPad();
  st = State::DISARMED;
}

State state() { return st; }

const char* stateName() {
  switch (st) {
    case State::DISARMED: return "DISARMED";
    case State::PAD:      return "ARMED (on pad)";
    case State::FLIGHT:   return "IN FLIGHT";
    case State::LANDED:   return "LANDED";
  }
  return "?";
}

void update(const Sample& s) {
  switch (st) {
    case State::DISARMED:
    case State::LANDED:
      updateBaseline(s);  // keeps the live readout's altitude meaningful
      break;
    case State::PAD:
      updatePad(s);
      break;
    case State::FLIGHT:
      updateFlight(s);
      break;
  }
}

bool forceLaunch() {
  if (st != State::PAD) return false;
  forced = true;
  return true;
}

float groundPressureHpa() { return (st == State::FLIGHT) ? groundHpa : baseline; }

void printStatus(Stream& out) {
  out.printf("# flight: %s", stateName());
  if (st == State::PAD) {
    if (preCount < PRE_SAMPLES && !settled) {
      out.printf(", settling (%d%%)", preCount * 100 / PRE_SAMPLES);
    } else {
      out.printf(", watching for launch (> %.0f g or > %.0f m)", LAUNCH_ACCEL_G, LAUNCH_AGL_M);
    }
    if (!isnan(baseline)) out.printf(", ground %.2f hPa", baseline);
    if (testArm) out.print(", TEST MODE (any trigger ends in LANDED)");
    if (falseCount > 0) out.printf(", %lu false trigger(s) re-armed", (unsigned long)falseCount);
  } else if (st == State::FLIGHT) {
    out.printf(", %.1f s since launch, max altitude %.1f m",
               (millis() - launchMs) / 1000.0f, maxAgl);
  } else if (st == State::LANDED) {
    out.printf(", last flight max altitude %.1f m, max accel %.1f g", maxAgl, maxAccel);
  }
  out.println();
}

}  // namespace flight
