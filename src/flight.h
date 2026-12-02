// Automatic flight detection: pad -> launch -> flight -> landed.
//
//   DISARMED  Bench mode. Nothing is recorded automatically ('start'/'stop' work).
//   PAD       Armed and waiting. The last PRE_LAUNCH_S seconds of samples are kept
//             in RAM, and the ground pressure is tracked with a slow average so
//             weather drift during a long pad wait doesn't look like altitude.
//   FLIGHT    Launch detected. A new flight file starts with the buffered
//             pre-launch samples, then every sample is logged.
//   LANDED    Landing detected (or timeout). The file is closed. The board stays
//             here until 'arm' or a power cycle, so it can't start a second,
//             accidental flight file while it's being carried back.
//
// Launch triggers (whichever happens first):
//   - total acceleration > LAUNCH_ACCEL_G for LAUNCH_CONFIRM_SAMPLES in a row
//   - altitude above the pad > LAUNCH_AGL_M for LAUNCH_CONFIRM_SAMPLES in a row
//     (works even without the IMU)
// Landing: at least MIN_FLIGHT_S after launch, altitude steady within
// LANDED_RANGE_M over LANDED_WINDOW_S, and near the ground. MAX_FLIGHT_S is a
// hard stop in case landing is never detected.
//
// False triggers (a bump on the pad): if a "flight" never got higher than
// FALSE_TRIGGER_MAX_AGL_M, the board goes straight back to PAD instead of
// LANDED, so a knock while loading the rail can't make it miss the real launch.
//   - The file is ALWAYS kept (unless storage is nearly full - then it's deleted
//     so the real flight has room). Nothing a real flight records is ever lost.
//   - Re-arming is immediate (no 2 s settle), so a launch right after a false
//     trigger is still caught.
//   - It only applies in normal ARMED mode, which is what power-up gives you.
//     'arm test' and the 'launch' command keep the old behavior (stay LANDED),
//     so bench tests still end in LANDED where you can inspect them.
//   - If the barometer wasn't working during the "flight", the board can't tell
//     how high it went, so it treats it as real and stays LANDED.
#pragma once

#include <Arduino.h>
#include "sensors.h"

namespace flight {

constexpr uint32_t SAMPLE_PERIOD_MS = 20;            // 50 Hz
constexpr float PRE_LAUNCH_S = 2.0f;                 // kept in RAM on the pad
constexpr float BASELINE_TAU_S = 10.0f;              // ground-pressure averaging
constexpr float LAUNCH_ACCEL_G = 3.0f;
constexpr float LAUNCH_AGL_M = 15.0f;
constexpr int LAUNCH_CONFIRM_SAMPLES = 5;            // 100 ms at 50 Hz
constexpr float MIN_FLIGHT_S = 10.0f;
constexpr float LANDED_WINDOW_S = 5.0f;
constexpr float LANDED_RANGE_M = 1.5f;
constexpr float LANDED_MAX_AGL_M = 30.0f;            // or 25% of apogee, whichever is larger
constexpr float MAX_FLIGHT_S = 300.0f;
constexpr float FALSE_TRIGGER_MAX_AGL_M = 10.0f;            // never got higher -> not a real flight
constexpr size_t FALSE_TRIGGER_KEEP_MIN_FREE = 512 * 1024;  // ~3.5 min of logging; below this, delete false-trigger files

enum class State { DISARMED, PAD, FLIGHT, LANDED };

// DISARMED/LANDED -> PAD (needs mounted storage).
// testMode = true ('arm test'): a detected "flight" always ends in LANDED, even a
// bump - for bench tests. Power-up and plain 'arm' use normal (pad) mode.
void arm(bool testMode = false);
bool testMode();
uint32_t falseTriggers();   // false triggers re-armed since the last 'arm' / power-up
void disarm();    // PAD/LANDED -> DISARMED (refused during FLIGHT)
State state();
const char* stateName();

// Feed every sample here, at the sample rate.
void update(const Sample& s);

// Bench testing: treat the next sample as a detected launch (PAD only).
bool forceLaunch();

// Current ground reference: the pad baseline, or the frozen launch baseline
// during a flight. Returns NAN until the first barometer sample.
float groundPressureHpa();

void printStatus(Stream& out);

}  // namespace flight
