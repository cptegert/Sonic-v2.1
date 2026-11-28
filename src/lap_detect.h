// Lap detection from sensor data only (for lap times in the log)
// -----------------------------------------------------------------------------
// 4 s after driving starts, the robot stores a 2.5 s "fingerprint" of its
// surroundings (right - left blended distance, sampled every 100 ms). From then
// on it compares the last 2.5 s with it (normalized cross-correlation). A strong
// match peak (> LAP_THRESHOLD) at least LAP_MIN_MS after the previous lap = one
// lap. No lap for LAP_RELEARN_MS -> learn a new fingerprint.
// Tuned 2026-11-22 on all recorded drives: ~2 % false laps, laps > 9 s are mostly
// real slow laps (stuck / pushed) or a missed match. For logging, not for
// "stop after N laps".
// The fingerprint is saved with the track (speed_map.cpp): the next drive first looks
// for the same lap mark, so lap parts (and the speed map) stay in the same places.
// -----------------------------------------------------------------------------
#ifndef LAP_DETECT_H
#define LAP_DETECT_H

#include <Arduino.h>

#define LAP_SAMPLE_MS    100
#define LAP_WINDOW       25      // samples = 2.5 s fingerprint
#define LAP_SETTLE_MS    4000    // skip the start
#define LAP_THRESHOLD    0.70f
#define LAP_MIN_MS       2500
#define LAP_RELEARN_MS   20000
#define LAP_RELEARN_PROVEN_MS 60000  // proven fingerprint: search this long before replacing it
#define LAP_MIN_STD_CM   4.0f    // fingerprint must have some shape

// Everything the lap module looks at, once per loop
struct LapSample {
  bool driving;
  float leftCm, rightCm;   // blended distances (fingerprint)
  bool disturbed;          // reversing / trapped / manual: no fingerprint taken then
  bool reversing;          // for counting reverse manoeuvres
  bool trapped;            // TRAPPED this loop
  int minDistCm;           // closest of the 7 raw sensors
  bool fullLock;           // steering at full lock
  bool minSpeed;           // speed command at the minimum
  int speedUs;             // motor command
  float steer;             // steering -1 (right) .. +1 (left)
};
void lap_update(const LapSample &s);

// Events from elsewhere that go into the lap summary (LAPSUM)
enum LapEvent : uint8_t { LAP_EV_NOT_MOVING, LAP_EV_BLIND };
void lap_note(LapEvent ev);
int lap_count();
float lap_last_s();     // last lap time in s, 0 = none yet

// Position within the current lap, for the speed map: time since the lap mark divided
// by the typical lap time (recent laps, or the one saved with the track). False when
// there is no lap mark yet, no typical lap time, wrong way, or the lap is overdue by
// more than LAP_POS_TOLERANCE (lost).
#define LAP_POS_MIN_LAPS   3
#define LAP_POS_TOLERANCE  0.20f
bool lap_position(float *phase);   // 0..1 = fraction of a typical lap since the lap mark
bool lap_last_consistent();        // was the lap that just ended a regular one?
float lap_median_s();              // median of the recent laps (0 = not enough laps)
bool lap_wrong_way();              // you marked "wrong way" (dashboard button)
bool lap_command(const char *cmd, Print &out);   // mark <text>

// Whole-lap signature: position from the sensors + wrong-way detection (logging only)
#define WW_MARGIN     0.10f   // backwards tracker this much better than forwards ...
#define WW_SAMPLES    5       // ... for 5 samples in a row (0.5 s)
void lap_ww(int *fwd100, int *back100, int *pos1000, bool *detected);
int lap_phase_permille();          // position the robot assumes (timing), -1 = unknown
// How much the lap signature looks the same driven backwards, 0..1 (figure-8 ~1),
// -1 = no signature yet. High = the wrong-way detection can't tell the direction.
float lap_ww_symmetry();
void lap_turned_around();          // turn_around.cpp: trackers start over, "wrong way" mark off
// The signature is saved with the track (speed_map.cpp), so wrong-way detection works
// from the start of the next drive. export: returns bytes written (0 = none).
#define LAP_SIG_BYTES  (1 + 2 * 200)
int lap_sig_export(uint8_t *buf, int max);
void lap_sig_import(const uint8_t *buf, int len);   // len 0 = forget it

#endif
