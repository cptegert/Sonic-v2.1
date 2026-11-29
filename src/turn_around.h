// Turn around: multi-point turn (K-turn) to drive the other way round the track
// -----------------------------------------------------------------------------
// No gyro and no rear sensors, so the turn is done in steps:
//   forward with full lock (towards the side with more room) until something is
//   close in front -> neutral pause -> reverse with the opposite lock for a fixed
//   time (blind) -> neutral pause -> forward again ... until the robot looks down a
//   corridor again (it faced a wall during the turn and now the middle sensor sees
//   far ahead), or TURN_MAX_MS / TURN_MAX_STEPS are used up. Then normal driving.
// Started by:
//   - "turn" command (dashboard button / serial) or the app button: right away
//   - automatically when "uturn on" and the wrong-way detection (lap_detect.h) is
//     sure for TURN_WW_CONFIRM_MS. Default OFF. Never on a track that looks the same
//     driven backwards (figure-8): the detection can't tell the direction there.
// Only while driving autonomously. Main switch OFF / manual mode cancels it.
// Commands: turn | uturn | uturn on|off | uturn spd <%> | uturn rev <ms> |
//           uturn fwd <ms> | uturn front <cm>   (settings saved on the robot)
// -----------------------------------------------------------------------------
#ifndef TURN_AROUND_H
#define TURN_AROUND_H

#include <Arduino.h>

#define TURN_PAUSE_MS        150    // neutral between forward and reverse (supply, see reversing)
#define TURN_WALL_CM         50     // middle closer than this = it faced the wall (turned ~90 deg)
#define TURN_OPEN_CM         70     // ... and after that middle farther than this = done
#define TURN_MIN_MS          800    // never done before this
#define TURN_MAX_MS          7000   // give up, drive normally
#define TURN_MAX_STEPS       5      // forward steps at most
#define TURN_COOLDOWN_MS     10000  // no automatic turn this long after a turn
#define TURN_WW_CONFIRM_MS   1000   // wrong way detected this long before the automatic turn
#define TURN_WW_MIN_BACK     60     // ... with the backwards match at least this good (x100)
#define TURN_SYMMETRIC       0.80f  // track looks this much the same backwards -> no automatic turn
#define TURN_SETTLE_MS       6000   // no automatic turn in the first seconds of a drive

// Defaults of the settings (changed with "uturn ...", saved on the robot)
#define TURN_DEF_SPEED_PCT   30     // forward speed in % (at least the min speed)
#define TURN_DEF_REV_MS      600    // one reverse step
#define TURN_DEF_FWD_MS      1500   // one forward step at most
#define TURN_DEF_FRONT_CM    18     // forward step ends when FL/M/FR closer than this

void turnaround_begin();                       // setup(): load settings
// every loop, before the driving code: autonomous = driving autonomously right now
void turnaround_loop(bool autonomous);
// called first in autonomous_mode(): true = the turn drove motor + servo this loop
bool turnaround_step();
bool turnaround_active();
bool turnaround_request(const char *why);      // false = not driving autonomously
void turnaround_cancel(const char *why);       // stop a running turn, normal driving
bool turnaround_command(const char *cmd, bool driving, Print &out);
bool turnaround_auto();
void turnaround_set_auto(bool on);
void turnaround_info(char *buf, size_t len);   // short state text for the app

#endif
