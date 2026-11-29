#include "turn_around.h"
#include "globals.h"
#include "autonomousDriving.h"
#include "distance_sensors.h"
#include "lap_detect.h"
#include "logger.h"
#include <Preferences.h>
#include "robot_config.h"   // robotExperimental(): turn-around only on Shadow for now

extern Servo servo;

enum Phase : uint8_t { T_IDLE, T_START_PAUSE, T_FWD, T_REV_PAUSE, T_REV, T_FWD_PAUSE };
static Phase phase = T_IDLE;
static bool pending = false;
static const char *pendingWhy = "";
static bool autoOn = false;
static bool autonomousNow = false;
static int dir = 1;                    // +1 = turn left (servo up), -1 = right
static uint32_t turnStartMs = 0, phaseStartMs = 0, lastEndMs = 0, drivingSinceMs = 0;
static uint32_t wwSinceMs = 0;
static bool seenWall = false;
static int steps = 0;
static bool symWarned = false;
static bool saveLater = false;         // changed while driving: save when it stops

// settings
static int speedPct = TURN_DEF_SPEED_PCT;
static int revMs = TURN_DEF_REV_MS;
static int fwdMs = TURN_DEF_FWD_MS;
static int frontCm = TURN_DEF_FRONT_CM;

static void saveSettings() {
  Preferences p;
  p.begin("turn", false);
  p.putBool("auto", autoOn);
  p.putShort("spd", speedPct);
  p.putShort("rev", revMs);
  p.putShort("fwd", fwdMs);
  p.putShort("front", frontCm);
  p.end();
}

void turnaround_begin() {
  Preferences p;
  p.begin("turn", true);   // read-only: a missing namespace just gives the defaults
  autoOn = p.getBool("auto", false);
  speedPct = constrain(p.getShort("spd", TURN_DEF_SPEED_PCT), 5, 100);
  revMs = constrain(p.getShort("rev", TURN_DEF_REV_MS), 100, 3000);
  fwdMs = constrain(p.getShort("fwd", TURN_DEF_FWD_MS), 200, 5000);
  frontCm = constrain(p.getShort("front", TURN_DEF_FRONT_CM), 5, 100);
  p.end();
  if (!robotExperimental()) autoOn = false;
}

bool turnaround_active() { return phase != T_IDLE; }
bool turnaround_auto() { return autoOn; }
void turnaround_set_auto(bool on) {
  if (on == autoOn) return;
  if (on && !robotExperimental()) { logEvent("turn-around: Shadow only for now"); return; }
  autoOn = on;
  if (autonomousNow) saveLater = true; else saveSettings();   // no flash write mid-drive
  logEvent("auto turn-around %s", on ? "ON" : "OFF");
}

bool turnaround_request(const char *why) {
  if (!robotExperimental()) return false;
  if (!autonomousNow) return false;
  if (phase != T_IDLE || pending) return true;
  pending = true;
  pendingWhy = why;
  return true;
}

void turnaround_cancel(const char *why) {
  pending = false;
  if (phase == T_IDLE) return;
  phase = T_IDLE;
  lastEndMs = millis();
  logEvent("turn-around cancelled (%s)", why);
}

static void finish(const char *how) {
  logEvent("turn-around %s after %lu ms, %d step%s", how, (unsigned long)(millis() - turnStartMs),
           steps, steps == 1 ? "" : "s");
  phase = T_IDLE;
  lastEndMs = millis();
  lap_turned_around();   // wrong-way trackers start over, "wrong way" mark cleared
}

void turnaround_loop(bool autonomous) {
  uint32_t now = millis();
  if (autonomous && !autonomousNow) drivingSinceMs = now;
  autonomousNow = autonomous;
  if (!autonomous) {
    if (saveLater) { saveLater = false; saveSettings(); }
    if (phase != T_IDLE) {
      logEvent("turn-around cancelled (not driving autonomously)");
      phase = T_IDLE;
    }
    pending = false;
    wwSinceMs = 0;
    return;
  }
  // automatic: wrong way detected, sure for a while, on a track where that means something
  int fwd, back, pos;
  bool det;
  lap_ww(&fwd, &back, &pos, &det);
  bool sure = det && back >= TURN_WW_MIN_BACK;
  if (!sure) { wwSinceMs = 0; return; }
  if (wwSinceMs == 0) wwSinceMs = now;
  if (!autoOn || phase != T_IDLE || pending) return;
  float sym = lap_ww_symmetry();
  if (sym >= TURN_SYMMETRIC) {
    if (!symWarned) {
      symWarned = true;
      logEvent("auto turn-around: track looks the same backwards (%.0f%%) - not turning", sym * 100);
    }
    return;
  }
  if (now - wwSinceMs < TURN_WW_CONFIRM_MS) return;
  if (now - drivingSinceMs < TURN_SETTLE_MS) return;
  if (lastEndMs != 0 && now - lastEndMs < TURN_COOLDOWN_MS) return;
  turnaround_request("auto: wrong way");
}

static void drive(int steerUs, float speedUs, bool rev) {
  steer_output = steerUs;
  final_speed = speedUs;
  servo.writeMicroseconds(steerUs);
  motorWrite((int)speedUs);
  pidTel.steerUs = steerUs;
  pidTel.speedUs = speedUs;
  pidTel.reversing = rev;
}

static void enter(Phase p) { phase = p; phaseStartMs = millis(); }

bool turnaround_step() {
  const int maxSteer = SERVO_MAX_US - SERVO_CENTER_US;
  uint32_t now = millis();
  if (pending && phase == T_IDLE) {
    pending = false;
    // turn towards the side with more room (left = FFL+FL+L, right = R+FR+FFR)
    int roomL = distancesAll[0] + distancesAll[1] + distancesAll[2];
    int roomR = distancesAll[4] + distancesAll[5] + distancesAll[6];
    dir = roomL >= roomR ? 1 : -1;
    turnStartMs = now;
    seenWall = false;
    steps = 1;
    logEvent("TURN AROUND (%s): turning %s (room L%d R%d)", pendingWhy, dir > 0 ? "left" : "right", roomL, roomR);
    enter(T_START_PAUSE);
  }
  if (phase == T_IDLE) return false;

  int middle = distancesAll[3];
  int front = min(distancesAll[1], min(distancesAll[3], distancesAll[5]));
  // (not in the first moment: at a corner the wall may be close before turning at all)
  if (middle < TURN_WALL_CM && now - turnStartMs > 400) seenWall = true;
  uint32_t inPhase = now - phaseStartMs;
  if (now - turnStartMs > TURN_MAX_MS) { finish("gave up (time)"); return false; }

  int lockSteer = SERVO_CENTER_US + dir * maxSteer;     // forward: into the turn
  int revSteer = SERVO_CENTER_US - dir * maxSteer;      // reverse: the other way
  float fwdSpeed = 1500 + max((float)speedPct, min_speed) * 5;
  float revTarget = 1500 - (speed_limit * 5) * REVERSE_POWER;   // same as normal reversing

  switch (phase) {
    case T_START_PAUSE:
      drive(lockSteer, 1500, false);
      if (inPhase >= TURN_PAUSE_MS) enter(T_FWD);
      break;
    case T_FWD:
      if (now - turnStartMs >= TURN_MIN_MS && seenWall && middle > TURN_OPEN_CM && front > frontCm * 2) {
        finish("done");
        return false;   // normal driving takes over in this loop
      }
      drive(lockSteer, fwdSpeed, false);
      if (front < frontCm || inPhase >= (uint32_t)fwdMs) {
        if (steps >= TURN_MAX_STEPS) { finish("gave up (steps)"); return false; }
        enter(T_REV_PAUSE);
      }
      break;
    case T_REV_PAUSE:
      drive(revSteer, 1500, true);
      if (inPhase >= TURN_PAUSE_MS) enter(T_REV);
      break;
    case T_REV: {
      float ramp = inPhase / (float)REVERSE_RAMP_MS;
      if (ramp > 1.0f) ramp = 1.0f;
      drive(revSteer, 1500 + (revTarget - 1500) * ramp, true);
      if (inPhase >= (uint32_t)revMs) enter(T_FWD_PAUSE);
      break;
    }
    case T_FWD_PAUSE:
      drive(lockSteer, 1500, false);
      if (inPhase >= TURN_PAUSE_MS) { steps++; enter(T_FWD); }
      break;
    default:
      break;
  }
  return true;
}

void turnaround_info(char *buf, size_t len) {
  int fwd, back, pos;
  bool det;
  lap_ww(&fwd, &back, &pos, &det);
  if (!robotExperimental()) snprintf(buf, len, "Shadow only");
  else if (phase != T_IDLE) snprintf(buf, len, "TURNING %s %d", dir > 0 ? "L" : "R", steps);
  else if (det) snprintf(buf, len, "WRONG WAY? b%d f%d", back, fwd);
  else if (fwd > 0 || back > 0) snprintf(buf, len, "ok f%d b%d", fwd, back);
  else snprintf(buf, len, "auto %s, no lap yet", autoOn ? "on" : "off");
}

bool turnaround_command(const char *cmd, bool driving, Print &out) {
  if (!robotExperimental() && (strcmp(cmd, "turn") == 0 || strncmp(cmd, "uturn", 5) == 0)) {
    out.println("turn-around: Shadow only for now");
    return true;
  }
  if (strcmp(cmd, "turn") == 0) {
    if (turnaround_request("command")) out.println("turning around");
    else out.println("turn: only while driving autonomously");
    return true;
  }
  if (strncmp(cmd, "uturn", 5) != 0 || (cmd[5] != 0 && cmd[5] != ' ')) return false;
  const char *arg = cmd[5] ? cmd + 6 : "";
  char name[8];
  int v;
  if (strcmp(arg, "on") == 0) turnaround_set_auto(true);
  else if (strcmp(arg, "off") == 0) turnaround_set_auto(false);
  else if (sscanf(arg, "%7s %d", name, &v) == 2) {
    if (strcmp(name, "spd") == 0) speedPct = constrain(v, 5, 100);
    else if (strcmp(name, "rev") == 0) revMs = constrain(v, 100, 3000);
    else if (strcmp(name, "fwd") == 0) fwdMs = constrain(v, 200, 5000);
    else if (strcmp(name, "front") == 0) frontCm = constrain(v, 5, 100);
    else { out.println("uturn on|off | uturn spd <%> | rev <ms> | fwd <ms> | front <cm>"); return true; }
    saveSettings();
    logEvent("turn-around: %s %d", name, v);
  } else if (arg[0]) {
    out.println("uturn on|off | uturn spd <%> | rev <ms> | fwd <ms> | front <cm>");
    return true;
  }
  float sym = lap_ww_symmetry();
  char symTxt[40];
  if (sym < 0) snprintf(symTxt, sizeof(symTxt), "not known yet (needs a regular lap)");
  else snprintf(symTxt, sizeof(symTxt), "%.0f%%%s", sym * 100, sym >= TURN_SYMMETRIC ? " -> auto can't work" : "");
  out.printf("UTURN auto=%s spd=%d%% rev=%dms fwd=%dms front=%dcm | track looks the same backwards: %s\n",
             autoOn ? "on" : "off", speedPct, revMs, fwdMs, frontCm, symTxt);
  return true;
}
