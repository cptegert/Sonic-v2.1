#include "speed_map.h"
#include "lap_detect.h"
#include "logger.h"
#include <Preferences.h>
#include <math.h>
#include "robot_config.h"   // robotExperimental(): speed learning only on Shadow for now

// ---- current track (one of TRACK_SLOTS saved ones) ----
static char trackName[TRACK_NAME_LEN] = "default";
static int slot = 0;
static float factor[SPEEDMAP_PARTS];
static float mapLapS = 0;              // typical lap time the map was learned with
static float tmpl[LAP_WINDOW];         // lap fingerprint of this track
static bool haveTmpl = false;

static bool trouble[SPEEDMAP_PARTS];   // in the current lap
static bool enabled = true;
static bool dynamicUp = false;          // "map dynamic": also faster where it is safe
static bool frozen = false;             // "map freeze": use what was learned, learn nothing
static bool gripOn = false;             // grip compensation (app "Grip" switch / "grip on|off")
// Grip fade (2026-11-29): the wheels get dirtier while driving -> the speed goes down
// by up to gripDrop speed points, counted in seconds of autonomous driving since
// "wheels cleaned" (standing still does not count). Curve, 80 % of the drop after
// gripTime seconds:
//   fast   (default) drop = D (1 - e^(-t/tau)), tau = T/ln5: fresh rubber picks up dirt
//          fastest, then it levels off. 5 / 60 s: 60 -> 57.2 (30 s) -> 56 (60 s) -> 55.2 (120 s)
//   linear drop = D min(1, 0.8 t/T)
//   late   drop = D (1 - e^(-ln5 (t/T)^2)): little at first (clean track), then faster
static float gripSec = 0;               // driving seconds since the wheels were cleaned (saved)
static float gripDrop = GRIP_FADE_DROP; // speed points lost in the end
static float gripTime = GRIP_FADE_T80_S; // 80 % of it after this many seconds of driving
static uint8_t gripCurve = 0;           // 0 fast, 1 linear, 2 late
static const char *GRIP_CURVES[] = {"fast", "linear", "late"};
static uint32_t gripLastMs = 0;
static int gripShown = 0;               // last logged drop (half points)
static bool gripDirty = false;
static float ceilF[SPEEDMAP_PARTS];     // dynamic: factor where trouble happened (minus a bit)
static bool dirty = false;             // learned something since the last save
static bool wasDriving = false;
static int currentPart = -1;
static bool trackChecked = false;      // compared with mapLapS in this drive
// Grip (2026-11-22): dirty wheels slide wider -> the same corner gets closer to the
// wall lap after lap. Per part: closest side distance this lap, and its usual value.
static int partMin[SPEEDMAP_PARTS];     // this lap, 999 = no data
static float partBase[SPEEDMAP_PARTS];  // usual closest distance (0 = not known yet)
static void resetPartMin() { for (int i = 0; i < SPEEDMAP_PARTS; i++) partMin[i] = 999; }

static void key(char *buf, char c, int i) { snprintf(buf, 8, "%c%d", c, i); }

static void resetMap() {
  for (int i = 0; i < SPEEDMAP_PARTS; i++) { factor[i] = 1.0f; ceilF[i] = SPEEDMAP_MAX_FACTOR; }
}

static bool learnedAny() {
  for (int i = 0; i < SPEEDMAP_PARTS; i++) if (fabsf(factor[i] - 1.0f) > 0.005f) return true;
  return false;
}

static void saveSlot() {
  Preferences p;
  p.begin("speedmap", false);
  char k[8];
  uint32_t use = p.getUInt("use", 0) + 1;
  p.putUInt("use", use);
  key(k, 'n', slot); p.putString(k, trackName);
  key(k, 'f', slot); p.putBytes(k, factor, sizeof(factor));
  key(k, 'l', slot); p.putFloat(k, mapLapS);
  key(k, 't', slot);
  if (haveTmpl) p.putBytes(k, tmpl, sizeof(tmpl)); else p.remove(k);
  key(k, 'u', slot); p.putUInt(k, use);
  {
    uint8_t sig[LAP_SIG_BYTES];        // wrong-way signature of this track (lap_detect.h)
    int n = lap_sig_export(sig, sizeof(sig));
    key(k, 'g', slot);
    if (n) p.putBytes(k, sig, n); else p.remove(k);
  }
  p.putUChar("cur", slot);
  p.putBool("on", enabled);
  p.putBool("grip", gripOn);
  p.putFloat("gt", gripSec);
  p.putFloat("gd", gripDrop);
  p.putFloat("g80", gripTime);
  p.putUChar("gc", gripCurve);
  gripDirty = false;
  p.putBool("up", dynamicUp);
  p.putBool("frz", frozen);
  p.end();
  dirty = false;
}

static void loadSlot(Preferences &p, int i) {
  char k[8];
  slot = i;
  resetMap();
  key(k, 'n', i);
  String n = p.getString(k, "");
  strlcpy(trackName, n.length() ? n.c_str() : "default", sizeof(trackName));
  key(k, 'f', i);
  if (p.getBytesLength(k) == sizeof(factor)) p.getBytes(k, factor, sizeof(factor));
  for (int j = 0; j < SPEEDMAP_PARTS; j++)  // sanity
    if (!(factor[j] >= SPEEDMAP_MIN_FACTOR && factor[j] <= SPEEDMAP_MAX_FACTOR)) factor[j] = 1.0f;
  key(k, 'l', i);
  mapLapS = p.getFloat(k, 0);
  key(k, 't', i);
  haveTmpl = p.getBytesLength(k) == sizeof(tmpl) && p.getBytes(k, tmpl, sizeof(tmpl)) == sizeof(tmpl);
  {
    uint8_t sig[LAP_SIG_BYTES];
    key(k, 'g', i);
    size_t n = p.getBytesLength(k);
    if (n > 0 && n <= sizeof(sig) && p.getBytes(k, sig, n) == n) lap_sig_import(sig, (int)n);
    else lap_sig_import(nullptr, 0);
  }
  for (int j = 0; j < SPEEDMAP_PARTS; j++) { trouble[j] = false; partBase[j] = 0; }
  dirty = false;
}

void speedmap_begin() {
  resetPartMin();
  for (int i = 0; i < SPEEDMAP_PARTS; i++) partBase[i] = 0;
  Preferences p;
  p.begin("speedmap", false);
  enabled = p.getBool("on", true);
  dynamicUp = p.getBool("up", false);
  frozen = p.getBool("frz", false);
  gripOn = p.getBool("grip", false);
  gripSec = p.getFloat("gt", 0);
  gripDrop = p.getFloat("gd", GRIP_FADE_DROP);
  gripTime = p.getFloat("g80", GRIP_FADE_T80_S);
  gripCurve = p.getUChar("gc", 0);
  if (gripCurve > 2) gripCurve = 0;
  if (!(gripSec >= 0 && gripSec < 1e6f)) gripSec = 0;
  if (!(gripDrop >= 0 && gripDrop <= 50)) gripDrop = GRIP_FADE_DROP;
  if (!(gripTime >= 5 && gripTime <= 3600)) gripTime = GRIP_FADE_T80_S;
  // not Shadow: learning OFF (and saved as OFF the next time anything is saved)
  if (!robotExperimental()) { enabled = false; gripOn = false; }
  // firmware before named tracks: one map in "f"/"lap" -> becomes track "default"
  if (!p.isKey("n0") && p.isKey("f")) {
    float f[SPEEDMAP_PARTS];
    if (p.getBytesLength("f") == sizeof(f)) {
      p.getBytes("f", f, sizeof(f));
      p.putBytes("f0", f, sizeof(f));
    }
    p.putFloat("l0", p.getFloat("lap", 0));
    p.putString("n0", "default");
    p.remove("f");
    p.remove("lap");
  }
  int cur = p.getUChar("cur", 0);
  if (cur >= TRACK_SLOTS) cur = 0;
  loadSlot(p, cur);
  p.end();
}

const char *speedmap_track_name() { return trackName; }
// 0 off (not used, not learning), 1 slow down only, 2 dynamic, 3 frozen (used, not learning)
int speedmap_mode() { return !enabled ? 0 : frozen ? 3 : dynamicUp ? 2 : 1; }
static const char *modeName() {
  static const char *n[] = {"OFF", "slow-down-only", "dynamic", "frozen"};
  return n[speedmap_mode()];
}
const char *speedmap_mode_name() { return modeName(); }

// ---- lap fingerprint (lap_detect.cpp) ----
bool speedmap_saved_template(float *out) {
  if (!haveTmpl) return false;
  memcpy(out, tmpl, sizeof(tmpl));
  return true;
}

void speedmap_template_learned(const float *t) {
  // a NEW lap mark: the parts of the old map are counted from the old mark, so the
  // learned slow-downs would land in the wrong places -> start over
  if (haveTmpl && learnedAny()) {
    resetMap();
    logEvent("new lap mark on track '%s' -> its speed map starts over", trackName);
  }
  memcpy(tmpl, t, sizeof(tmpl));
  haveTmpl = true;
  dirty = true;
}

static void describe(char *buf, size_t len) {
  int n = snprintf(buf, len, "SPEEDMAP %s [%s]:", modeName(), trackName);
  bool any = false;
  for (int i = 0; i < SPEEDMAP_PARTS && n < (int)len - 10; i++) {
    if (fabsf(factor[i] - 1.0f) > 0.005f) {
      n += snprintf(buf + n, len - n, " %d:%.2f", i + 1, factor[i]);
      any = true;
    }
  }
  if (!any) snprintf(buf + n, len - n, " nothing learned yet");
}

float speedmap_saved_lap_s() { return mapLapS; }
void speedmap_sig_changed() { dirty = true; }
bool speedmap_grip() { return gripOn; }
static float gripShare(float t) {     // 0..1 of the drop after t s of driving
  float x = t / gripTime;
  if (gripCurve == 1) return x * 0.8f > 1 ? 1 : x * 0.8f;
  if (gripCurve == 2) return 1 - expf(-1.6094f * x * x);   // ln 5 = 1.6094
  return 1 - expf(-1.6094f * x);
}
float speedmap_grip_drop() { return gripOn ? gripDrop * gripShare(gripSec) : 0; }
void speedmap_grip_settings(float *drop, float *t80, int *curve) { *drop = gripDrop; *t80 = gripTime; *curve = gripCurve; }
// from the app: out-of-range values are clamped; saved now, or when the drive ends
void speedmap_set_grip_settings(float drop, float t80, int curve) {
  drop = constrain(drop, 0.0f, 50.0f);
  t80 = constrain(t80, 5.0f, 3600.0f);
  curve = constrain(curve, 0, 2);
  if (drop == gripDrop && t80 == gripTime && curve == gripCurve) return;
  gripDrop = drop; gripTime = t80; gripCurve = curve;
  if (wasDriving) gripDirty = true; else saveSlot();
  logEvent("grip settings: up to -%.1f, %s, 80%% after %.0f s", gripDrop, GRIP_CURVES[gripCurve], gripTime);
}
float speedmap_grip_seconds() { return gripSec; }
void speedmap_set_grip(bool on) {
  if (on && !robotExperimental()) { logEvent("grip compensation: Shadow only for now"); return; }
  if (on == gripOn) return;
  gripOn = on;
  gripShown = (int)(speedmap_grip_drop() * 2);
  if (wasDriving) dirty = true; else saveSlot();   // flash write mid-drive can stall the loop: at the end
  if (on) logEvent("grip compensation ON: up to -%.1f, %s, 80%% after %.0f s (now -%.1f)", gripDrop, GRIP_CURVES[gripCurve], gripTime, speedmap_grip_drop());
  else logEvent("grip compensation OFF");
}

// called by lap_detect.cpp when a lap is completed. troubleOnly = an irregular (long)
// lap: only "trouble here -> slower" is learned from it.
void speedmap_lap_done(bool consistent, bool troubleOnly) {
  if (!enabled || frozen) {          // off / frozen: what was learned stays exactly as it is
    for (int i = 0; i < SPEEDMAP_PARTS; i++) trouble[i] = false;
    resetPartMin();
    return;
  }
  if (troubleOnly && !consistent) {
    int n = 0;
    for (int i = 0; i < SPEEDMAP_PARTS; i++) {
      if (!trouble[i]) continue;
      if (factor[i] > 1.0f) ceilF[i] = fmaxf(1.0f, factor[i] - SPEEDMAP_CEIL_MARGIN);
      factor[i] -= SPEEDMAP_STEP_DOWN;
      if (factor[i] < SPEEDMAP_MIN_FACTOR) factor[i] = SPEEDMAP_MIN_FACTOR;
      n++;
    }
    if (n) {
      dirty = true;
      char buf[120];
      describe(buf, sizeof(buf));
      logEvent("%s (slow lap: learned the trouble spots)", buf);
    }
    for (int i = 0; i < SPEEDMAP_PARTS; i++) trouble[i] = false;
    resetPartMin();
    return;
  }
  float med = lap_median_s();
  if (consistent && med > 0 && !trackChecked) {   // first regular laps of this drive
    trackChecked = true;
    bool learned = learnedAny();
    // (until 2026-11-22 this reset the map - but crash-heavy laps did that too;
    //  tracks are named now, so only a hint)
    if (learned && mapLapS > 0 && fabsf(med - mapLapS) > SPEEDMAP_NEW_TRACK * mapLapS)
      logEvent("laps %.2f s vs %.2f s when the map was learned: other track? (track <name>)", med, mapLapS);
    if (!learned || mapLapS <= 0 || fabsf(med - mapLapS) > SPEEDMAP_NEW_TRACK * mapLapS) mapLapS = med;
    dirty = true;
  }
  if (consistent && med > 0) mapLapS = 0.9f * mapLapS + 0.1f * lap_last_s();  // follow slow drift
  if (consistent) {
    char drift[48] = "";
    int dn = 0;
    for (int i = 0; i < SPEEDMAP_PARTS; i++) {
      bool slid = false;
      if (partMin[i] < 999) {
        if (partBase[i] <= 0) partBase[i] = partMin[i];
        else {
          slid = gripOn && !trouble[i] && partMin[i] < partBase[i] - GRIP_DROP_CM;
          partBase[i] += GRIP_BASE_ALPHA * (partMin[i] - partBase[i]);
        }
      }
      if (trouble[i]) {
        // too fast here: slow down; if it had been sped up, remember not to go that high again
        if (factor[i] > 1.0f) ceilF[i] = fmaxf(1.0f, factor[i] - SPEEDMAP_CEIL_MARGIN);
        factor[i] -= SPEEDMAP_STEP_DOWN;
      }
      else if (slid) {
        factor[i] -= GRIP_STEP_DOWN;   // getting closer to the wall than usual: less grip
        if (dn < 40) dn += snprintf(drift + dn, sizeof(drift) - dn, " %d", i + 1);
      }
      else if (factor[i] < 1.0f) factor[i] += SPEEDMAP_STEP_UP;   // recovering
      else if (dynamicUp && partMin[i] < 999 && partMin[i] >= SPEEDMAP_SAFE_CM && factor[i] < ceilF[i])
        factor[i] += SPEEDMAP_BOOST_STEP;                          // clean with room to spare: a bit faster
      if (factor[i] < SPEEDMAP_MIN_FACTOR) factor[i] = SPEEDMAP_MIN_FACTOR;
      if (dynamicUp && factor[i] > ceilF[i]) factor[i] = ceilF[i];   // (other modes never raise above 1)
      if (factor[i] > SPEEDMAP_MAX_FACTOR) factor[i] = SPEEDMAP_MAX_FACTOR;
    }
    dirty = true;
    if (dn) logEvent("grip: closer to the wall than usual in part%s -> slower there", drift);
    char buf[120];
    describe(buf, sizeof(buf));
    logEvent("%s", buf);
  }
  for (int i = 0; i < SPEEDMAP_PARTS; i++) trouble[i] = false;
  resetPartMin();
}

int speedmap_lap_margin() {
  int sum = 0, n = 0;
  for (int i = 0; i < SPEEDMAP_PARTS; i++)
    if (partMin[i] < 999) { sum += partMin[i]; n++; }
  return n >= SPEEDMAP_PARTS / 2 ? sum / n : -1;
}

// "mark cleaned": wheels cleaned -> grip is back: slow parts recover most of the way
// at once (they learn again if a part is still a problem), usual distances relearned
void speedmap_wheels_cleaned() {
  gripSec = 0;                       // grip fade starts again at the full set speed
  gripShown = 0;
  if (wasDriving) gripDirty = true; else saveSlot();
  logEvent("wheels cleaned: grip fade back to the full set speed");
  if (!enabled || frozen) return;    // speed map off / frozen: left unchanged
  for (int i = 0; i < SPEEDMAP_PARTS; i++) {
    if (factor[i] < 1.0f) factor[i] += GRIP_CLEAN_RECOVER * (1.0f - factor[i]);
    partBase[i] = 0;
  }
  dirty = true;
  char buf[120];
  describe(buf, sizeof(buf));
  logEvent("wheels cleaned -> %s", buf);
}

void speedmap_update(bool driving, int minSideCm, bool reversing, bool trapped, bool notMoving) {
  uint32_t nowMs = millis();
  if (driving && wasDriving) {       // grip fade: count autonomous driving time
    uint32_t dt = nowMs - gripLastMs;
    if (dt < 1000) {                 // (a long gap = the loop was stopped, don't count it)
      gripSec += dt / 1000.0f;
      gripDirty = true;
      int shown = (int)(speedmap_grip_drop() * 2);   // log every half speed point
      if (gripOn && shown != gripShown) {
        gripShown = shown;
        logEvent("grip: %.0f s driven since wheels cleaned -> speed -%.1f", gripSec, speedmap_grip_drop());
      }
    }
  }
  gripLastMs = nowMs;
  if (!driving) {
    if (wasDriving && (dirty || gripDirty)) saveSlot();  // keep what was learned (battery swap, power-off)
    wasDriving = false;
    trackChecked = false;
    currentPart = -1;
    return;
  }
  wasDriving = true;
  float phase;
  if (lap_wrong_way() || !lap_position(&phase)) { currentPart = -1; return; }
  currentPart = (int)(phase * SPEEDMAP_PARTS);
  if (currentPart >= SPEEDMAP_PARTS) currentPart = SPEEDMAP_PARTS - 1;
  if (minSideCm < SPEEDMAP_NEAR_CM || reversing || trapped || notMoving) trouble[currentPart] = true;
  if (!reversing && minSideCm < partMin[currentPart]) partMin[currentPart] = minSideCm;
}

float speedmap_factor() {
  if (!enabled || currentPart < 0) return 1.0f;
  float f = factor[currentPart];
  float next = factor[(currentPart + 1) % SPEEDMAP_PARTS];   // brake BEFORE the spot
  f = f < next ? f : next;
  if (!dynamicUp && !frozen && f > 1.0f) f = 1.0f;   // slow down only: never faster than set
  return f;
}

int speedmap_part() { return currentPart; }

// ---- track command ----
static void listTracks(Print &out) {
  Preferences p;
  p.begin("speedmap", true);
  out.printf("track: %s  (lap %.2f s, fingerprint %s, map %s)\nsaved tracks:", trackName, mapLapS,
             haveTmpl ? "yes" : "no", learnedAny() ? "learned" : "empty");
  char k[8];
  for (int i = 0; i < TRACK_SLOTS; i++) {
    key(k, 'n', i);
    String n = p.getString(k, "");
    if (n.length()) out.printf(" %s%s", n.c_str(), i == slot ? "*" : "");
  }
  out.println();
  p.end();
}

static bool validName(const char *n) {
  if (!n[0] || strlen(n) >= TRACK_NAME_LEN) return false;
  for (const char *c = n; *c; c++)
    if (!isalnum((unsigned char)*c) && *c != '-' && *c != '_') return false;
  return true;
}

static void selectTrack(const char *name, Print &out) {
  if (strcmp(name, trackName) == 0) { listTracks(out); return; }
  if (dirty) saveSlot();
  Preferences p;
  p.begin("speedmap", false);
  char k[8];
  int found = -1, empty = -1, lru = 0;
  uint32_t lruUse = UINT32_MAX;
  for (int i = 0; i < TRACK_SLOTS; i++) {
    key(k, 'n', i);
    String n = p.getString(k, "");
    if (n == name) found = i;
    else if (!n.length() && empty < 0) empty = i;
    key(k, 'u', i);
    uint32_t u = p.getUInt(k, 0);
    if (i != slot && u < lruUse) { lruUse = u; lru = i; }
  }
  if (found >= 0) {
    loadSlot(p, found);
    p.end();
    logEvent("track -> '%s' (known: lap %.2f s, fingerprint %s)", trackName, mapLapS, haveTmpl ? "yes" : "no");
  } else {
    int s = empty >= 0 ? empty : lru;
    key(k, 'n', s);
    String old = p.getString(k, "");
    p.end();
    slot = s;
    strlcpy(trackName, name, sizeof(trackName));
    resetMap();
    mapLapS = 0;
    haveTmpl = false;
    lap_sig_import(nullptr, 0);
    for (int j = 0; j < SPEEDMAP_PARTS; j++) { trouble[j] = false; partBase[j] = 0; }
    if (old.length()) logEvent("track memory full: '%s' forgotten", old.c_str());
    logEvent("track -> '%s' (new: learning from scratch)", trackName);
  }
  saveSlot();  // also remembers it as the current track
  listTracks(out);
}

// mode as in speedmap_mode(): 0 off, 1 slow down only, 2 dynamic, 3 frozen
void speedmap_set_mode(int mode) {
  if (mode == speedmap_mode() || mode < 0 || mode > 3) return;
  if (!robotExperimental() && mode != 0) { logEvent("speed learning: Shadow only for now"); return; }
  enabled = mode != 0;
  if (mode == 1 || mode == 2) { dynamicUp = mode == 2; frozen = false; }
  if (mode == 3) frozen = true;
  if (wasDriving) dirty = true; else saveSlot();   // (from the app mid-race: saved when the drive ends)
  logEvent("speed map: %s", modeName());
}

bool speedmap_command(const char *cmd, bool driving, Print &out) {
  if (strncmp(cmd, "grip", 4) == 0 && (cmd[4] == 0 || cmd[4] == ' ')) {
    const char *arg = cmd[4] ? cmd + 5 : "";
    float v;
    if (strcmp(arg, "on") == 0) speedmap_set_grip(true);
    else if (strcmp(arg, "off") == 0) speedmap_set_grip(false);
    else if (sscanf(arg, "drop %f", &v) == 1 && v >= 0 && v <= 50) { gripDrop = v; if (driving) gripDirty = true; else saveSlot(); }
    else if (sscanf(arg, "time %f", &v) == 1 && v >= 5 && v <= 3600) { gripTime = v; if (driving) gripDirty = true; else saveSlot(); }
    else if (strncmp(arg, "curve ", 6) == 0) {
      int c = -1;
      for (int k = 0; k < 3; k++) if (strcmp(arg + 6, GRIP_CURVES[k]) == 0) c = k;
      if (c < 0) { out.println("grip curve fast | linear | late"); return true; }
      gripCurve = c;
      if (driving) gripDirty = true; else saveSlot();
    }
    else if (arg[0]) { out.println("grip | grip on | grip off | grip drop <points> | grip time <s to 80%> | grip curve fast|linear|late"); return true; }
    out.printf("GRIP %s: %.0f s driven since wheels cleaned -> speed -%.1f (up to -%.1f, %s, 80%% after %.0f s)\n",
               gripOn ? "on" : "off", gripSec, gripDrop * gripShare(gripSec) * (gripOn ? 1 : 0), gripDrop,
               GRIP_CURVES[gripCurve], gripTime);
    return true;
  }
  if (strncmp(cmd, "track", 5) == 0 && (cmd[5] == 0 || cmd[5] == ' ')) {
    const char *arg = cmd[5] ? cmd + 6 : "";
    if (!arg[0]) { listTracks(out); return true; }
    if (driving) { out.println("track: not while driving"); return true; }
    if (strncmp(arg, "rename ", 7) == 0) {
      const char *nn = arg + 7;
      if (!validName(nn)) { out.printf("track: name = letters, digits, - or _, max %d\n", TRACK_NAME_LEN - 1); return true; }
      Preferences p;
      p.begin("speedmap", true);
      char k[8];
      bool taken = false;
      for (int i = 0; i < TRACK_SLOTS; i++) {
        key(k, 'n', i);
        if (i != slot && p.getString(k, "") == nn) taken = true;
      }
      p.end();
      if (taken) { out.printf("track: '%s' exists already\n", nn); return true; }
      logEvent("track renamed '%s' -> '%s'", trackName, nn);
      strlcpy(trackName, nn, sizeof(trackName));
      saveSlot();
      listTracks(out);
      return true;
    }
    if (!validName(arg)) { out.printf("track: name = letters, digits, - or _, max %d\n", TRACK_NAME_LEN - 1); return true; }
    selectTrack(arg, out);
    return true;
  }
  if (strncmp(cmd, "map", 3) != 0 || (cmd[3] != 0 && cmd[3] != ' ')) return false;
  const char *arg = cmd[3] ? cmd + 4 : "";
  // switching modes never deletes what was learned (only "map reset" does)
  if (!robotExperimental() && (strcmp(arg, "on") == 0 || strcmp(arg, "dynamic") == 0 || strcmp(arg, "freeze") == 0)) {
    out.println("speed learning: Shadow only for now - stays OFF on this robot");
    arg = "";   // just show the (OFF) state below
  }
  if (strcmp(arg, "on") == 0) {
    enabled = true; dynamicUp = false; frozen = false;
    saveSlot(); logEvent("speed map: slow down only (learning)");
  }
  else if (strcmp(arg, "dynamic") == 0) {
    enabled = true; dynamicUp = true; frozen = false;
    saveSlot(); logEvent("speed map: dynamic, slower + faster (learning)");
  }
  else if (strcmp(arg, "freeze") == 0) {
    enabled = true; frozen = true;
    saveSlot(); logEvent("speed map: frozen - uses what it learned, learns nothing");
  }
  else if (strcmp(arg, "off") == 0) { enabled = false; saveSlot(); logEvent("speed map OFF - kept, not used, not learning"); }
  else if (strcmp(arg, "reset") == 0) {
    if (driving) { out.println("map reset: not while driving"); return true; }
    resetMap(); mapLapS = 0; haveTmpl = false; lap_sig_import(nullptr, 0); saveSlot();
    for (int i = 0; i < SPEEDMAP_PARTS; i++) partBase[i] = 0;
    logEvent("speed map + lap mark of track '%s' reset", trackName);
  }
  else if (arg[0]) { out.println("map | map on | map dynamic | map freeze | map off | map reset | track [name] | track rename <new>"); return true; }
  char buf[120];
  describe(buf, sizeof(buf));
  out.println(buf);
  out.print("factors:");
  for (int i = 0; i < SPEEDMAP_PARTS; i++) out.printf(" %.2f", factor[i]);
  out.printf("\nmap learned at lap %.2f s; now: part %d, factor %.2f\n", mapLapS, currentPart + 1, speedmap_factor());
  return true;
}
