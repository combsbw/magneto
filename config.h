// config.h - the Magneto settings: JSON from the page into a checked, clamped Config struct.
//
// The raw JSON is stored as the page sent it (NVS) and handed back on GET /api/config, so the page
// owns the schema; the firmware reads only the fields it acts on. Pure C++ for the host tests.
#pragma once
#include "engine.h"
#include "filt.h"
#include "json.h"

namespace mg {

// Generic ESP32-S3 module (Seeed XIAO ESP32S3, Super Mini, DevKit). GPIO 1-18 and 21 are free and
// safe; GPIO 1-10 carry ADC1. Excluded: 0 (boot strap), 19/20 (USB), 26-32 (flash) and higher pins
// that octal PSRAM modules reserve - which also rules out the XIAO's D6/D7 (GPIO 43/44, the
// USB-serial pair). On the XIAO, GPIO 1-9 are the header pins D0-D5 and D8-D10.
inline bool pinAllowed(int p) { return (p >= 1 && p <= 18) || p == 21; }
inline bool pinAdc(int p) { return p >= 1 && p <= 10; }

struct Pins {
  int8_t drive;         // TC4420 input -> MOSFET gate. HIGH = coil on.
  int8_t hallC, hallP;  // 49E outputs: coil center, coil perimeter (ADC1)
  int8_t thC, thF;      // 10k NTC dividers: coil face, MOSFET (ADC1)
  int8_t r, g, b;       // status RGB legs (common anode: LOW = lit)
  int8_t com;           // RGB common pin, held at the anode rail; -1 when it is hardwired to 3V3
  int8_t coil;          // coil-rim LED; -1 when the board has none
  int8_t bat;           // battery divider midpoint (ADC1); -1 when there is no battery sense
  bool anode;           // status RGB is common-anode (inverted PWM)
  bool coilLow;         // coil LED is active low
};

// A pack read through a resistive divider. rTopK/rBotK are the divider itself, esr the pack's
// internal resistance (used to undo the sag the coil causes), adcLoadK the ADC input impedance
// correction (0 once a capacitor at the midpoint makes it unnecessary).
struct BattCfg {
  bool on;
  float rTopK, rBotK;
  float mAh;            // rated capacity, for turning the measured drain into an amp figure
  float esr;            // ohms
  float adcLoadK;
  float loadA;          // the page's predicted average coil current, for undoing the IR sag
  float floorSoc;       // the charge the runtime projection counts down to, 0..1
  bool warnOn;          // warn in the page when the projection runs under warnMin
  float warnMin;        // minutes
};

// The measurement probe, reached over ESP-NOW. When the probe owns the thermistors, the link is
// part of the safety chain - so losing it has to be treated as a fault, not as silence.
struct LinkCfg {
  bool on;
  bool required;     // a treatment stops if the link drops while it is running
  float lostSec;     // how long silence is tolerated before the link counts as down
};

struct Safety {
  float coilMaxF;    // coil-face thermistor limit, Fahrenheit internally
  float fetMaxF;
  float coilRateF;   // degF per minute
  float fetRateF;
  bool on;           // master enable; off = thermal shutoff bypassed (the page warns loudly)
  bool needReset;    // a trip must be reset before the next start
  bool needProbe;    // refuse to start when an enabled probe reads open
  // Magnet escape hatch: a steady DC field held on either hall sensor reboots the board into its
  // own access point, so a device sitting on an unreachable local network can always be recovered
  // with nothing but a magnet. Only armed while the board is on a local network.
  bool magAp;        // enabled
  float magUt;       // |B| that counts as "a magnet is on it", microtesla
  float magSec;      // how long it has to stay there
};

struct LedCfg {
  uint8_t mode;      // 0 fixed color, 1 stage colors (plan drives it), 2 data feedback
  Rgb col;           // fixed color
  uint8_t master;    // 0..100 overall brightness
  uint8_t dataSrc;   // 0 coil temp, 1 fet temp, 2 |B| average, 3 dB/dt
  float dataMin, dataMax;   // feedback range mapped blue -> green -> amber -> red
  uint8_t coilBright;       // coil LED brightness 0..100
};

struct HallCfg {
  float sens5c, sens5p;   // mV per gauss at 5 V supply (49E ~1.4) for center / perimeter
  float vcc;              // sensor supply
  bool ratio;             // ratiometric: sensitivity scales with vcc/5
};

struct ThermCfg {
  float beta;     // NTC beta (3950 typical)
  float r0k;      // resistance at 25 C, kilohm
  float rsk;      // fixed divider resistor, kilohm
  bool top;       // true: NTC between 3V3 and the pin; false: NTC between the pin and GND
};

// Signal cleaning for the measurement pipeline (sense.cpp): display smoothing strength, an optional
// mains-hum notch applied to both hall channels ahead of the ring/fold/FFT, and spectrum averaging.
// mode 0 / notch off / specAvg 0 reproduces the firmware's pre-filtering behavior exactly.
struct FiltCfg {
  uint8_t mode;      // 0 raw, 1 light, 2 medium, 3 heavy (see filt.h filtFieldHz/filtDbHz)
  bool notch;        // mains-hum notch enabled
  uint8_t notchHz;   // 50 or 60
  uint8_t specAvg;   // 0..4, spectrum frame-to-frame averaging (see filt.h filtSpecAlpha)
  float hpHz;        // band-pass high-pass corner, Hz; 0 = off (see filt.h bandCoeffs)
  float lpHz;        // band-pass low-pass corner, Hz; 0 = off
};

struct Config {
  Pins pins;
  BattCfg bat;
  LinkCfg link;
  Plan plan;
  float maxHz, maxPw;      // slider ceilings; 0 = none. Enforced on tune while the coil is on.
  Safety safe;
  LedCfg led;
  HallCfg hall;
  ThermCfg therm;
  FiltCfg filt;

  void setDefaults() {
    // drive, hallC, hallP, thC, thF, r, g, b, com, coil, bat   (-1 = not fitted)
    // XIAO silkscreen: drive D8, RGB R=D5 G=D3 B=D2 with the common anode held high on D4, and the
    // battery divider on D0. These are the defaults for a board with no stored settings at all;
    // a config that predates these fields is handled in cfgFromJson, where "absent" means
    // "not fitted" so a new field can never collide with a pin an existing board already uses.
    pins = Pins{7, -1, -1, -1, -1, 6, 4, 3, 5, -1, 1, true, false};
    bat = BattCfg{true, 100.f, 100.f, 1100.f, 0.15f, 0.f, 0.f, 0.03f, true, 10.f};
    link = LinkCfg{true, true, 3.f};
    plan.reset();
    plan.n = 1;
    plan.st[0] = Stage{true, 10.f, 100.f, 1200.f, Rgb{80.f, 200.f, 255.f}};
    maxHz = 0; maxPw = 0;
    safe = Safety{110.f, 140.f, 20.f, 20.f, true, true, false, true, 3000.f, 5.f};
    led = LedCfg{0, Rgb{80.f, 200.f, 255.f}, 80, 0, 70.f, 110.f, 100};
    hall = HallCfg{1.4f, 1.4f, 3.3f, true};
    therm = ThermCfg{3950.f, 10.f, 10.f, false};
    filt = FiltCfg{0, false, 60, 0, 0.f, 0.f};
  }
};

// ---- JSON -> Config -------------------------------------------------------------------------------------------------

inline bool hexNib(char c, int* v) {
  if (c >= '0' && c <= '9') { *v = c - '0'; return true; }
  if (c >= 'a' && c <= 'f') { *v = c - 'a' + 10; return true; }
  if (c >= 'A' && c <= 'F') { *v = c - 'A' + 10; return true; }
  return false;
}

// "#rrggbb" -> Rgb. Anything else leaves the color alone.
inline void parseColor(const char* s, Rgb* out) {
  if (!s || s[0] != '#' || strlen(s) != 7) return;
  int v[6];
  for (int i = 0; i < 6; i++) if (!hexNib(s[1 + i], &v[i])) return;
  out->r = (float)(v[0] * 16 + v[1]);
  out->g = (float)(v[2] * 16 + v[3]);
  out->b = (float)(v[4] * 16 + v[5]);
}

struct CfgCtx {
  Config* c;
  bool sawCom, sawBat;      // absent in the document means "this board has not got one"

  // Stages arrive sparse ("stages.2.hz"); collected here then packed.
  Stage raw[STAGE_MAX];
  int rFrom, rTo, rN;
};

inline void cfgLeaf(void* vctx, const char* path, char type, double num, const char* str) {
  CfgCtx* x = (CfgCtx*)vctx;
  Config& c = *x->c;
  float f = (float)num;
  int i = (int)num;

  if (strncmp(path, "pins.", 5) == 0) {
    const char* k = path + 5;
    if (!strcmp(k, "drive")) c.pins.drive = (int8_t)i;
    else if (!strcmp(k, "hallC")) c.pins.hallC = (int8_t)i;
    else if (!strcmp(k, "hallP")) c.pins.hallP = (int8_t)i;
    else if (!strcmp(k, "thC")) c.pins.thC = (int8_t)i;
    else if (!strcmp(k, "thF")) c.pins.thF = (int8_t)i;
    else if (!strcmp(k, "r")) c.pins.r = (int8_t)i;
    else if (!strcmp(k, "g")) c.pins.g = (int8_t)i;
    else if (!strcmp(k, "b")) c.pins.b = (int8_t)i;
    else if (!strcmp(k, "com")) { c.pins.com = (int8_t)i; x->sawCom = true; }
    else if (!strcmp(k, "coil")) c.pins.coil = (int8_t)i;
    else if (!strcmp(k, "bat")) { c.pins.bat = (int8_t)i; x->sawBat = true; }
    else if (!strcmp(k, "anode")) c.pins.anode = num != 0;
    else if (!strcmp(k, "coilLow")) c.pins.coilLow = num != 0;
    return;
  }
  if (strncmp(path, "link.", 5) == 0) {
    const char* k = path + 5;
    if (!strcmp(k, "on")) c.link.on = num != 0;
    else if (!strcmp(k, "required")) c.link.required = num != 0;
    else if (!strcmp(k, "lostSec")) c.link.lostSec = clampf(f, 1.f, 60.f);
    return;
  }
  if (strncmp(path, "bat.", 4) == 0) {
    const char* k = path + 4;
    if (!strcmp(k, "on")) c.bat.on = num != 0;
    else if (!strcmp(k, "rTop")) c.bat.rTopK = clampf(f, 0.f, 10000.f);
    else if (!strcmp(k, "rBot")) c.bat.rBotK = clampf(f, 0.1f, 10000.f);
    else if (!strcmp(k, "mAh")) c.bat.mAh = clampf(f, 50.f, 100000.f);
    else if (!strcmp(k, "esr")) c.bat.esr = clampf(f, 0.f, 5.f);
    else if (!strcmp(k, "adcLoad")) c.bat.adcLoadK = clampf(f, 0.f, 10000.f);
    else if (!strcmp(k, "loadA")) c.bat.loadA = clampf(f, 0.f, 50.f);
    else if (!strcmp(k, "floor")) c.bat.floorSoc = clampf(f, 0.f, 0.5f);
    else if (!strcmp(k, "warnOn")) c.bat.warnOn = num != 0;
    else if (!strcmp(k, "warnMin")) c.bat.warnMin = clampf(f, 1.f, 600.f);
    return;
  }
  if (strncmp(path, "run.stages.", 11) == 0) {
    int si = path[11] - '0';
    const char* k = path + 13;
    if (si < 0 || si >= STAGE_MAX || path[12] != '.') return;
    Stage& s = x->raw[si];
    if (!strcmp(k, "on")) s.on = num != 0;
    else if (!strcmp(k, "hz")) s.hz = snapHz(f);
    else if (!strcmp(k, "pw")) s.pwUs = snapPw(f);
    else if (!strcmp(k, "sec")) s.sec = clampf(f, 0.f, 6.f * 3600.f);
    else if (!strcmp(k, "col") && type == 's') parseColor(str, &s.col);
    return;
  }
  if (strncmp(path, "run.", 4) == 0) {
    const char* k = path + 4;
    if (!strcmp(k, "rFrom")) x->rFrom = i;
    else if (!strcmp(k, "rTo")) x->rTo = i;
    else if (!strcmp(k, "rN")) x->rN = i < 1 ? 1 : (i > 10 ? 10 : i);
    return;
  }
  if (!strcmp(path, "max.hz")) { c.maxHz = f <= 0 ? 0 : snapHz(f); return; }
  if (!strcmp(path, "max.pw")) { c.maxPw = f <= 0 ? 0 : snapPw(f); return; }

  if (strncmp(path, "safe.", 5) == 0) {
    const char* k = path + 5;
    if (!strcmp(k, "coilMax")) c.safe.coilMaxF = clampf(f, 80.f, 180.f);
    else if (!strcmp(k, "fetMax")) c.safe.fetMaxF = clampf(f, 80.f, 220.f);
    else if (!strcmp(k, "coilRate")) c.safe.coilRateF = clampf(f, 1.f, 120.f);
    else if (!strcmp(k, "fetRate")) c.safe.fetRateF = clampf(f, 1.f, 120.f);
    else if (!strcmp(k, "on")) c.safe.on = num != 0;
    else if (!strcmp(k, "needReset")) c.safe.needReset = num != 0;
    else if (!strcmp(k, "needProbe")) c.safe.needProbe = num != 0;
    else if (!strcmp(k, "magAp")) c.safe.magAp = num != 0;
    else if (!strcmp(k, "magUt")) c.safe.magUt = clampf(f, 200.f, 100000.f);
    else if (!strcmp(k, "magSec")) c.safe.magSec = clampf(f, 1.f, 60.f);
    return;
  }
  if (strncmp(path, "led.", 4) == 0) {
    const char* k = path + 4;
    if (!strcmp(k, "mode")) c.led.mode = (uint8_t)(i < 0 ? 0 : (i > 2 ? 2 : i));
    else if (!strcmp(k, "col") && type == 's') parseColor(str, &c.led.col);
    else if (!strcmp(k, "master")) c.led.master = (uint8_t)clampf(f, 0.f, 100.f);
    else if (!strcmp(k, "dataSrc")) c.led.dataSrc = (uint8_t)(i < 0 ? 0 : (i > 3 ? 3 : i));
    else if (!strcmp(k, "dataMin")) c.led.dataMin = f;
    else if (!strcmp(k, "dataMax")) c.led.dataMax = f;
    else if (!strcmp(k, "coilBright")) c.led.coilBright = (uint8_t)clampf(f, 0.f, 100.f);
    return;
  }
  if (strncmp(path, "hall.", 5) == 0) {
    const char* k = path + 5;
    if (!strcmp(k, "sens5c")) c.hall.sens5c = clampf(f, 0.1f, 20.f);
    else if (!strcmp(k, "sens5p")) c.hall.sens5p = clampf(f, 0.1f, 20.f);
    else if (!strcmp(k, "vcc")) c.hall.vcc = clampf(f, 2.5f, 5.5f);
    else if (!strcmp(k, "ratio")) c.hall.ratio = num != 0;
    return;
  }
  if (strncmp(path, "therm.", 6) == 0) {
    const char* k = path + 6;
    if (!strcmp(k, "beta")) c.therm.beta = clampf(f, 1000.f, 8000.f);
    else if (!strcmp(k, "r0")) c.therm.r0k = clampf(f, 0.5f, 500.f);
    else if (!strcmp(k, "rs")) c.therm.rsk = clampf(f, 0.5f, 500.f);
    else if (!strcmp(k, "top")) c.therm.top = num != 0;
    return;
  }
  if (strncmp(path, "filt.", 5) == 0) {
    const char* k = path + 5;
    if (!strcmp(k, "mode")) c.filt.mode = filtModeClamp(i);
    else if (!strcmp(k, "notch")) c.filt.notch = num != 0;
    else if (!strcmp(k, "notchHz")) c.filt.notchHz = i >= 55 ? 60 : 50;
    else if (!strcmp(k, "specAvg")) c.filt.specAvg = specAvgClamp(i);
    else if (!strcmp(k, "hp")) c.filt.hpHz = f > 0.f ? clampf(f, 0.05f, 4000.f) : 0.f;
    else if (!strcmp(k, "lp")) c.filt.lpHz = f > 0.f ? clampf(f, 0.5f, 4500.f) : 0.f;
    return;
  }
}

// Every assigned pin, in a fixed order, for the duplicate check.
inline int cfgPinList(const Pins& p, int8_t* out) {
  out[0] = p.drive; out[1] = p.hallC; out[2] = p.hallP; out[3] = p.thC; out[4] = p.thF;
  out[5] = p.r; out[6] = p.g; out[7] = p.b; out[8] = p.coil; out[9] = p.com; out[10] = p.bat;
  return 11;
}

// -1 means "this board does not have one". The sensors, the coil LED, the battery divider and the
// RGB common (hardwired to 3V3 on some boards) are all optional; only the coil drive and the three
// RGB legs are required. An unfitted pin claims no GPIO, so it cannot collide with anything.
inline bool pinFitted(int p) { return p >= 0; }

inline bool pinsValid(const Pins& p) {
  if (!pinAllowed(p.drive) || !pinAllowed(p.r) || !pinAllowed(p.g) || !pinAllowed(p.b)) return false;
  int8_t v[11];
  int n = cfgPinList(p, v);
  for (int i = 0; i < n; i++) {
    if (!pinFitted(v[i])) continue;
    if (!pinAllowed(v[i])) return false;
    for (int j = i + 1; j < n; j++) if (pinFitted(v[j]) && v[i] == v[j]) return false;
  }
  // anything analog that IS fitted has to sit on an ADC1 pin
  const int8_t adcPins[5] = {p.hallC, p.hallP, p.thC, p.thF, p.bat};
  for (int i = 0; i < 5; i++) if (pinFitted(adcPins[i]) && !pinAdc(adcPins[i])) return false;
  return true;
}

// Parse the page's settings JSON. Returns false only for unparseable JSON. Bad pins fall back to the
// defaults (polarity kept) and *pinsOk reports it, so one bad select never bricks the board.
inline bool cfgFromJson(const char* s, size_t n, Config& out, bool* pinsOk) {
  out.setDefaults();
  CfgCtx x;
  x.c = &out;
  x.rFrom = -1; x.rTo = -1; x.rN = 1;
  x.sawCom = false; x.sawBat = false;
  for (int i = 0; i < STAGE_MAX; i++) x.raw[i] = Stage{false, 10.f, 100.f, 0.f, Rgb{80.f, 200.f, 255.f}};
  if (!jsonWalk(s, n, cfgLeaf, &x)) return false;

  // Pack enabled stages; remap the repeat span from raw indices to packed ones.
  Plan p;
  p.reset();
  int map[STAGE_MAX];
  for (int i = 0; i < STAGE_MAX; i++) map[i] = -1;
  for (int i = 0; i < STAGE_MAX; i++) {
    if (!x.raw[i].on) continue;
    map[i] = p.n;
    p.st[p.n++] = x.raw[i];
  }
  if (p.n == 0) { p.st[0] = Stage{true, 10.f, 100.f, 0.f, out.led.col}; p.n = 1; }
  if (x.rFrom >= 0 && x.rFrom < STAGE_MAX && x.rTo >= x.rFrom && x.rTo < STAGE_MAX && x.rN > 1 &&
      map[x.rFrom] >= 0 && map[x.rTo] >= 0) {
    p.repFrom = map[x.rFrom];
    p.repTo = map[x.rTo];
    p.repN = x.rN;
  }
  out.plan = p;

  // Ceilings apply to every stage too: the plan cannot smuggle a value past them. The period cap
  // goes on afterwards, so no stage can ask for a pulse as long as its own period.
  for (int i = 0; i < p.n; i++) {
    Stage& st = out.plan.st[i];
    if (out.maxHz > 0 && st.hz > out.maxHz) st.hz = out.maxHz;
    st.pwUs = pwFor(st.hz, st.pwUs, out.maxPw);
  }

  // A document written before these pins existed describes a board without them. Inheriting the
  // defaults instead would hand that board a pin it never had - and quite possibly one already
  // spoken for, which would fail validation and reset every pin it DID set.
  if (!x.sawCom) out.pins.com = -1;
  if (!x.sawBat) out.pins.bat = -1;

  bool ok = pinsValid(out.pins);
  if (!ok) {
    Config d;
    d.setDefaults();
    bool anode = out.pins.anode, coilLow = out.pins.coilLow;
    out.pins = d.pins;
    out.pins.anode = anode;
    out.pins.coilLow = coilLow;
  }
  if (pinsOk) *pinsOk = ok;
  return true;
}

// Saved setups: the board stores the list the page sends, shape-checked only (valid JSON, top-level array).
inline bool presetsJsonOk(const char* s, size_t n) {
  size_t i = 0;
  while (i < n && (s[i] == ' ' || s[i] == '\n' || s[i] == '\r' || s[i] == '\t')) i++;
  if (i >= n || s[i] != '[') return false;
  struct Noop { static void fn(void*, const char*, char, double, const char*) {} };
  return jsonWalk(s, n, Noop::fn, nullptr);
}

}  // namespace mg
