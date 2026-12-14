// pcfg.h - the probe's settings: what is wired where, and the numbers each instrument needs.
//
// The page is the only editor. It POSTs the whole document to /api/config, the board parses it
// here, stores the text verbatim in NVS and answers with a revision - the same arrangement the
// controller uses, for the same reason: one source of truth, and a reload gets back exactly what
// was last sent rather than a round trip through a struct.
//
// Pin rules on the S3: anything analog has to live on ADC1 (GPIO 1-10), because ADC2 belongs to
// Wi-Fi and a continuous DMA scan on it stops the moment the radio wants the SAR. Digital roles
// (I2C, the excitation output) can take any ordinary GPIO. A bad pin set is refused as a set - the
// defaults come back and the reply says so - so one wrong choice in a dropdown cannot leave the
// board half-rewired.
//
// Pure C++ with no Arduino headers, so test/host_test.cpp covers the parser.
#pragma once
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "ads.h"
#include "bio.h"
#include "max3010x.h"
#include "json.h"
#include "pickup.h"

namespace mg {

inline bool pPinAllowed(int p) { return (p >= 1 && p <= 18) || p == 21; }
inline bool pPinAdc(int p) { return p >= 1 && p <= 10; }
inline bool pPinFitted(int p) { return p >= 0; }

// Every pin the probe can claim. -1 is "not fitted" for all of them: a board with nothing but a
// magnetometer is as valid as one carrying every sensor at once.
struct ProbePins {
  int8_t hallC, hallP;   // 49E hall sensors, analog
  int8_t thC, thF;       // 10k NTC thermistors, analog
  int8_t pickup;         // pickup coil input, analog
  int8_t exc;            // excitation output for active mode, digital
  int8_t sda, scl;       // I2C for the magnetometer, digital
  int8_t aSck, aMiso, aMosi, aCs, aDrdy;   // SPI to the ADS1220 / ADS1256, digital
  int8_t mSda, mScl;                       // the pulse oximeter's own I2C, digital
};

// The pickup coil as the page states it: turns and the enclosed area of ONE turn in mm^2 (the page
// works in millimetres, the physics works in metres), the gain of whatever sits between the coil
// and the ADC, and the two corner frequencies the chain needs. exciteHz > 0 is active mode.
struct PickupUi {
  float turns, areaMm2, gain, cornerHz, biasHz, exciteHz, tauSec;
};

struct QmcUi {
  bool on;
  uint8_t mode, odr, rng;
};

// The external 24-bit front end. kind picks a biopotential preset (bio.h), which carries the band,
// the rate and the gain; gain and sps override the preset when the page wants to, and 0 means
// "take the preset's".
struct AdsUi {
  uint8_t chip;        // mg::AdsChip
  uint8_t kind;        // mg::BioKind
  float gain, sps, vref;
  bool intRef, notch;
  uint8_t notchHz, pair;
};

// The pulse oximeter. The pulse width sets the ADC resolution AND caps the sample rate, so the
// two are chosen together; the driver reports what it actually got.
struct MaxUi {
  bool on, autoLed;
  float sps, ledMa;
  uint8_t pw, range, avg;
};

// A Bluetooth heart-rate strap. No pins: it is a radio. The name is a substring to match when
// more than one strap is in the room; empty takes the first heart-rate device that answers.
struct StrapUi {
  bool on;
  char name[24];
};

// A Muse headband. Like the strap it needs no pins. The preset decides which characteristics
// produce data at all - "21" is EEG plus the optical channels on a Muse 2 or S - and a connection
// made without choosing one is up, subscribed and silent.
struct MuseUi {
  bool on, ppg;
  char name[24];
  char preset[8];
};

// Pulse arrival time. pathM is the heart-to-sensor distance along the arteries, which nobody can
// measure directly - a surface measurement is the usual proxy and the dominant error in the
// absolute velocity. pepMs is the assumed pre-ejection period used to estimate the vascular part
// alone; it is an assumption, and the page shows the number that rests on it beside the one that
// does not.
struct PttUi {
  float pathM, pepMs;
};

struct ProbeCfg {
  ProbePins pins;
  PickupUi pk;
  QmcUi qmc;
  AdsUi ads;
  MaxUi max;
  StrapUi strap;
  MuseUi muse;
  PttUi ptt;

  // NOTHING is fitted and nothing is switched on until someone says so. A default pin assignment
  // is a claim about hardware this firmware cannot see: it makes an unpopulated input read as a
  // sensor at 1.6 V, it starts an I2C bus onto pins that may be carrying something else entirely,
  // and it means "not fitted" has to be discovered and undone rather than simply left alone. The
  // numbers below are the only ones that cannot be wrong about a board nobody has described yet.
  void setDefaults() {
    pins = ProbePins{-1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1};
    pk = PickupUi{50.f, 100.f, 1.f, 1.f, 0.5f, 0.f, 0.05f};
    qmc = QmcUi{false, 3, 3, 2};
    ads = AdsUi{ADS_NONE, BIO_ECG, 0.f, 0.f, 2.048f, true, true, 60, 0};
    max = MaxUi{false, true, 100.f, 6.4f, 3, 1, 2};
    strap = StrapUi{false, ""};
    muse = MuseUi{false, true, "", "21"};
    ptt = PttUi{0.f, 90.f};
  }

  // The DSP's view of the same numbers (pickup.h works in m^2 and in coil volts).
  PickupCfg pickup() const {
    PickupCfg c;
    c.turns = pk.turns;
    c.areaM2 = pk.areaMm2 * 1e-6f;
    c.gain = pk.gain;
    c.cornerHz = pk.cornerHz;
    c.biasHz = pk.biasHz;
    c.exciteHz = pPinFitted(pins.exc) ? pk.exciteHz : 0.f;   // no output pin, no active mode
    c.tauSec = pk.tauSec;
    return c;
  }
};

inline int pcfgPinList(const ProbePins& p, int8_t* out) {
  out[0] = p.hallC; out[1] = p.hallP; out[2] = p.thC; out[3] = p.thF;
  out[4] = p.pickup; out[5] = p.exc; out[6] = p.sda; out[7] = p.scl;
  out[8] = p.aSck; out[9] = p.aMiso; out[10] = p.aMosi; out[11] = p.aCs; out[12] = p.aDrdy;
  out[13] = p.mSda; out[14] = p.mScl;
  return 15;
}

inline bool pcfgPinsValid(const ProbePins& p) {
  int8_t v[15];
  const int n = pcfgPinList(p, v);
  for (int i = 0; i < n; i++) {
    if (!pPinFitted(v[i])) continue;
    if (!pPinAllowed(v[i])) return false;
    for (int j = i + 1; j < n; j++) if (pPinFitted(v[j]) && v[i] == v[j]) return false;
  }
  // The analog roles have to be on ADC1; the digital ones must not sit on an input-only pin.
  const int8_t an[5] = {p.hallC, p.hallP, p.thC, p.thF, p.pickup};
  for (int i = 0; i < 5; i++) if (pPinFitted(an[i]) && !pPinAdc(an[i])) return false;
  return true;
}

// ---- parsing -----------------------------------------------------------------------------------
struct PCfgCtx {
  ProbeCfg* c;
  bool sawPickup, sawExc, sawAds, sawMax;   // absent means "this board has not got one"
};

// Truncate rather than overrun: the page can send any name a person typed.
inline void pcfgCopyStr(char* dst, size_t cap, const char* src) {
  if (!dst || !cap) return;
  size_t n = src ? strlen(src) : 0;
  if (n >= cap) n = cap - 1;
  if (n) memcpy(dst, src, n);
  dst[n] = 0;
}

inline float pClampF(double v, float lo, float hi) {
  float f = (float)v;
  if (!(f == f)) return lo;                 // NaN
  return f < lo ? lo : (f > hi ? hi : f);
}

inline void pcfgLeaf(void* ctx, const char* path, char type, double num, const char* str) {
  PCfgCtx* x = (PCfgCtx*)ctx;
  ProbeCfg& c = *x->c;
  const int i = (int)num;
  // Only the strap's name is a string. Everywhere else a string is ignored rather than coerced
  // into a zero, which would silently unassign a pin.
  const bool isStr = type == 's';

  if (!strncmp(path, "pins.", 5)) {
    if (isStr) return;
    const char* k = path + 5;
    const int8_t v = (int8_t)(i < -1 ? -1 : (i > 48 ? -1 : i));
    if (!strcmp(k, "hallC")) c.pins.hallC = v;
    else if (!strcmp(k, "hallP")) c.pins.hallP = v;
    else if (!strcmp(k, "thC")) c.pins.thC = v;
    else if (!strcmp(k, "thF")) c.pins.thF = v;
    else if (!strcmp(k, "pickup")) { c.pins.pickup = v; x->sawPickup = true; }
    else if (!strcmp(k, "exc")) { c.pins.exc = v; x->sawExc = true; }
    else if (!strcmp(k, "sda")) c.pins.sda = v;
    else if (!strcmp(k, "scl")) c.pins.scl = v;
    else if (!strcmp(k, "aSck")) { c.pins.aSck = v; x->sawAds = true; }
    else if (!strcmp(k, "aMiso")) { c.pins.aMiso = v; x->sawAds = true; }
    else if (!strcmp(k, "aMosi")) { c.pins.aMosi = v; x->sawAds = true; }
    else if (!strcmp(k, "aCs")) { c.pins.aCs = v; x->sawAds = true; }
    else if (!strcmp(k, "aDrdy")) { c.pins.aDrdy = v; x->sawAds = true; }
    else if (!strcmp(k, "mSda")) { c.pins.mSda = v; x->sawMax = true; }
    else if (!strcmp(k, "mScl")) { c.pins.mScl = v; x->sawMax = true; }
    return;
  }
  if (!strncmp(path, "pickup.", 7)) {
    if (isStr) return;
    const char* k = path + 7;
    // Turns and area are divisors in the Faraday scaling, so zero is allowed and means "unstated":
    // pickup.h answers 0 rather than dividing. Everything else is clamped to a usable span.
    if (!strcmp(k, "turns")) c.pk.turns = pClampF(num, 0.f, 100000.f);
    else if (!strcmp(k, "area")) c.pk.areaMm2 = pClampF(num, 0.f, 1e6f);
    else if (!strcmp(k, "gain")) c.pk.gain = pClampF(num, 1e-4f, 10000.f);
    else if (!strcmp(k, "corner")) c.pk.cornerHz = pClampF(num, 0.05f, 100.f);
    else if (!strcmp(k, "bias")) c.pk.biasHz = pClampF(num, 0.02f, 50.f);
    else if (!strcmp(k, "exc")) {
      // Active mode runs 200-2000 Hz; 0 is off. Anything between is snapped up to the bottom of
      // the band rather than silently run out of range.
      const float f = pClampF(num, 0.f, 2000.f);
      c.pk.exciteHz = f <= 0.f ? 0.f : (f < 200.f ? 200.f : f);
    }
    else if (!strcmp(k, "tau")) c.pk.tauSec = pClampF(num, 0.002f, 2.f);
    return;
  }
  if (!strncmp(path, "ads.", 4)) {
    if (isStr) return;
    const char* k = path + 4;
    if (!strcmp(k, "chip")) c.ads.chip = (uint8_t)(i == 1 ? ADS_1220 : (i == 2 ? ADS_1256 : ADS_NONE));
    else if (!strcmp(k, "kind")) c.ads.kind = (uint8_t)(i < 0 ? 0 : (i > BIO_EEG ? 0 : i));
    // 0 means "whatever the preset says", which is how the page asks for the recommended setting
    // rather than having to know it.
    else if (!strcmp(k, "gain")) c.ads.gain = pClampF(num, 0.f, 128.f);
    else if (!strcmp(k, "sps")) c.ads.sps = pClampF(num, 0.f, 30000.f);
    else if (!strcmp(k, "vref")) c.ads.vref = pClampF(num, 0.5f, 5.f);
    else if (!strcmp(k, "intref")) c.ads.intRef = num != 0;
    else if (!strcmp(k, "notch")) c.ads.notch = num != 0;
    else if (!strcmp(k, "nhz")) c.ads.notchHz = (uint8_t)(i == 50 ? 50 : 60);
    else if (!strcmp(k, "pair")) c.ads.pair = (uint8_t)(i ? 1 : 0);
    return;
  }
  if (!strncmp(path, "max.", 4)) {
    if (isStr) return;
    const char* k = path + 4;
    if (!strcmp(k, "on")) c.max.on = num != 0;
    else if (!strcmp(k, "auto")) c.max.autoLed = num != 0;
    else if (!strcmp(k, "sps")) c.max.sps = pClampF(num, 50.f, 3200.f);
    else if (!strcmp(k, "led")) c.max.ledMa = pClampF(num, 0.f, 50.f);
    else if (!strcmp(k, "pw")) c.max.pw = (uint8_t)(i < 0 ? 0 : (i > 3 ? 3 : i));
    else if (!strcmp(k, "range")) c.max.range = (uint8_t)(i < 0 ? 0 : (i > 3 ? 3 : i));
    // 110b and 111b are also 32 averages, so there is nothing above index 5 worth writing.
    else if (!strcmp(k, "avg")) c.max.avg = (uint8_t)(i < 0 ? 0 : (i > 5 ? 5 : i));
    return;
  }
  if (!strncmp(path, "strap.", 6)) {
    const char* k = path + 6;
    if (!strcmp(k, "on")) { if (!isStr) c.strap.on = num != 0; }
    else if (!strcmp(k, "name") && isStr && str) pcfgCopyStr(c.strap.name, sizeof c.strap.name, str);
    return;
  }
  if (!strncmp(path, "ptt.", 4)) {
    if (isStr) return;
    const char* k = path + 4;
    if (!strcmp(k, "path")) c.ptt.pathM = pClampF(num, 0.f, 3.f);
    else if (!strcmp(k, "pep")) c.ptt.pepMs = pClampF(num, 0.f, 200.f);
    return;
  }
  if (!strncmp(path, "muse.", 5)) {
    const char* k = path + 5;
    if (!strcmp(k, "on")) { if (!isStr) c.muse.on = num != 0; }
    else if (!strcmp(k, "ppg")) { if (!isStr) c.muse.ppg = num != 0; }
    else if (!strcmp(k, "name") && isStr && str) pcfgCopyStr(c.muse.name, sizeof c.muse.name, str);
    else if (!strcmp(k, "preset") && isStr && str) pcfgCopyStr(c.muse.preset, sizeof c.muse.preset, str);
    return;
  }
  if (!strncmp(path, "qmc.", 4)) {
    if (isStr) return;
    const char* k = path + 4;
    if (!strcmp(k, "on")) c.qmc.on = num != 0;
    else if (!strcmp(k, "mode")) c.qmc.mode = (uint8_t)(i == 1 ? 1 : 3);
    else if (!strcmp(k, "odr")) c.qmc.odr = (uint8_t)(i < 0 ? 0 : (i > 3 ? 3 : i));
    else if (!strcmp(k, "rng")) c.qmc.rng = (uint8_t)(i < 0 ? 0 : (i > 3 ? 3 : i));
    return;
  }
}

// Returns false only for unparseable JSON. A bad pin set falls back to the defaults and *pinsOk
// reports it, so one wrong dropdown never leaves the board half-rewired.
inline bool pcfgFromJson(const char* s, size_t n, ProbeCfg& out, bool* pinsOk) {
  out.setDefaults();
  PCfgCtx x;
  x.c = &out;
  x.sawPickup = false;
  x.sawExc = false;
  x.sawAds = false;
  x.sawMax = false;
  if (!jsonWalk(s, n, pcfgLeaf, &x)) return false;
  // A document written before these roles existed describes a board without them; inheriting a
  // default would hand it a pin it never had, quite possibly one already spoken for.
  if (!x.sawPickup) out.pins.pickup = -1;
  if (!x.sawExc) out.pins.exc = -1;
  if (!x.sawAds) {
    out.pins.aSck = out.pins.aMiso = out.pins.aMosi = -1;
    out.pins.aCs = out.pins.aDrdy = -1;
  }
  if (!x.sawMax) out.pins.mSda = out.pins.mScl = -1;
  const bool ok = pcfgPinsValid(out.pins);
  if (!ok) {
    ProbeCfg d;
    d.setDefaults();
    out.pins = d.pins;
  }
  if (pinsOk) *pinsOk = ok;
  return true;
}


// ---- writing -----------------------------------------------------------------------------------
// The board serialises its own settings rather than storing the page's text verbatim. The document
// is small enough that a round trip through the struct loses nothing, and it means every path that
// can change a setting - a POST from the Settings tab, a mode button on the Live tab - produces the
// same document, so what is saved and what the page reads back cannot drift apart.
inline int pcfgToJson(char* buf, size_t cap, const ProbeCfg& c) {
  return snprintf(buf, cap,
    "{\"pins\":{\"hallC\":%d,\"hallP\":%d,\"thC\":%d,\"thF\":%d,\"pickup\":%d,\"exc\":%d,"
    "\"sda\":%d,\"scl\":%d,\"aSck\":%d,\"aMiso\":%d,\"aMosi\":%d,\"aCs\":%d,\"aDrdy\":%d,"
    "\"mSda\":%d,\"mScl\":%d},"
    "\"pickup\":{\"turns\":%.1f,\"area\":%.2f,\"gain\":%.4f,\"corner\":%.3f,\"bias\":%.3f,"
    "\"exc\":%.1f,\"tau\":%.4f},"
    "\"ads\":{\"chip\":%u,\"kind\":%u,\"gain\":%.1f,\"sps\":%.0f,\"vref\":%.4f,"
    "\"intref\":%s,\"notch\":%s,\"nhz\":%u,\"pair\":%u},"
    "\"max\":{\"on\":%s,\"auto\":%s,\"sps\":%.0f,\"led\":%.2f,\"pw\":%u,\"range\":%u,\"avg\":%u},"
    "\"strap\":{\"on\":%s,\"name\":\"%s\"},"
    "\"muse\":{\"on\":%s,\"ppg\":%s,\"name\":\"%s\",\"preset\":\"%s\"},"
    "\"ptt\":{\"path\":%.3f,\"pep\":%.0f},"
    "\"qmc\":{\"on\":%s,\"mode\":%u,\"odr\":%u,\"rng\":%u}}",
    c.pins.hallC, c.pins.hallP, c.pins.thC, c.pins.thF, c.pins.pickup, c.pins.exc,
    c.pins.sda, c.pins.scl, c.pins.aSck, c.pins.aMiso, c.pins.aMosi, c.pins.aCs, c.pins.aDrdy,
    c.pins.mSda, c.pins.mScl,
    c.pk.turns, c.pk.areaMm2, c.pk.gain, c.pk.cornerHz, c.pk.biasHz, c.pk.exciteHz, c.pk.tauSec,
    (unsigned)c.ads.chip, (unsigned)c.ads.kind, c.ads.gain, c.ads.sps, c.ads.vref,
    c.ads.intRef ? "true" : "false", c.ads.notch ? "true" : "false",
    (unsigned)c.ads.notchHz, (unsigned)c.ads.pair,
    c.max.on ? "true" : "false", c.max.autoLed ? "true" : "false", c.max.sps, c.max.ledMa,
    (unsigned)c.max.pw, (unsigned)c.max.range, (unsigned)c.max.avg,
    c.strap.on ? "true" : "false", c.strap.name,
    c.muse.on ? "true" : "false", c.muse.ppg ? "true" : "false", c.muse.name, c.muse.preset,
    c.ptt.pathM, c.ptt.pepMs,
    c.qmc.on ? "true" : "false", (unsigned)c.qmc.mode, (unsigned)c.qmc.odr, (unsigned)c.qmc.rng);
}

}  // namespace mg
