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

struct ProbeCfg {
  ProbePins pins;
  PickupUi pk;
  QmcUi qmc;

  void setDefaults() {
    pins = ProbePins{1, 2, 3, 4, -1, -1, 5, 6};
    pk = PickupUi{50.f, 100.f, 1.f, 1.f, 0.5f, 0.f, 0.05f};
    qmc = QmcUi{true, 3, 3, 2};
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
  return 8;
}

inline bool pcfgPinsValid(const ProbePins& p) {
  int8_t v[8];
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
  bool sawPickup, sawExc;    // absent in the document means "this board has not got one"
};

inline float pClampF(double v, float lo, float hi) {
  float f = (float)v;
  if (!(f == f)) return lo;                 // NaN
  return f < lo ? lo : (f > hi ? hi : f);
}

inline void pcfgLeaf(void* ctx, const char* path, char type, double num, const char* str) {
  (void)str;
  PCfgCtx* x = (PCfgCtx*)ctx;
  ProbeCfg& c = *x->c;
  if (type == 's') return;
  const int i = (int)num;

  if (!strncmp(path, "pins.", 5)) {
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
    return;
  }
  if (!strncmp(path, "pickup.", 7)) {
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
  if (!strncmp(path, "qmc.", 4)) {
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
  if (!jsonWalk(s, n, pcfgLeaf, &x)) return false;
  // A document written before these roles existed describes a board without them; inheriting a
  // default would hand it a pin it never had, quite possibly one already spoken for.
  if (!x.sawPickup) out.pins.pickup = -1;
  if (!x.sawExc) out.pins.exc = -1;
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
    "\"sda\":%d,\"scl\":%d},"
    "\"pickup\":{\"turns\":%.1f,\"area\":%.2f,\"gain\":%.4f,\"corner\":%.3f,\"bias\":%.3f,"
    "\"exc\":%.1f,\"tau\":%.4f},"
    "\"qmc\":{\"on\":%s,\"mode\":%u,\"odr\":%u,\"rng\":%u}}",
    c.pins.hallC, c.pins.hallP, c.pins.thC, c.pins.thF, c.pins.pickup, c.pins.exc,
    c.pins.sda, c.pins.scl,
    c.pk.turns, c.pk.areaMm2, c.pk.gain, c.pk.cornerHz, c.pk.biasHz, c.pk.exciteHz, c.pk.tauSec,
    c.qmc.on ? "true" : "false", (unsigned)c.qmc.mode, (unsigned)c.qmc.odr, (unsigned)c.qmc.rng);
}

}  // namespace mg
