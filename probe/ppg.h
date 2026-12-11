// ppg.h - photoplethysmography: turning two light levels into a pulse, a perfusion index and an
// oxygen saturation, and being clear about which of those three is a measurement.
//
// What the sensor reports is how much red and how much infrared light came back from the tissue.
// Each of those has a large steady part (DC: skin, bone, venous blood, the LED's own brightness)
// and a small pulsing part (AC: the arterial volume change with each heartbeat). The AC part is
// typically a FEW PERCENT of the DC part, which is why perfusion index is worth showing on its own
// - it is the honest measure of whether there is a signal at all.
//
// Oxygen saturation comes from the ratio of ratios:
//
//     R = (AC_red / DC_red) / (AC_ir / DC_ir)
//
// Normalising each colour by its own DC cancels skin tone, path length and LED brightness, which
// is the whole trick. Oxygenated and deoxygenated haemoglobin absorb red and infrared differently,
// so R moves with saturation - but the relation between R and SpO2 is EMPIRICAL. A real pulse
// oximeter's curve comes from controlled desaturation studies on volunteers against arterial blood
// gas samples, per sensor geometry. What this uses is the common linear approximation, and the
// page says so: it is a trend, not a reading, and it is not a medical device.
//
// Pure C++, no Arduino headers; test/host_test.cpp drives it with synthetic plethysmograms.
#pragma once
#include <math.h>
#include <stdint.h>

#include "filt.h"

namespace mg {

// One optical channel. The DC estimate is a slow one-pole average; the AC amplitude is the
// peak-to-peak of the band-passed signal over a sliding couple of seconds, measured as the span of
// two half-windows so it costs nothing per sample and still cannot be fooled by one spike the way
// a decaying peak detector can.
struct PpgChannel {
  float fs = 0.f;
  float kDc = 0.f;
  float dcVal = 0.f;
  bool primed = false;
  BandPass band;
  BandState bandSt;
  float acVal = 0.f;

  int half = 0, pos = 0;                 // half-window length in samples, and where we are in it
  float curHi = -1e30f, curLo = 1e30f;   // the half being filled
  float prevHi = -1e30f, prevLo = 1e30f; // the one before it
  bool haveSpan = false;

  // dcHz well under the heart rate so the pulse does not leak into the baseline; the AC band is
  // the plausible range of a pulse - 0.5 to 5 Hz is 30 to 300 bpm.
  void configure(float sampleHz, float dcHz = 0.2f, float acLoHz = 0.5f, float acHiHz = 5.f,
                 float winSec = 2.f) {
    fs = sampleHz;
    kDc = emaAlpha(dcHz, sampleHz);
    band = bandCoeffs(acLoHz, acHiHz, sampleHz);
    bandSt = BandState{};
    half = (int)(0.5f * winSec * sampleHz + 0.5f);
    if (half < 1) half = 1;
    reset();
  }

  void reset() {
    dcVal = 0.f;
    primed = false;
    acVal = 0.f;
    bandSt = BandState{};
    pos = 0;
    curHi = prevHi = -1e30f;
    curLo = prevLo = 1e30f;
    haveSpan = false;
  }

  void push(float x) {
    if (!primed) {                       // start the baseline at the first sample, not at zero,
      dcVal = x;                         // or the first two seconds are a settling ramp
      primed = true;
      bandPrime(band, bandSt, x);
    }
    dcVal = emaStep(dcVal, x, kDc);
    acVal = bandStep(band, bandSt, x);
    if (acVal > curHi) curHi = acVal;
    if (acVal < curLo) curLo = acVal;
    if (++pos >= half) {
      prevHi = curHi;
      prevLo = curLo;
      curHi = -1e30f;
      curLo = 1e30f;
      pos = 0;
      haveSpan = true;
    }
  }

  float dc() const { return dcVal; }
  float ac() const { return acVal; }
  // Peak-to-peak over the last one-to-two windows.
  float acPp() const {
    if (!haveSpan) return 0.f;
    const float hi = curHi > prevHi ? curHi : prevHi;
    const float lo = curLo < prevLo ? curLo : prevLo;
    return hi > lo ? hi - lo : 0.f;
  }
  // AC as a fraction of DC: the quantity the ratio of ratios is built from.
  float acOverDc() const { return dcVal > 1.f ? acPp() / dcVal : 0.f; }
};

// Perfusion index, percent: the pulsing fraction of the infrared channel. Under about 0.2% there
// is not enough pulse to compute anything from, and a confident-looking saturation at that point
// is arithmetic on noise.
inline float ppgPerfusionPct(const PpgChannel& ir) { return 100.f * ir.acOverDc(); }

// The ratio of ratios. Returns 0 when either channel has no usable pulse, rather than a number.
inline float ppgRatioOfRatios(const PpgChannel& red, const PpgChannel& ir) {
  const float a = red.acOverDc(), b = ir.acOverDc();
  return (a > 0.f && b > 1e-6f) ? a / b : 0.f;
}

// The empirical curve. This is the linear approximation used throughout the hobby and reference
// literature for this sensor family; it is NOT a calibration, and no uncalibrated optical sensor
// can be one. Clamped to a believable span so a bad R cannot print 140%.
inline float ppgSpo2FromR(float r) {
  if (!(r > 0.f)) return 0.f;
  const float s = 110.f - 25.f * r;
  return s > 100.f ? 100.f : (s < 50.f ? 50.f : s);
}

// Is there a finger on it? The infrared DC level says so far more reliably than the pulse does:
// with nothing in front of the sensor the photodiode sees only the ambient-cancelled floor.
inline bool ppgFingerPresent(float irDc, float threshold = 30000.f) { return irDc > threshold; }

// Everything that has to be true before a saturation number means anything. Returning WHY it is
// not valid matters more than returning a number: "no finger" and "too little pulse" are different
// problems with different fixes.
enum PpgWhy : uint8_t { PPG_OK = 0, PPG_NO_FINGER = 1, PPG_WEAK = 2, PPG_NO_BEAT = 3, PPG_SAT = 4 };

inline uint8_t ppgValidity(float irDc, float perfusionPct, bool beatOk, bool railed) {
  if (railed) return PPG_SAT;
  if (!ppgFingerPresent(irDc)) return PPG_NO_FINGER;
  if (perfusionPct < 0.2f) return PPG_WEAK;
  if (!beatOk) return PPG_NO_BEAT;
  return PPG_OK;
}

inline const char* ppgWhy(uint8_t why) {
  switch (why) {
    case PPG_NO_FINGER: return "no finger";
    case PPG_WEAK: return "too little pulse";
    case PPG_NO_BEAT: return "beats inconsistent";
    case PPG_SAT: return "sensor saturated";
    default: return "ok";
  }
}

}  // namespace mg
