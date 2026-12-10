// batt.h - battery gauge for a single-cell lithium pack read through a resistive divider.
//
// Three jobs, none of which a bare voltage reading does on its own:
//
//   1. Turn the divider's pin voltage back into pack voltage, correcting for the fact that a high
//      impedance divider reads low on an ESP32-S3 ADC.
//   2. Turn pack voltage into state of charge. A lithium cell's resting curve is flat across the
//      middle of its range - 3.7 V is anywhere from 40 % to 60 % - so a linear map between 3.0 and
//      4.2 V is badly wrong exactly where people look at it most. This uses a piecewise curve, and
//      subtracts the IR drop of whatever the device is currently drawing first, because a cell
//      under load reads lower than the same cell at rest and would otherwise show a false collapse
//      the moment the coil starts pulsing.
//   3. Project how long is left. Not from the nameplate capacity - from the state of charge this
//      pack has actually been losing, least-squares fitted over a window, which automatically
//      accounts for the duty the user is really running. Capacity only converts that slope into a
//      current figure for display.
//
// Pure C++ with no Arduino headers, so test/host_test.cpp covers it.
#pragma once
#include <math.h>
#include <stdint.h>

namespace mg {

// ---- pack voltage ---------------------------------------------------------------------------
// The divider's own ratio, plus a correction for the ADC's input impedance. The S3 samples onto a
// capacitor through roughly 100 k of equivalent load; with a 100k/100k divider (50 k source) that
// pulls the reading down by a few percent, which is more error than the 1 % resistors contribute.
// A capacitor at the midpoint removes it in hardware - adcLoadK = 0 switches the correction off.
inline float battPackV(float pinV, float rTopK, float rBotK, float adcLoadK) {
  if (!(rBotK > 0.f) || !(rTopK >= 0.f)) return 0.f;
  float v = pinV;
  if (adcLoadK > 0.f) {
    // the divider's Thevenin source resistance, loaded by the ADC
    const float rSrc = (rTopK * rBotK) / (rTopK + rBotK);
    v *= (rSrc + adcLoadK) / adcLoadK;
  }
  return v * (rTopK + rBotK) / rBotK;
}

// ---- resting curve --------------------------------------------------------------------------
// Open-circuit volts -> state of charge for a 3.7 V nominal LiCoO2/LiPo cell, 10 points from
// 4.20 V down to 3.00 V. Linear between points; the knees at the top and bottom are where the
// curve actually moves, and the long flat middle is why a straight line is not good enough.
struct BattPoint { float v, soc; };
static const BattPoint kLipoCurve[] = {
  {4.20f, 1.00f}, {4.10f, 0.92f}, {4.00f, 0.85f}, {3.90f, 0.75f}, {3.80f, 0.62f},
  {3.70f, 0.48f}, {3.60f, 0.32f}, {3.50f, 0.18f}, {3.30f, 0.07f}, {3.00f, 0.00f},
};
static const int kLipoN = (int)(sizeof kLipoCurve / sizeof kLipoCurve[0]);

inline float battSocFromOcv(float ocv) {
  if (ocv >= kLipoCurve[0].v) return 1.f;
  if (ocv <= kLipoCurve[kLipoN - 1].v) return 0.f;
  for (int i = 1; i < kLipoN; i++) {
    const BattPoint& a = kLipoCurve[i - 1];
    const BattPoint& b = kLipoCurve[i];
    if (ocv >= b.v) {
      const float t = (ocv - b.v) / (a.v - b.v);
      return b.soc + (a.soc - b.soc) * t;
    }
  }
  return 0.f;
}

// Pack volts under a known load -> state of charge. loadA is what the device is drawing right now
// and esrOhm the pack's internal resistance (plus wiring); their product is added back before the
// curve is consulted, so a pulse of coil current does not look like a flat battery.
inline float battSoc(float packV, float loadA, float esrOhm) {
  float ocv = packV + (loadA > 0.f && esrOhm > 0.f ? loadA * esrOhm : 0.f);
  return battSocFromOcv(ocv);
}

// ---- trend and projection -------------------------------------------------------------------
// A ring of (time, soc) samples with a least-squares slope. Reporting is deliberately withheld
// until the window holds a real measurement: a projection from thirty seconds of a flat curve is
// a number with no information in it, and showing one is worse than showing nothing.
static const int BATT_TREND_N = 64;

struct BattTrend {
  float soc[BATT_TREND_N];
  uint32_t ms[BATT_TREND_N];
  int n = 0, head = 0;
  uint32_t lastMs = 0;

  void reset() { n = 0; head = 0; lastMs = 0; }

  // Call at a steady cadence; spacing is taken from the timestamps, so a missed call is harmless.
  void push(uint32_t nowMs, float s) {
    if (n && (uint32_t)(nowMs - lastMs) < 1000) return;      // at most one sample a second
    lastMs = nowMs;
    soc[head] = s;
    ms[head] = nowMs;
    head = (head + 1) % BATT_TREND_N;
    if (n < BATT_TREND_N) n++;
  }

  int count() const { return n; }
  uint32_t spanMs() const {
    if (n < 2) return 0;
    const int oldest = (head - n + BATT_TREND_N) % BATT_TREND_N;
    const int newest = (head - 1 + BATT_TREND_N) % BATT_TREND_N;
    return ms[newest] - ms[oldest];
  }

  // Fractional state of charge lost per second (positive = discharging). 0 when not yet known.
  float slopePerSec() const {
    if (n < 8) return 0.f;
    double sx = 0, sy = 0, sxx = 0, sxy = 0;
    const int oldest = (head - n + BATT_TREND_N) % BATT_TREND_N;
    const uint32_t t0 = ms[oldest];
    for (int i = 0; i < n; i++) {
      const int k = (oldest + i) % BATT_TREND_N;
      const double x = (double)(uint32_t)(ms[k] - t0) / 1000.0;
      const double y = soc[k];
      sx += x; sy += y; sxx += x * x; sxy += x * y;
    }
    const double den = n * sxx - sx * sx;
    if (!(fabs(den) > 1e-9)) return 0.f;
    return (float)(-((n * sxy - sx * sy) / den));            // negate: falling soc = positive drain
  }

  // Seconds until the pack reaches `floorSoc`, or -1 while that cannot honestly be said yet:
  // too few samples, too short a window, or a pack that is charging or simply not moving.
  float secondsLeft(float nowSoc, float floorSoc, uint32_t minSpanMs) const {
    if (n < 8 || spanMs() < minSpanMs) return -1.f;
    const float k = slopePerSec();
    if (!(k > 1e-7f)) return -1.f;                           // flat or charging: no finish line
    const float left = nowSoc - floorSoc;
    if (left <= 0.f) return 0.f;
    return left / k;
  }
};

// Average current implied by a state-of-charge slope and the pack's rated capacity, in amps.
inline float battAmpsFromSlope(float slopePerSec, float mAh) {
  if (!(slopePerSec > 0.f) || !(mAh > 0.f)) return 0.f;
  return slopePerSec * (mAh / 1000.f) * 3600.f;
}

}  // namespace mg
