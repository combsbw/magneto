// eeg.h - EEG band powers, and whether the channel they came from was worth analysing.
//
// An EEG rhythm is named by its rate, and the names are the measurement: delta is 1-4 Hz, theta
// 4-8, alpha 8-13, beta 13-30, gamma 30-44. So the analysis is a spectrum and then a sum over
// bands - with three practical details that decide whether the numbers mean anything:
//
//   A WINDOW IS REQUIRED.    A rectangular window smears a strong low-frequency component across
//                            every band above it, and at these amplitudes the low-frequency
//                            component is always strong. Hann costs a known 1.5x in power, which
//                            is corrected for rather than ignored.
//
//   RELATIVE BEATS ABSOLUTE. Absolute microvolts depend on electrode contact, hair, skin
//                            impedance and how hard the band is pressed on. Band power as a
//                            FRACTION of the total is far more stable, and is what the ratios
//                            people actually use (alpha/theta, beta/alpha) are built from.
//
//   QUALITY FIRST.           A railed or flat channel produces a perfectly computable spectrum.
//                            The only defence is to decide whether the channel was good before
//                            reporting anything from it.
//
// Pure C++, no Arduino headers; test/host_test.cpp drives it with synthetic rhythms.
#pragma once
#include <math.h>
#include <stdint.h>

#include "fft.h"

namespace mg {

enum EegBand : uint8_t { EEG_DELTA = 0, EEG_THETA, EEG_ALPHA, EEG_BETA, EEG_GAMMA, EEG_BANDS };

inline const char* eegBandName(int b) {
  switch (b) {
    case EEG_DELTA: return "delta";
    case EEG_THETA: return "theta";
    case EEG_ALPHA: return "alpha";
    case EEG_BETA: return "beta";
    default: return "gamma";
  }
}
inline void eegBandRange(int b, float* lo, float* hi) {
  static const float r[EEG_BANDS][2] = {{1.f, 4.f}, {4.f, 8.f}, {8.f, 13.f}, {13.f, 30.f}, {30.f, 44.f}};
  const int i = b < 0 ? 0 : (b >= EEG_BANDS ? EEG_BANDS - 1 : b);
  if (lo) *lo = r[i][0];
  if (hi) *hi = r[i][1];
}

struct EegBands {
  bool ok;
  float uv2[EEG_BANDS];      // band power, microvolts squared
  float rel[EEG_BANDS];      // ... as a fraction of 1-44 Hz total
  float totalUv2;
  float rmsUv;               // broadband, over the window
  float peakHz, peakUv2;     // the strongest bin in 1-44 Hz
  float alphaTheta;          // two ratios that are reported often enough to be worth naming
  float betaAlpha;
};

// A band ratio with a denominator that may be essentially zero. See the note at its use.
static const float EEG_RATIO_MAX = 999.f;
inline float eegRatio(float num, float den, float total) {
  if (!(total > 0.f)) return 0.f;
  const float floorDen = total * 1e-6f;
  const float d = den > floorDen ? den : floorDen;
  const float r = num / d;
  return r > EEG_RATIO_MAX ? EEG_RATIO_MAX : r;
}

// n must be a power of two. The caller owns the scratch buffers, because this runs per channel on
// a board where a 512-point pair of float arrays is not free.
inline EegBands eegAnalyse(const float* x, int n, float fs, float* re, float* im) {
  EegBands o = {};
  if (n < 64 || !(fs > 0.f)) return o;

  double sq = 0;
  for (int i = 0; i < n; i++) { re[i] = x[i]; im[i] = 0.f; sq += (double)x[i] * x[i]; }
  o.rmsUv = (float)sqrt(sq / n);
  fftRemoveDc(re, n);                     // a DC offset would land entirely in delta
  fftHann(re, n);
  fftRun(re, im, n);

  const float df = fs / (float)n;
  // Hann halves the amplitude of a tone and costs 3/8 of the power of the window itself; the
  // standard correction for power spectral estimates is 1 / 0.375. Applying it means the numbers
  // below are comparable with a rectangular-window calculation instead of being 2.7x low.
  const float winCorr = 1.f / 0.375f;
  const float scale = 2.f / ((float)n * (float)n) * winCorr;

  float best = 0.f;
  for (int k = 1; k < n / 2; k++) {
    const float f = (float)k * df;
    if (f < 1.f || f > 44.f) continue;
    const float p = (re[k] * re[k] + im[k] * im[k]) * scale;
    if (p > best) { best = p; o.peakHz = f; o.peakUv2 = p; }
    o.totalUv2 += p;
    for (int b = 0; b < EEG_BANDS; b++) {
      float lo = 0, hi = 0;
      eegBandRange(b, &lo, &hi);
      if (f >= lo && f < hi) { o.uv2[b] += p; break; }
    }
  }
  if (o.totalUv2 > 0.f)
    for (int b = 0; b < EEG_BANDS; b++) o.rel[b] = o.uv2[b] / o.totalUv2;
  // Band ratios. The denominator is floored at a millionth of the total rather than at a fixed
  // epsilon, because an absolute floor conflates two opposite situations: a band with no power in
  // it makes the ratio ENORMOUS, not zero, and returning zero would read as "there is no alpha"
  // when the truth is "there is no theta". Capped so a divide by almost-nothing cannot print a
  // number with ten digits; 0 still means "no spectrum at all", which is the one honest zero.
  o.alphaTheta = eegRatio(o.uv2[EEG_ALPHA], o.uv2[EEG_THETA], o.totalUv2);
  o.betaAlpha = eegRatio(o.uv2[EEG_BETA], o.uv2[EEG_ALPHA], o.totalUv2);
  o.ok = true;
  return o;
}

// ---- channel quality --------------------------------------------------------------------------
// A bad electrode produces a perfectly computable spectrum, so this has to be decided first and
// separately. Three failure modes, three different fixes, and the page says which.
enum EegQuality : uint8_t { EEG_GOOD = 0, EEG_RAILED = 1, EEG_FLAT = 2, EEG_NOISY = 3 };

inline const char* eegQualityName(uint8_t q) {
  switch (q) {
    case EEG_RAILED: return "railed";
    case EEG_FLAT: return "flat";
    case EEG_NOISY: return "noisy";
    default: return "good";
  }
}

// railedFrac is the fraction of samples at either end stop; rmsUv the broadband amplitude.
// Scalp EEG is tens of microvolts. Single digits means the electrode is not making contact at
// all; hundreds means it is making contact with a muscle, or with nothing and picking up mains.
inline uint8_t eegQuality(float railedFrac, float rmsUv) {
  if (railedFrac > 0.02f) return EEG_RAILED;
  if (rmsUv < 1.5f) return EEG_FLAT;
  if (rmsUv > 250.f) return EEG_NOISY;
  return EEG_GOOD;
}

}  // namespace mg
