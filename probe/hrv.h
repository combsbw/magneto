// hrv.h - heart-rate variability from a series of beat-to-beat intervals.
//
// Everything here takes a plain array of RR intervals in milliseconds, whatever produced them: a
// chest strap's own ECG detection, this board's ECG front end, or the pulse oximeter. That is
// deliberate - HRV is a statistic over intervals, so the instrument should not change the answer,
// only the quality of the intervals going in.
//
// Three families, and they say different things:
//
//   TIME DOMAIN   SDNN is the spread of the intervals (everything, including the slow drifts);
//                 RMSSD and pNN50 are the spread of the DIFFERENCE between successive intervals,
//                 so the slow part cancels and what survives is beat-to-beat - which is vagal.
//
//   FREQUENCY     Splitting the variability by rate separates the mechanisms: respiratory sinus
//                 arrhythmia sits in HF (0.15-0.4 Hz, i.e. 9-24 breaths a minute), baroreflex and
//                 sympathetic activity in LF (0.04-0.15 Hz). The series is unevenly sampled by
//                 construction - the samples ARE the beats - so this uses Lomb-Scargle, which is
//                 defined for uneven sampling, rather than interpolating onto a grid and
//                 pretending. Absolute band power from a periodogram is scale-dependent, so what
//                 is reported is the ratio and the normalised units, which are not.
//
//   DFA           Detrended fluctuation analysis asks a different question: not how much the
//                 intervals vary, but whether the variation has long-range structure. alpha1 near
//                 0.5 is white noise (uncorrelated beats), near 1.0 is 1/f (healthy), near 1.5 is
//                 a random walk. It is the measure that moves when the others do not.
//
// Artefacts matter more here than anywhere else in this firmware: ONE missed or extra beat splits
// an interval in two or merges two into one, and RMSSD - which is built on successive differences
// - roughly doubles from a single bad beat. So the cleaner runs first and says how much it threw
// away, because a cleaned series with a tenth of its beats removed is not a measurement either.
//
// Pure C++, no Arduino headers; test/host_test.cpp checks every one of these against series whose
// answers are known analytically.
#pragma once
#include <math.h>
#include <stdint.h>

namespace mg {

static const int HRV_RR_MAX = 512;       // about eight minutes at 60 bpm

// ---- the series ---------------------------------------------------------------------------------
struct RrSeries {
  float ms[HRV_RR_MAX];
  int n = 0, w = 0;

  void reset() { n = 0; w = 0; }
  void push(float interval) {
    if (!(interval > 0.f)) return;
    ms[w] = interval;
    w = (w + 1) % HRV_RR_MAX;
    if (n < HRV_RR_MAX) n++;
  }
  // Oldest first.
  float at(int i) const {
    if (i < 0 || i >= n) return 0.f;
    return ms[((w - n + i) % HRV_RR_MAX + HRV_RR_MAX) % HRV_RR_MAX];
  }
  // Copy out, newest `want` intervals, oldest first. Returns how many were written.
  int copy(float* out, int want) const {
    const int take = want < n ? want : n;
    for (int i = 0; i < take; i++) out[i] = at(n - take + i);
    return take;
  }
};

// ---- artefact rejection ---------------------------------------------------------------------------
// An interval more than tolPct away from the running median of its neighbours is not a heartbeat
// that happened, it is a beat that was missed (the interval doubles) or an extra one that was not
// (it halves). Dropping it is better than smoothing it: an interpolated interval is a number
// nobody measured, and RMSSD would treat it as real.
//
// Returns the count kept and, through dropped, how many went - a series that lost a tenth of its
// beats is not a measurement, however clean what is left looks.
inline int hrvClean(const float* in, int n, float* out, int* dropped, float tolPct = 20.f) {
  int kept = 0, lost = 0;
  for (int i = 0; i < n; i++) {
    // median of up to five around i, excluding i itself
    float win[4];
    int wn = 0;
    for (int d = -2; d <= 2 && wn < 4; d++) {
      if (d == 0) continue;
      const int j = i + d;
      if (j >= 0 && j < n) win[wn++] = in[j];
    }
    if (wn < 2) { out[kept++] = in[i]; continue; }
    for (int a = 0; a < wn; a++)
      for (int b = a + 1; b < wn; b++)
        if (win[b] < win[a]) { const float t = win[a]; win[a] = win[b]; win[b] = t; }
    const float med = (wn & 1) ? win[wn / 2] : 0.5f * (win[wn / 2 - 1] + win[wn / 2]);
    if (med <= 0.f) { out[kept++] = in[i]; continue; }
    if (fabsf(in[i] - med) / med * 100.f > tolPct) { lost++; continue; }
    out[kept++] = in[i];
  }
  if (dropped) *dropped = lost;
  return kept;
}

// ---- time domain ----------------------------------------------------------------------------------
inline float hrvMean(const float* rr, int n) {
  if (n < 1) return 0.f;
  double s = 0;
  for (int i = 0; i < n; i++) s += rr[i];
  return (float)(s / n);
}
inline float hrvSdnn(const float* rr, int n) {
  if (n < 2) return 0.f;
  const double m = hrvMean(rr, n);
  double sq = 0;
  for (int i = 0; i < n; i++) { const double d = rr[i] - m; sq += d * d; }
  return (float)sqrt(sq / (n - 1));
}
inline float hrvRmssd(const float* rr, int n) {
  if (n < 3) return 0.f;
  double sq = 0;
  for (int i = 1; i < n; i++) { const double d = rr[i] - rr[i - 1]; sq += d * d; }
  return (float)sqrt(sq / (n - 1));
}
inline float hrvPnn50(const float* rr, int n) {
  if (n < 3) return 0.f;
  int over = 0;
  for (int i = 1; i < n; i++) if (fabsf(rr[i] - rr[i - 1]) > 50.f) over++;
  return (float)over / (float)(n - 1);
}
inline float hrvBpm(const float* rr, int n) {
  const float m = hrvMean(rr, n);
  return m > 0.f ? 60000.f / m : 0.f;
}

// ---- detrended fluctuation analysis -----------------------------------------------------------------
// 1. integrate the mean-removed series
// 2. for each box size, fit and subtract a straight line inside each box
// 3. F(n) is the RMS of what is left
// 4. alpha is the slope of log F against log n
//
// alpha1 uses boxes of 4 to 16 beats (the short-term exponent, the one clinical work reports);
// alpha2 uses 16 to 64. Needs at least four boxes at the largest size to mean anything, so a short
// series returns 0 rather than a number computed from two points.
inline float hrvDfa(const float* rr, int n, int nMin = 4, int nMax = 16) {
  if (n < nMax * 4) return 0.f;
  // integrate
  static float y[HRV_RR_MAX];
  if (n > HRV_RR_MAX) n = HRV_RR_MAX;
  const double mean = hrvMean(rr, n);
  double acc = 0;
  for (int i = 0; i < n; i++) { acc += rr[i] - mean; y[i] = (float)acc; }

  // least squares over the log-log points
  double sx = 0, sy = 0, sxx = 0, sxy = 0;
  int pts = 0;
  for (int box = nMin; box <= nMax; box++) {
    const int boxes = n / box;
    if (boxes < 4) continue;
    double sumSq = 0;
    for (int b = 0; b < boxes; b++) {
      const float* seg = y + b * box;
      // fit a line against the index inside the box
      double a = 0, bsum = 0, ab = 0, aa = 0;
      for (int k = 0; k < box; k++) { a += k; bsum += seg[k]; ab += (double)k * seg[k]; aa += (double)k * k; }
      const double den = box * aa - a * a;
      const double slope = den != 0 ? (box * ab - a * bsum) / den : 0;
      const double icept = (bsum - slope * a) / box;
      for (int k = 0; k < box; k++) {
        const double d = seg[k] - (icept + slope * k);
        sumSq += d * d;
      }
    }
    const double f = sqrt(sumSq / (double)(boxes * box));
    if (!(f > 0)) continue;
    const double lx = log((double)box), ly = log(f);
    sx += lx; sy += ly; sxx += lx * lx; sxy += lx * ly;
    pts++;
  }
  if (pts < 3) return 0.f;
  const double den = pts * sxx - sx * sx;
  return den != 0 ? (float)((pts * sxy - sx * sy) / den) : 0.f;
}

// ---- frequency domain, Lomb-Scargle -------------------------------------------------------------
// The series is unevenly sampled by construction: the samples ARE the beats, so their times are
// the cumulative intervals. Lomb-Scargle is least-squares fitting of a sinusoid at each frequency,
// which is defined for that; resampling onto a uniform grid first would be inventing data at the
// exact places where the measurement is the timing.
struct HrvSpectrum {
  bool ok;
  float vlf, lf, hf, total;   // band powers, ms^2 (relative: a periodogram's scale is not absolute)
  float lfhf;                 // LF / HF - scale free, and the number usually meant
  float lfNu, hfNu;           // normalised units: each band over (LF + HF)
  float peakLfHz, peakHfHz;
};

inline float hrvLombPower(const float* t, const float* x, int n, float meanX, float omega) {
  // tau makes the sine and cosine components orthogonal at this frequency - the step that makes
  // Lomb-Scargle a least-squares fit rather than a naive correlation.
  double ss = 0, cs = 0;
  for (int i = 0; i < n; i++) {
    ss += sin(2.0 * omega * t[i]);
    cs += cos(2.0 * omega * t[i]);
  }
  const double tau = 0.5 * atan2(ss, cs) / omega;
  double sumXC = 0, sumXS = 0, sumCC = 0, sumSS = 0;
  for (int i = 0; i < n; i++) {
    const double w = omega * (t[i] - tau);
    const double c = cos(w), s = sin(w);
    const double dx = x[i] - meanX;
    sumXC += dx * c;
    sumXS += dx * s;
    sumCC += c * c;
    sumSS += s * s;
  }
  double p = 0;
  if (sumCC > 1e-12) p += sumXC * sumXC / sumCC;
  if (sumSS > 1e-12) p += sumXS * sumXS / sumSS;
  return (float)(0.5 * p);
}

inline HrvSpectrum hrvSpectrum(const float* rr, int n) {
  HrvSpectrum o = {};
  // Two minutes is the usual floor for LF to mean anything; its slowest component is a 25 s cycle.
  if (n < 32) return o;
  static float t[HRV_RR_MAX];
  if (n > HRV_RR_MAX) n = HRV_RR_MAX;
  double acc = 0;
  for (int i = 0; i < n; i++) { acc += rr[i] / 1000.0; t[i] = (float)acc; }   // seconds
  const float span = t[n - 1];
  if (!(span > 20.f)) return o;
  const float meanX = hrvMean(rr, n);

  // A frequency grid fine enough to resolve the bands: 1/span is the natural resolution, and
  // oversampling by four is the usual Lomb-Scargle practice.
  const float df = 1.f / (span * 4.f);
  float vlf = 0, lf = 0, hf = 0;
  float bestLf = 0, bestHf = 0, bestLfP = 0, bestHfP = 0;
  for (float f = 0.003f; f <= 0.40f; f += df) {
    const float p = hrvLombPower(t, rr, n, meanX, 6.2831853f * f);
    if (f < 0.04f) vlf += p * df;
    else if (f < 0.15f) {
      lf += p * df;
      if (p > bestLfP) { bestLfP = p; bestLf = f; }
    } else {
      hf += p * df;
      if (p > bestHfP) { bestHfP = p; bestHf = f; }
    }
  }
  // Scale so the numbers come out in ms^2: a Lomb periodogram's own normalisation is arbitrary,
  // and 2/n times the variance scaling is the convention that makes band powers comparable.
  const float k = 2.f / (float)n;
  o.vlf = vlf * k;
  o.lf = lf * k;
  o.hf = hf * k;
  o.total = o.vlf + o.lf + o.hf;
  o.lfhf = o.hf > 1e-9f ? o.lf / o.hf : 0.f;
  const float lfhfSum = o.lf + o.hf;
  o.lfNu = lfhfSum > 1e-9f ? o.lf / lfhfSum : 0.f;
  o.hfNu = lfhfSum > 1e-9f ? o.hf / lfhfSum : 0.f;
  o.peakLfHz = bestLf;
  o.peakHfHz = bestHf;
  o.ok = true;
  return o;
}

}  // namespace mg
