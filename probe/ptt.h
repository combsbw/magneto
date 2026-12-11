// ptt.h - pulse transit time, and the several ways it is not what it is usually called.
//
// The measurement is the delay between the heart ejecting blood and the pressure wave arriving
// somewhere peripheral. Divide a path length by it and you get pulse wave velocity, which stiffens
// with arterial stiffness and rises with blood pressure - which is why everyone wants it.
//
// Three things have to be said plainly, because the literature routinely conflates them:
//
//   1. R-WAVE TO PULSE IS NOT PTT. It is pulse ARRIVAL time, PAT, and
//
//          PAT = PEP + PTT
//
//      where PEP is the pre-ejection period - the time between the ECG's R wave and the aortic
//      valve actually opening. PEP is 50-120 ms, it is a large fraction of the total, and it moves
//      with contractility independently of anything vascular. A true PTT needs a proximal timing
//      reference that is mechanical, not electrical: two pulse sites, or an aortic marker. So what
//      this computes is PAT, and it is labelled PAT.
//
//   2. THE MARKER MATTERS. Measuring to the pulse PEAK includes the systolic rise time, which
//      varies with vascular tone all by itself. The standard marker is the FOOT of the upstroke,
//      and the standard way to find it is the maximum of the second derivative - the point of
//      sharpest change from flat to rising. That is what is used here.
//
//   3. ONLY ONE PAIR OF INSTRUMENTS ON THIS BOARD CAN DO IT. Both ends have to be timestamped
//      against the same clock, to a few milliseconds, because the whole quantity is 150-300 ms.
//      The local ECG front end and the local pulse oximeter qualify. A Bluetooth chest strap does
//      NOT: it reports interval LENGTHS, not arrival times, and its notifications cross a radio
//      link whose latency is tens of milliseconds and varies - larger than the differences being
//      looked for. The strap is the better instrument for HRV and the wrong one for this, and the
//      page says so rather than producing a number.
//
// Pure C++, no Arduino headers; test/host_test.cpp drives it with synthetic beats at a known delay.
#pragma once
#include <math.h>
#include <stdint.h>

namespace mg {

// ---- finding the foot of a pulse ------------------------------------------------------------------
// Fed band-passed photoplethysmogram samples with a timestamp. When told a beat has been detected
// (the systolic upstroke is steep, so the detector fires near the top of it), it looks BACK over
// the recent history for the maximum of the second derivative, which is the foot.
static const int PTT_FOOT_RING = 128;        // at 100 S/s that is 1.28 s, more than one beat

struct PulseFoot {
  float fs = 0.f;
  float x[PTT_FOOT_RING] = {0};
  double t[PTT_FOOT_RING] = {0};
  int w = 0, n = 0;
  int lookBack = 0;

  // lookBackSec is how far behind a detection the foot can be. A systolic upstroke is 100-200 ms,
  // so a third of a second is generous without reaching into the previous beat.
  void configure(float sampleHz, float lookBackSec = 0.33f) {
    fs = sampleHz;
    lookBack = (int)(lookBackSec * sampleHz + 0.5f);
    if (lookBack < 4) lookBack = 4;
    if (lookBack > PTT_FOOT_RING - 2) lookBack = PTT_FOOT_RING - 2;
    reset();
  }
  void reset() { w = 0; n = 0; }

  void push(float v, double tUs) {
    x[w] = v;
    t[w] = tUs;
    w = (w + 1) % PTT_FOOT_RING;
    if (n < PTT_FOOT_RING) n++;
  }

  float at(int back) const {                 // back = 0 is the newest sample
    if (back < 0 || back >= n) return 0.f;
    return x[(w - 1 - back + 2 * PTT_FOOT_RING) % PTT_FOOT_RING];
  }
  double timeAt(int back) const {
    if (back < 0 || back >= n) return 0.0;
    return t[(w - 1 - back + 2 * PTT_FOOT_RING) % PTT_FOOT_RING];
  }

  // Returns the timestamp of the foot, or 0 when there is not enough history yet. The second
  // derivative is a three-point difference; its maximum over the look-back window is the point
  // where the trace stops being flat and starts rising.
  double findFoot() const {
    if (n < lookBack + 3) return 0.0;
    double best = 0.0;
    float bestD2 = -1e30f;
    for (int b = 1; b < lookBack; b++) {
      const float d2 = at(b - 1) - 2.f * at(b) + at(b + 1);
      if (d2 > bestD2) { bestD2 = d2; best = timeAt(b); }
    }
    return best;
  }
};

// ---- pairing a beat with the pulse that followed it -------------------------------------------------
static const int PTT_MAX = 64;

struct PttTracker {
  float minMs = 100.f, maxMs = 400.f;        // physiology: shorter or longer is a mispairing
  double pendingR = 0.0;
  bool haveR = false;
  float ms[PTT_MAX] = {0};
  int n = 0, w = 0;
  uint32_t paired = 0, unpaired = 0;

  void configure(float lo, float hi) {
    minMs = lo;
    maxMs = hi;
    reset();
  }
  void reset() {
    pendingR = 0.0;
    haveR = false;
    n = w = 0;
    paired = unpaired = 0;
  }

  // An R wave. If one is already waiting unmatched, it never found its pulse - count it and move
  // on rather than pairing a beat with the pulse from the beat after it.
  void onBeat(double tUs) {
    if (haveR) unpaired++;
    pendingR = tUs;
    haveR = true;
  }

  // A pulse foot. Returns the interval in milliseconds when it paired, 0 otherwise.
  float onFoot(double tUs) {
    if (!haveR) return 0.f;
    const double dMs = (tUs - pendingR) / 1000.0;
    if (dMs < (double)minMs || dMs > (double)maxMs) {
      // Out of range: either the foot belongs to a beat we missed, or the detector fired on noise.
      // Either way it is not this beat's pulse, and the R wave stays waiting.
      return 0.f;
    }
    haveR = false;
    ms[w] = (float)dMs;
    w = (w + 1) % PTT_MAX;
    if (n < PTT_MAX) n++;
    paired++;
    return (float)dMs;
  }

  float at(int i) const {
    if (i < 0 || i >= n) return 0.f;
    return ms[((w - n + i) % PTT_MAX + PTT_MAX) % PTT_MAX];
  }
  float mean() const {
    if (!n) return 0.f;
    double s = 0;
    for (int i = 0; i < n; i++) s += at(i);
    return (float)(s / n);
  }
  float sd() const {
    if (n < 2) return 0.f;
    const double m = mean();
    double sq = 0;
    for (int i = 0; i < n; i++) { const double d = at(i) - m; sq += d * d; }
    return (float)sqrt(sq / (n - 1));
  }
  float last() const { return n ? at(n - 1) : 0.f; }

  // A run of intervals that scatter as widely as a tenth of their own length is mispairing, not
  // physiology: beat-to-beat PAT moves by a few milliseconds, not by tens.
  bool confident() const {
    const float m = mean();
    return n >= 5 && m > 0.f && (sd() / m) < 0.10f;
  }
};

// ---- velocity ---------------------------------------------------------------------------------------
// Path length over time. The length is the distance from the heart to the sensor along the
// arteries, which nobody can measure directly - the usual proxy is a surface measurement, and it
// is the dominant source of error in the absolute number. Which is why what is worth watching is
// how the velocity CHANGES, not what it equals.
inline float pttVelocity(float pathM, float ms) {
  return (pathM > 0.f && ms > 0.f) ? pathM / (ms / 1000.f) : 0.f;
}

// PAT minus an assumed pre-ejection period gives an estimate of the vascular part alone. The
// assumption is the whole problem - PEP is 50-120 ms and moves on its own - so this exists to be
// shown beside PAT with its assumption stated, never instead of it.
inline float pttFromPat(float patMs, float assumedPepMs) {
  const float v = patMs - assumedPepMs;
  return v > 0.f ? v : 0.f;
}

}  // namespace mg
