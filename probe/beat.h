// beat.h - finding beats in a biosignal, and the interval statistics that come out of them.
//
// Shared on purpose: an ECG from the ADS1220, a PPG from the MAX30102 and an RR stream from a chest
// strap all end up as the same thing - a list of intervals between beats - and every heart-rate
// variability number is a statistic over that list. Writing it once means the HRV the page shows
// does not depend on which instrument produced the beats.
//
// Detection is Pan-Tompkins in its essentials, which has survived since 1985 because each step
// answers a specific failure:
//   differentiate   a QRS is steep; a T wave and a baseline wander are not, so the slope is what
//                   separates them
//   square          makes every slope positive and emphasises the big ones over the small ones
//   integrate       over about a QRS width, so one complex becomes one bump rather than several
//   adaptive thresh the amplitude of a recording is not knowable in advance and drifts with contact
//                   impedance, so the threshold tracks the signal and the noise separately
//   refractory      no two beats 200 ms apart - that is physiology, and it rejects the T wave that
//                   survives everything above
//
// Pure C++, no Arduino headers; test/host_test.cpp drives it with synthetic beats and with a real
// recording.
#pragma once
#include <math.h>
#include <stdint.h>

namespace mg {

static const int BEAT_RR_MAX = 64;        // intervals kept for the HRV statistics

struct BeatDetect {
  // configuration
  float fs = 0.f;
  float refractorySec = 0.2f;             // 300 bpm ceiling; physiology, not a tuning knob
  float minBpm = 25.f, maxBpm = 220.f;

  // pipeline state
  float prev = 0.f;                       // last input, for the derivative
  float win[64] = {0};                    // moving-window integrator
  int winN = 0, winPos = 0;
  float winSum = 0.f;

  // adaptive thresholds, in integrator units
  float sigLevel = 0.f, noiseLevel = 0.f;
  float yMean = 0.f, kMean = 0.f;        // long average of the integrator, for the concentration test
  bool primed = false;

  uint32_t n = 0;                         // samples seen
  uint32_t lastBeat = 0;                  // sample index of the last accepted beat
  bool haveBeat = false;

  // interval ring, milliseconds
  float rrMs[BEAT_RR_MAX] = {0};
  int rrN = 0, rrW = 0;
  float bpmSmooth = 0.f;

  void configure(float sampleHz) {
    fs = sampleHz;
    // About 120 ms of integration: wide enough that one QRS makes one bump, narrow enough that two
    // beats at 220 bpm (273 ms apart) do not merge into one.
    winN = (int)(0.12f * fs + 0.5f);
    if (winN < 1) winN = 1;
    if (winN > 64) winN = 64;
    // About 3 s: long enough to span several beats at any plausible rate, so one beat cannot drag
    // the average up to its own level.
    kMean = fs > 0.f ? 1.f / (3.f * fs) : 1.f;
    if (kMean > 1.f) kMean = 1.f;
    reset();
  }

  void reset() {
    prev = 0.f;
    for (int i = 0; i < 64; i++) win[i] = 0.f;
    winPos = 0;
    winSum = 0.f;
    sigLevel = noiseLevel = 0.f;
    yMean = 0.f;
    primed = false;
    n = 0;
    lastBeat = 0;
    haveBeat = false;
    rrN = rrW = 0;
    bpmSmooth = 0.f;
  }

  // Feed one band-passed sample. Returns true on the sample where a beat is accepted.
  bool push(float x) {
    n++;
    const float d = x - prev;
    prev = x;
    const float e = d * d;
    winSum -= win[winPos];
    win[winPos] = e;
    winSum += e;
    if (++winPos >= winN) winPos = 0;
    const float y = winSum / (float)winN;
    yMean += (y - yMean) * kMean;

    // First second is for learning the scale, not for detecting: a threshold set from a single
    // sample would fire on the first thing it saw.
    if (!primed) {
      sigLevel = y > sigLevel ? y : sigLevel;
      noiseLevel += (y - noiseLevel) * 0.01f;
      if (n >= (uint32_t)fs) primed = true;
      return false;
    }

    const float thr = noiseLevel + 0.35f * (sigLevel - noiseLevel);
    const uint32_t gap = n - lastBeat;
    const bool past = !haveBeat || gap > (uint32_t)(refractorySec * fs);
    // An adaptive threshold on its own will happily lock on to anything periodic, because it
    // rescales until whatever is there crosses it - a slow sine with no beat in it produces a
    // perfectly steady "heart rate". What separates a beat from a wave is not amplitude but
    // CONCENTRATION: a QRS puts its energy into 30 ms of an 800 ms cycle, so the peak towers over
    // the cycle's own average, while a sine's peak is barely twice its average. yMean is that
    // average over a few seconds, and the peak has to clear it by a wide margin.
    const bool concentrated = y > yMean * 4.f;

    if (y > thr && concentrated && past) {
      if (haveBeat) {
        const float ms = 1000.f * (float)gap / fs;
        const float bpm = 60000.f / ms;
        if (bpm >= minBpm && bpm <= maxBpm) {
          rrMs[rrW] = ms;
          rrW = (rrW + 1) % BEAT_RR_MAX;
          if (rrN < BEAT_RR_MAX) rrN++;
          // A heart rate that steps by 40 bpm between two beats is an artefact far more often than
          // it is physiology, so the displayed rate is eased rather than jumped.
          bpmSmooth = bpmSmooth > 0.f ? bpmSmooth + (bpm - bpmSmooth) * 0.25f : bpm;
        }
      }
      lastBeat = n;
      haveBeat = true;
      sigLevel += (y - sigLevel) * 0.125f;      // this was signal: pull the signal estimate up
      return true;
    }
    if (y > thr * 0.5f) noiseLevel += (y - noiseLevel) * 0.125f;   // ... and this was not
    // Nothing for a long time means the threshold is too high for whatever is there now (an
    // electrode moved, the amplitude dropped). Decay toward the noise rather than going deaf.
    if (haveBeat && gap > (uint32_t)(2.0f * fs)) sigLevel += (noiseLevel - sigLevel) * 0.001f;
    return false;
  }

  float bpm() const { return bpmSmooth; }
  float lastRrMs() const { return rrN ? rrMs[(rrW + BEAT_RR_MAX - 1) % BEAT_RR_MAX] : 0.f; }
  int count() const { return rrN; }
  // Oldest first.
  float rrAt(int i) const {
    if (i < 0 || i >= rrN) return 0.f;
    const int start = (rrW - rrN + BEAT_RR_MAX) % BEAT_RR_MAX;
    return rrMs[(start + i) % BEAT_RR_MAX];
  }

  // ---- heart-rate variability -------------------------------------------------------------------
  // SDNN is the spread of the intervals themselves: overall variability, including the slow part
  // (breathing, posture, the sympathetic arm).
  float sdnnMs() const {
    if (rrN < 2) return 0.f;
    double sum = 0;
    for (int i = 0; i < rrN; i++) sum += rrAt(i);
    const double mean = sum / rrN;
    double sq = 0;
    for (int i = 0; i < rrN; i++) { const double d = rrAt(i) - mean; sq += d * d; }
    return (float)sqrt(sq / (rrN - 1));
  }
  // RMSSD is the spread of the DIFFERENCE between successive intervals, so the slow part cancels
  // and what is left is the beat-to-beat part - which is vagal, and is the number most HRV
  // readings actually mean.
  float rmssdMs() const {
    if (rrN < 3) return 0.f;
    double sq = 0;
    for (int i = 1; i < rrN; i++) { const double d = rrAt(i) - rrAt(i - 1); sq += d * d; }
    return (float)sqrt(sq / (rrN - 1));
  }
  // The fraction of successive intervals differing by more than 50 ms: the same idea as RMSSD
  // expressed as a count, and less sensitive to one bad interval.
  float pnn50() const {
    if (rrN < 3) return 0.f;
    int over = 0;
    for (int i = 1; i < rrN; i++) if (fabsf(rrAt(i) - rrAt(i - 1)) > 50.f) over++;
    return (float)over / (float)(rrN - 1);
  }
  // Is any of this trustworthy? Intervals that scatter as widely as they are long are not beats
  // that varied, they are beats that were MISSED - one skipped detection doubles an interval, and
  // the statistics explode rather than drift. Real sinus rhythm has a coefficient of variation
  // well under 0.15 even in a young athlete at rest. Anything past 0.25 means the rate on the
  // screen is arithmetic over the wrong intervals, and the page says so instead of showing HRV.
  float cv() const {
    const float m = meanRrMs();
    return m > 0.f ? sdnnMs() / m : 0.f;
  }
  bool confident() const { return rrN >= 5 && cv() < 0.25f; }

  float meanRrMs() const {
    if (!rrN) return 0.f;
    double sum = 0;
    for (int i = 0; i < rrN; i++) sum += rrAt(i);
    return (float)(sum / rrN);
  }
};

}  // namespace mg
