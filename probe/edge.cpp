#include "edge.h"

#include <math.h>

static const float kArmFrac = 0.55f;    // of the running peak: above this a pulse has begun
static const float kDropFrac = 0.25f;   // and below this it has ended - the hysteresis gap
static const float kPeakDecay = 0.9995f;

static float ePeak = 0;
static bool eHigh = false;
static int64_t eRise = 0, eFall = 0, ePrevRise = 0;
static uint32_t eOn = 0, ePer = 0, eCycles = 0;
static int64_t eLastRise = 0;
static bool eEver = false;

void edgeReset() {
  ePeak = 0; eHigh = false; eRise = eFall = ePrevRise = 0;
  eOn = ePer = eCycles = 0; eLastRise = 0; eEver = false;
}

void edgeFeed(float b, int64_t tUs) {
  const float a = fabsf(b);
  if (a > ePeak) ePeak = a;
  else ePeak *= kPeakDecay;                 // follow a shrinking signal without chasing noise
  if (ePeak < 1e-3f) return;                // nothing worth calling a pulse

  const float arm = ePeak * kArmFrac, drop = ePeak * kDropFrac;
  if (!eHigh && a >= arm) {
    eHigh = true;
    ePrevRise = eRise;
    eRise = tUs;
    eCycles++;
    eLastRise = tUs;
    if (ePrevRise) {
      const int64_t p = eRise - ePrevRise;
      if (p > 0 && p < 20000000LL) {
        // light smoothing: one noisy period must not move the fold window far
        ePer = ePer ? (uint32_t)((ePer * 3 + (uint32_t)p) / 4) : (uint32_t)p;
        eEver = true;
      }
    }
  } else if (eHigh && a <= drop) {
    eHigh = false;
    eFall = tUs;
    const int64_t on = eFall - eRise;
    if (on > 0 && on < 20000000LL) eOn = eOn ? (uint32_t)((eOn * 3 + (uint32_t)on) / 4) : (uint32_t)on;
  }
}

void edgeIdle(int64_t nowUs) {
  if (!eEver) return;
  // three periods of silence (or a second, whichever is longer) means it has stopped
  const int64_t limit = ePer ? (int64_t)ePer * 3 : 1000000LL;
  if (nowUs - eLastRise > (limit > 1000000LL ? limit : 1000000LL)) {
    eEver = false;
    ePer = 0;
    eOn = 0;
    eHigh = false;
  }
}

bool coilEdge(CoilEdge* e) {
  if (!e || !eEver || !ePer) return false;
  e->riseUs = eRise;
  e->onUs = eOn;
  e->perUs = ePer;
  e->sinceUs = 0;
  e->cycles = eCycles;
  return true;
}

bool coilRunning() { return eEver && ePer > 0; }
