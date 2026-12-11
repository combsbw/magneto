#include "pttlink.h"

#include <Arduino.h>

#include "ptt.h"

static portMUX_TYPE sMux = portMUX_INITIALIZER_UNLOCKED;
static mg::PulseFoot sFoot;
static mg::PttTracker sTrack;
static bool sFootReady = false;
static float sPathM = 0.f, sPepMs = 90.f;
static bool sHaveEcg = false, sHavePpg = false;
static uint32_t sEcgAt = 0, sPpgAt = 0;
static uint32_t sSeq = 0;

void pttSetPath(float metres, float assumedPepMs) {
  portENTER_CRITICAL(&sMux);
  sPathM = metres;
  sPepMs = assumedPepMs;
  portEXIT_CRITICAL(&sMux);
}

void pttClear() {
  portENTER_CRITICAL(&sMux);
  sTrack.reset();
  sFoot.reset();
  portEXIT_CRITICAL(&sMux);
}

void pttOnEcgBeat(int64_t tUs) {
  portENTER_CRITICAL(&sMux);
  sHaveEcg = true;
  sEcgAt = millis();
  sTrack.onBeat((double)tUs);
  portEXIT_CRITICAL(&sMux);
}

void pttOnPpg(float bandpassed, int64_t tUs, bool beat) {
  portENTER_CRITICAL(&sMux);
  sHavePpg = true;
  sPpgAt = millis();
  if (!sFootReady) {
    // The sample rate is whatever the oximeter ended up running at, which the driver knows and
    // this does not - so it is learned from the first two timestamps rather than assumed.
    static int64_t prev = 0;
    if (prev && tUs > prev) {
      const float fs = 1e6f / (float)(tUs - prev);
      if (fs > 10.f && fs < 2000.f) {
        sFoot.configure(fs);
        sTrack.configure(100.f, 400.f);
        sFootReady = true;
      }
    }
    prev = tUs;
  }
  if (sFootReady) {
    sFoot.push(bandpassed, (double)tUs);
    if (beat) {
      const double foot = sFoot.findFoot();
      if (foot > 0.0) sTrack.onFoot(foot);
    }
  }
  portEXIT_CRITICAL(&sMux);
}

void pttCopy(PttSnap& out) {
  PttSnap s = {};
  portENTER_CRITICAL(&sMux);
  const uint32_t now = millis();
  s.haveEcg = sHaveEcg && (uint32_t)(now - sEcgAt) < 5000;
  s.havePpg = sHavePpg && (uint32_t)(now - sPpgAt) < 2000;
  s.patMs = sTrack.mean();
  s.patSdMs = sTrack.sd();
  s.pairs = sTrack.n;
  s.paired = sTrack.paired;
  s.unpaired = sTrack.unpaired;
  s.ok = sTrack.confident() && s.haveEcg && s.havePpg;
  s.pathM = sPathM;
  s.pepMs = sPepMs;
  s.pwvPat = mg::pttVelocity(sPathM, s.patMs);
  s.pttMs = mg::pttFromPat(s.patMs, sPepMs);
  s.pwvPtt = mg::pttVelocity(sPathM, s.pttMs);
  s.seq = ++sSeq;
  portEXIT_CRITICAL(&sMux);
  out = s;
}

int pttSeries(float* out, int maxN) {
  portENTER_CRITICAL(&sMux);
  const int n = sTrack.n < maxN ? sTrack.n : maxN;
  for (int i = 0; i < n; i++) out[i] = sTrack.at(sTrack.n - n + i);
  portEXIT_CRITICAL(&sMux);
  return n;
}
