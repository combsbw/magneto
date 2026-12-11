// pttlink.h - where the ECG front end and the pulse oximeter meet.
//
// Pulse arrival time needs both ends timestamped against the same clock, so neither driver can own
// this: the ADS task reports when it saw an R wave, the MAX task reports the photoplethysmogram
// with timestamps, and this holds the pairing. The arithmetic is ptt.h.
#pragma once
#include <stdint.h>

struct PttSnap {
  bool ok;              // the pairing is consistent enough to mean something
  bool haveEcg, havePpg;
  float patMs;          // pulse ARRIVAL time: R wave to pulse foot, PEP included
  float patSdMs;
  int pairs;
  uint32_t paired, unpaired;
  float pathM, pepMs;   // what the page entered
  float pwvPat;         // path / PAT, m/s - the conservative figure
  float pttMs, pwvPtt;  // ... and the same with the assumed PEP removed
  uint32_t seq;
};

void pttSetPath(float metres, float assumedPepMs);
void pttClear();
void pttCopy(PttSnap& out);

// Fed by the drivers. tUs is esp_timer_get_time() at the moment the sample was taken, back-dated
// through any buffering - a FIFO drained in batches must not report every sample as "now".
void pttOnEcgBeat(int64_t tUs);
void pttOnPpg(float bandpassed, int64_t tUs, bool beat);

// The newest paired intervals, oldest first, milliseconds.
int pttSeries(float* out, int maxN);
