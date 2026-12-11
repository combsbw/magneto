// strap.h - a Bluetooth heart-rate strap (a Polar H10, or any device that implements the standard
// Heart Rate service) as a source of beat intervals.
//
// Why bother, when this board can already find beats two other ways: because for HRV the
// measurement IS the interval timing, and a chest strap measures the ECG at the chest with its own
// detector and reports R-to-R at 1/1024 s resolution. An optical pulse at the finger is delayed by
// a travel time that itself varies, and this board's own ECG front end resolves beats to one
// sample of its data rate. For RMSSD, where the quantity of interest is tens of milliseconds, that
// ordering matters.
//
// The parsing is hrm.h, the statistics are hrv.h; this file is the radio.
#pragma once
#include <stdint.h>

struct StrapCfg {
  bool on;
  char name[24];       // substring to match in the advertised name, "" = any heart-rate device
};

struct StrapSnap {
  bool on;
  bool scanning, connected;
  char peer[32];       // the name of whatever is connected
  int rssi;
  uint8_t battery;     // percent, 0 when the device does not say
  uint16_t bpm;
  bool contactKnown, contact;
  uint32_t beats;      // intervals accepted since the last clear
  uint32_t dropped;    // ... and rejected as artefacts
  float meanRrMs, lastRrMs;
  float sdnnMs, rmssdMs, pnn50;
  float dfa1, dfa2;
  bool specOk;
  float vlf, lf, hf, total, lfhf, lfNu, hfNu, peakLfHz, peakHfHz;
  int rrCount;
  uint32_t seq;
};

bool strapBegin(const StrapCfg& cfg);
void strapSetCfg(const StrapCfg& cfg);
void strapCopy(StrapSnap& out);
void strapClear();

// The interval series itself, newest `maxN`, oldest first, in milliseconds - the page plots it as
// a tachogram, which is the one view where a missed beat is obvious to a human eye.
int strapRr(float* out, int maxN);
