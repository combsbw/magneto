// musedrv.h - a Muse headband as a running instrument: five EEG channels and three PPG channels
// over BLE, band powers per channel, and a per-channel verdict on whether the electrode was
// actually making contact. The packet format is muse.h, the spectral work is eeg.h, the beat
// detection is beat.h and hrv.h - shared with the strap and the oximeter.
#pragma once
#include <stdint.h>

#include "eeg.h"
#include "muse.h"

struct MuseCfg {
  bool on;
  char name[24];     // substring to match; "" takes the first Muse that answers
  char preset[8];    // "21" is EEG plus PPG on a Muse 2 or S
  bool ppg;          // subscribe to the optical channels too
};

struct MuseChan {
  uint8_t quality;   // mg::EegQuality
  float rmsUv;
  float railedFrac;
  float bandUv2[mg::EEG_BANDS];
  float bandRel[mg::EEG_BANDS];
  float peakHz;
  float alphaTheta, betaAlpha;
  uint32_t drops;    // packets the radio lost on this channel
};

struct MuseSnap {
  bool on, connected;
  char peer[32];
  int rssi;
  float battery;
  float tempC;
  float eegHz, ppgHz;        // measured, not assumed
  uint32_t packets;
  int goodChans;
  MuseChan ch[mg::MUSE_EEG_CH];
  // the head as a whole: band powers averaged over the channels that were worth using
  bool headOk;
  float headRel[mg::EEG_BANDS];
  float headAlphaTheta;
  // optical
  bool ppgOn;
  uint32_t ppgIr, ppgRed, ppgAmb;
  float ppgPerfusionPct;
  float ppgBpm;
  bool ppgBeatOk;
  uint32_t seq;
};

bool museBegin(const MuseCfg& cfg);
void museSetCfg(const MuseCfg& cfg);
void museCopy(MuseSnap& out);
void museClear();

// The newest band-passed samples of one EEG channel, oldest first, microvolts.
int museWave(int ch, float* out, int maxN, float* fsOut);
