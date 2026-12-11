// adsdrv.h - the ADS1220 / ADS1256 as a running instrument: SPI, a sample task, and what the page
// reads. The register and arithmetic layer is ads.h; the biopotential presets are bio.h; the beat
// detection is beat.h. This file is only the moving parts.
#pragma once
#include <stdint.h>

#include "ads.h"
#include "bio.h"

struct AdsCfg {
  uint8_t chip;        // mg::ADS_NONE / ADS_1220 / ADS_1256
  int8_t sck, miso, mosi, cs, drdy;
  uint8_t kind;        // mg::BioKind - picks the band, the rate and the gain
  float gain;          // 0 = take the preset's
  float sps;           // 0 = take the preset's
  float vref;          // reference volts actually in use (2.048 internal on the 1220)
  bool intRef;         // ADS1220: use the internal 2.048 V reference
  bool notch;          // mains notch after the band-pass
  uint8_t notchHz;     // 50 or 60
  uint8_t pair;        // which differential input pair
};

struct AdsSnap {
  bool present;        // the chip answered a register read-back
  bool ok;             // samples are arriving
  uint8_t chip, kind;
  float sps;           // the rate the chip was set to (its own crystal keeps it)
  float measSps;       // what the loop actually read: well under sps means dropped samples
  float gain, vref, lsbUv;
  float uv;            // latest band-passed sample, microvolts at the electrodes
  float rawUv;         // ... before the band-pass, so a railed input is visible
  float ppUv, rmsUv;   // over the stats window
  float noiseUv;       // the converter's own floor at this rate and gain (datasheet)
  bool sat;            // an input hit full scale recently: the reading is a rail, not a signal
  float bpm;           // 0 when there is nothing to report
  bool beatOk;         // the intervals are consistent enough to mean something
  float sdnnMs, rmssdMs, pnn50, meanRrMs;
  uint32_t beats;
  float hpHz, lpHz;    // the band in use
  uint32_t seq;
};

// Claims the SPI pins and starts the task. Safe to call again after a pin or preset change.
bool adsBegin(const AdsCfg& cfg);
void adsSetCfg(const AdsCfg& cfg);
void adsCopy(AdsSnap& out);
void adsClearStats();
void adsHold(bool hold);       // park it for a firmware update

// Scope data: the newest n band-passed samples in microvolts, oldest first. Returns the count.
int adsWave(float* out, int maxN, float* fsOut);
