// maxdrv.h - the MAX30102 as a running instrument: its own I2C bus, a sample task, and what the
// page reads. The registers and the tables are max3010x.h; the optics are ppg.h; beats and HRV are
// beat.h, shared with the ADS front end so the two agree about what an interval is.
#pragma once
#include <stdint.h>

struct MaxCfg {
  bool on;
  int8_t sda, scl;
  float sps;         // wanted sample rate; the pulse width caps it and the driver says what it got
  uint8_t pwIdx;     // 0..3 -> 69/118/215/411 us, 15..18 bits
  uint8_t rangeIdx;  // 0..3 -> 2048/4096/8192/16384 nA full scale
  uint8_t avgIdx;    // 0..5 -> 1/2/4/8/16/32 samples averaged per FIFO entry
  bool autoLed;      // hold the infrared baseline where the pulse has room
  float ledMa;       // starting (and, with autoLed off, fixed) LED current
};

struct MaxSnap {
  bool present;      // the part answered with its own ID
  bool ok;           // samples are arriving
  float sps;         // the rate actually programmed, after the pulse-width cap
  uint8_t bits;      // ADC resolution at this pulse width
  float ledMa;       // what the LEDs are running at now
  uint32_t red, ir;  // newest raw counts
  float redDc, irDc;
  float redPp, irPp;
  float ac;          // newest band-passed infrared sample, for the trace
  float perfusionPct;
  float r;           // the ratio of ratios, 0 when there is no usable pulse
  float spo2;        // from the empirical curve; 0 when not valid
  uint8_t why;       // mg::PpgWhy - why it is not a reading, when it is not
  bool railed;
  float bpm;
  bool beatOk;
  float sdnnMs, rmssdMs, pnn50, meanRrMs;
  uint32_t beats;
  float dieC;
  uint32_t seq;
};

bool maxBegin(const MaxCfg& cfg);
void maxSetCfg(const MaxCfg& cfg);
void maxCopy(MaxSnap& out);
void maxClearStats();
void maxHold(bool hold);

// Newest n band-passed infrared samples, oldest first. Returns the count.
int maxWave(float* out, int maxN, float* fsOut);
