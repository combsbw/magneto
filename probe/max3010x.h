// max3010x.h - the MAX30102 pulse oximeter: its registers, and what its two numbers mean.
//
// The part is two LEDs (red at 660 nm, infrared at 880 nm), one photodiode and an 18-bit ADC with
// ambient-light cancellation, feeding a 32-sample FIFO. It reports how much light came back, which
// is not oxygen saturation - the saturation is inferred, and how that inference works is the part
// worth being honest about. See ppg.h for that half.
//
// Register map and tables are from the Maxim datasheet (MAX30102, rev 1): the register map on
// pages 10-11, Table 3 (sample averaging), Table 4 (mode), Table 5 (ADC range), Table 6 (sample
// rate), Table 7 (pulse width and resolution), Table 8 (LED current) and Table 17 (slave ID).
//
// Pure C++, no Arduino headers; test/host_test.cpp checks it against those tables.
#pragma once
#include <math.h>
#include <stdint.h>

namespace mg {

// Table 17: the 7-bit address is 1010111b. 0xAE / 0xAF are the write and read bytes.
static const uint8_t MAX3010X_ADDR = 0x57;
static const uint8_t MAX3010X_PART_ID = 0x15;    // register 0xFF reads this on a MAX30102

enum : uint8_t {
  MAXR_INT_ST1 = 0x00, MAXR_INT_ST2 = 0x01, MAXR_INT_EN1 = 0x02, MAXR_INT_EN2 = 0x03,
  MAXR_FIFO_WR = 0x04, MAXR_OVF_CNT = 0x05, MAXR_FIFO_RD = 0x06, MAXR_FIFO_DATA = 0x07,
  MAXR_FIFO_CFG = 0x08, MAXR_MODE_CFG = 0x09, MAXR_SPO2_CFG = 0x0A,
  MAXR_LED1_PA = 0x0C, MAXR_LED2_PA = 0x0D, MAXR_PILOT_PA = 0x10,
  MAXR_SLOT12 = 0x11, MAXR_SLOT34 = 0x12,
  MAXR_TEMP_INT = 0x1F, MAXR_TEMP_FRAC = 0x20, MAXR_TEMP_CFG = 0x21,
  MAXR_REV_ID = 0xFE, MAXR_PART_ID = 0xFF,
};

// Table 4. Only three of the eight codes are usable; the rest are "do not use", which is a
// stronger statement than "reserved" and worth not writing by accident.
enum : uint8_t { MAX_MODE_HR = 0x02, MAX_MODE_SPO2 = 0x03, MAX_MODE_MULTI = 0x07 };

// FIFO configuration (0x08): SMP_AVE[2:0] FIFO_ROLLOVER_EN FIFO_A_FULL[3:0]
inline uint8_t maxFifoCfg(uint8_t smpAveIdx, bool rollover, uint8_t almostFull) {
  return (uint8_t)(((smpAveIdx & 7) << 5) | (rollover ? 0x10 : 0) | (almostFull & 0x0F));
}
// Table 3: 1, 2, 4, 8, 16, 32, 32, 32.
inline uint8_t maxSmpAve(uint8_t idx) {
  const uint8_t n[8] = {1, 2, 4, 8, 16, 32, 32, 32};
  return n[idx & 7];
}
inline uint8_t maxSmpAveIdx(int want) {
  uint8_t best = 0;
  for (uint8_t i = 0; i < 6; i++) if (maxSmpAve(i) <= (uint8_t)want) best = i;
  return best;
}

// Mode configuration (0x09): SHDN RESET - - - MODE[2:0]
inline uint8_t maxModeCfg(uint8_t mode, bool shutdown, bool reset) {
  return (uint8_t)((shutdown ? 0x80 : 0) | (reset ? 0x40 : 0) | (mode & 7));
}

// SpO2 configuration (0x0A): 0 SPO2_ADC_RGE[1:0] SPO2_SR[2:0] LED_PW[1:0]
inline uint8_t maxSpo2Cfg(uint8_t rangeIdx, uint8_t srIdx, uint8_t pwIdx) {
  return (uint8_t)(((rangeIdx & 3) << 5) | ((srIdx & 7) << 2) | (pwIdx & 3));
}
// Table 5: the ADC's full scale, nanoamps, and the LSB in picoamps.
inline float maxAdcFullScaleNa(uint8_t rangeIdx) {
  const float fs[4] = {2048.f, 4096.f, 8192.f, 16384.f};
  return fs[rangeIdx & 3];
}
inline float maxAdcLsbPa(uint8_t rangeIdx) {
  const float lsb[4] = {7.81f, 15.63f, 31.25f, 62.5f};
  return lsb[rangeIdx & 3];
}
// Table 6: samples per second. One sample is one red conversion plus one IR conversion.
inline float maxSampleRate(uint8_t srIdx) {
  const float sr[8] = {50.f, 100.f, 200.f, 400.f, 800.f, 1000.f, 1600.f, 3200.f};
  return sr[srIdx & 7];
}
inline uint8_t maxSampleRateIdx(float want) {
  uint8_t best = 0;
  float bestErr = 1e30f;
  for (uint8_t i = 0; i < 8; i++) {
    const float e = fabsf(logf(maxSampleRate(i) / (want > 0.f ? want : 1.f)));
    if (e < bestErr) { bestErr = e; best = i; }
  }
  return best;
}
// Table 7: pulse width and the ADC resolution it buys. Longer integration is more resolution and
// more light collected, and it caps how fast the part can sample.
inline float maxPulseWidthUs(uint8_t pwIdx) {
  const float pw[4] = {68.95f, 117.78f, 215.44f, 410.75f};
  return pw[pwIdx & 3];
}
inline int maxAdcBits(uint8_t pwIdx) { return 15 + (int)(pwIdx & 3); }

// Table 11/12: a sample has to fit two conversions of the chosen pulse width, so the rate is
// bounded by it. The part silently programs the fastest legal rate instead of the one asked for,
// which is a quiet way to be wrong about the sample rate - so the asking is done here instead.
inline bool maxRateFits(uint8_t srIdx, uint8_t pwIdx) {
  const float periodUs = 1e6f / maxSampleRate(srIdx);
  return periodUs >= 2.f * maxPulseWidthUs(pwIdx) * 1.08f;   // two conversions plus overhead
}
inline uint8_t maxRateIdxFitting(float wantHz, uint8_t pwIdx) {
  uint8_t idx = maxSampleRateIdx(wantHz);
  while (idx > 0 && !maxRateFits(idx, pwIdx)) idx--;
  return idx;
}

// Table 8: current is roughly 0.2 mA per step, 0x00 off to 0xFF = 50 mA.
inline float maxLedMa(uint8_t code) { return (float)code * (50.f / 255.f); }
inline uint8_t maxLedCode(float ma) {
  const float c = ma * 255.f / 50.f + 0.5f;
  return (uint8_t)(c < 0.f ? 0.f : (c > 255.f ? 255.f : c));
}

// FIFO data: three bytes per channel, left-justified so the MSB is always bit 17 whatever the
// resolution setting is. FIFO_DATA[18] to [23] are not used, so the top six bits are masked off -
// forgetting that mask is how a perfectly good reading becomes a number four times too large.
inline uint32_t maxFifoSample(uint8_t b2, uint8_t b1, uint8_t b0) {
  return (((uint32_t)b2 << 16) | ((uint32_t)b1 << 8) | (uint32_t)b0) & 0x03FFFFu;
}

// ---- keeping the baseline where the pulse has room --------------------------------------------
// The AC part of a plethysmogram is a few percent of the DC part, so where the DC sits decides
// whether there is anything to measure. Too dim and the pulse disappears into the converter's
// noise; too bright and the ADC rails and the pulse is clipped flat. Neither looks like a fault -
// both just read as "no signal" - so the LED current is nudged to hold the infrared baseline in a
// window, one step at a time so it settles instead of oscillating.
//
// Full scale is 2^18 - 1 = 262143 counts. A quarter to a half of that leaves room for the pulse
// and for a finger pressing harder.
inline uint8_t maxAutoLed(uint8_t code, uint32_t irDc, uint32_t lo = 60000, uint32_t hi = 140000,
                          uint8_t step = 2) {
  if (irDc < lo && code < 0xFF) {
    const int up = (int)code + (int)step;
    return (uint8_t)(up > 0xFF ? 0xFF : up);
  }
  if (irDc > hi && code > 0) {
    const int down = (int)code - (int)step;
    return (uint8_t)(down < 0 ? 0 : down);
  }
  return code;
}

// Clipping is not a small signal. 18 bits full scale is 262143, and anything at or next to it is
// the converter at its end stop rather than a bright finger.
inline bool maxRailed(uint32_t sample) { return sample >= 262000u; }

// Die temperature (0x1F, 0x20): a signed integer part in Celsius plus a 4-bit fraction in
// sixteenths. It is the die, not the finger - it exists to compensate the LEDs' wavelength drift.
inline float maxDieTempC(int8_t whole, uint8_t frac) {
  return (float)whole + 0.0625f * (float)(frac & 0x0F);
}

}  // namespace mg
