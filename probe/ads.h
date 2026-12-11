// ads.h - the external 24-bit front end: ADS1220 or ADS1256, and what their numbers mean.
//
// Everything in this file is the arithmetic and the register encoding, with no SPI and no Arduino
// headers, so test/host_test.cpp checks it against the datasheets rather than against the board.
// ads.cpp is the transport.
//
// The two parts are not interchangeable and the difference that matters most is the full-scale
// range:
//
//   ADS1220   FSR = +/- VREF / gain          -> 1 LSB = VREF / (gain * 2^23)
//   ADS1256   FSR = +/- 2 * VREF / gain      -> 1 LSB = VREF / (gain * 2^22)
//
// Getting that factor of two backwards scales every reading by 2, silently and plausibly, which is
// exactly the kind of error that survives a bench test. Both return 24-bit two's complement, MSB
// first, so the sign extension is shared.
//
// Register and command encodings below are from the datasheets:
//   ADS1220  SBAS501D, Table 8-7 (commands) and Table 8-8 to 8-14 (register map)
//   ADS1255/6 SBAS288K, Table 23 (register map) and Table 24 (commands)
// Both parts are SPI mode 1 (CPOL = 0, CPHA = 1).
#pragma once
#include <math.h>
#include <stdint.h>

namespace mg {

enum AdsChip : uint8_t { ADS_NONE = 0, ADS_1220 = 1, ADS_1256 = 2 };

// ---- conversion ---------------------------------------------------------------------------------
// Three bytes, MSB first, two's complement.
inline int32_t adsCode24(uint8_t b2, uint8_t b1, uint8_t b0) {
  int32_t v = ((int32_t)b2 << 16) | ((int32_t)b1 << 8) | (int32_t)b0;
  return (v & 0x800000) ? (v - 0x1000000) : v;
}

// Volts per count. The ADS1256 spans twice the reference, so its LSB is twice the ADS1220's for
// the same reference and gain.
inline float adsLsbVolts(uint8_t chip, float vref, float gain) {
  if (!(vref > 0.f) || !(gain > 0.f)) return 0.f;
  const float div = (chip == ADS_1256) ? 4194304.f : 8388608.f;   // 2^22 / 2^23
  return vref / (gain * div);
}

inline float adsVolts(uint8_t chip, int32_t code, float vref, float gain) {
  return (float)code * adsLsbVolts(chip, vref, gain);
}

// Full-scale differential input for the chosen gain, volts (one-sided).
inline float adsFsrVolts(uint8_t chip, float vref, float gain) {
  if (!(gain > 0.f)) return 0.f;
  return (chip == ADS_1256) ? (2.f * vref / gain) : (vref / gain);
}

// A code sitting at or beyond full scale is not a reading, it is a rail.
inline bool adsSaturated(int32_t code) { return code >= 8388000 || code <= -8388000; }

// ---- ADS1220: commands (SBAS501D Table 8-7) -----------------------------------------------------
enum : uint8_t {
  ADS1220_RESET = 0x06,
  ADS1220_START = 0x08,
  ADS1220_PWRDN = 0x02,
  ADS1220_RDATA = 0x10,
};
// RREG 0010 rrnn, WREG 0100 rrnn, with nn = count - 1.
inline uint8_t ads1220Rreg(uint8_t reg, uint8_t count) {
  return (uint8_t)(0x20 | ((reg & 3) << 2) | ((count - 1) & 3));
}
inline uint8_t ads1220Wreg(uint8_t reg, uint8_t count) {
  return (uint8_t)(0x40 | ((reg & 3) << 2) | ((count - 1) & 3));
}

// ---- ADS1220: registers (SBAS501D Tables 8-10 to 8-14) ------------------------------------------
// Reg 0: MUX[3:0] GAIN[2:0] PGA_BYPASS
inline uint8_t ads1220Reg0(uint8_t mux, uint8_t gainIdx, bool pgaBypass) {
  return (uint8_t)(((mux & 0x0F) << 4) | ((gainIdx & 7) << 1) | (pgaBypass ? 1 : 0));
}
// Reg 1: DR[2:0] MODE[1:0] CM TS BCS
inline uint8_t ads1220Reg1(uint8_t dr, uint8_t mode, bool cont, bool tempSensor, bool burnout) {
  return (uint8_t)(((dr & 7) << 5) | ((mode & 3) << 3) | (cont ? 4 : 0) |
                   (tempSensor ? 2 : 0) | (burnout ? 1 : 0));
}
// Reg 2: VREF[1:0] 50/60[1:0] PSW IDAC[2:0]
inline uint8_t ads1220Reg2(uint8_t vref, uint8_t filt, bool psw, uint8_t idac) {
  return (uint8_t)(((vref & 3) << 6) | ((filt & 3) << 4) | (psw ? 8 : 0) | (idac & 7));
}
// Reg 3: I1MUX[2:0] I2MUX[2:0] DRDYM reserved
inline uint8_t ads1220Reg3(uint8_t i1mux, uint8_t i2mux, bool drdyOnDout) {
  return (uint8_t)(((i1mux & 7) << 5) | ((i2mux & 7) << 2) | (drdyOnDout ? 2 : 0));
}

enum : uint8_t { ADS1220_MODE_NORMAL = 0, ADS1220_MODE_DUTY = 1, ADS1220_MODE_TURBO = 2 };
enum : uint8_t { ADS1220_VREF_INT = 0, ADS1220_VREF_EXT0 = 1, ADS1220_VREF_EXT1 = 2, ADS1220_VREF_AVDD = 3 };
// 50/60 Hz FIR. Only valid at 20 SPS normal (5 SPS duty-cycle) - the datasheet is explicit that it
// must be 00b at every other rate, and setting it anyway is a quiet way to get a wrong filter.
enum : uint8_t { ADS1220_FIR_OFF = 0, ADS1220_FIR_BOTH = 1, ADS1220_FIR_50 = 2, ADS1220_FIR_60 = 3 };

inline float ads1220GainFor(uint8_t idx) { return (float)(1u << (idx & 7)); }   // 1,2,4,...,128
inline uint8_t ads1220GainIdx(float gain) {
  uint8_t best = 0;
  for (uint8_t i = 1; i < 8; i++)
    if (fabsf(logf(ads1220GainFor(i) / gain)) < fabsf(logf(ads1220GainFor(best) / gain))) best = i;
  return best;
}
// Gains 1, 2 and 4 may bypass the PGA; 8 and up are always through it (Table 8-10).
inline bool ads1220CanBypass(uint8_t gainIdx) { return gainIdx <= 2; }

// Rates (Table 8-12). The three operating modes share the DR index but not the rates.
inline float ads1220Rate(uint8_t mode, uint8_t dr) {
  static const float normal[8] = {20.f, 45.f, 90.f, 175.f, 330.f, 600.f, 1000.f, 0.f};
  if ((dr & 7) == 7) return 0.f;
  const float base = normal[dr & 7];
  if (mode == ADS1220_MODE_TURBO) return base * 2.f;
  if (mode == ADS1220_MODE_DUTY) return base / 4.f;
  return base;
}
// The DR index whose rate is closest to want, in log space so 20 vs 45 is judged like 600 vs 1000.
inline uint8_t ads1220DrFor(uint8_t mode, float want) {
  uint8_t best = 0;
  float bestErr = 1e30f;
  for (uint8_t i = 0; i < 7; i++) {
    const float r = ads1220Rate(mode, i);
    if (!(r > 0.f)) continue;
    const float err = fabsf(logf(r / (want > 0.f ? want : 1.f)));
    if (err < bestErr) { bestErr = err; best = i; }
  }
  return best;
}

// MUX codes for the differential pairs (Table 8-10). Single-ended against AVSS needs the PGA
// bypassed, so it is only offered at gains 1, 2 and 4.
inline uint8_t ads1220MuxDiff(uint8_t pair) { return pair == 0 ? 0x0 : 0x5; }   // AIN0-AIN1 / AIN2-AIN3
inline uint8_t ads1220MuxSingle(uint8_t ch) { return (uint8_t)(0x8 | (ch & 3)); }
inline uint8_t ads1220MuxShorted() { return 0xE; }                              // both inputs to mid-supply

// ---- ADS1256: commands (SBAS288K Table 24) ------------------------------------------------------
enum : uint8_t {
  ADS1256_WAKEUP = 0x00,
  ADS1256_RDATA = 0x01,
  ADS1256_RDATAC = 0x03,
  ADS1256_SDATAC = 0x0F,
  ADS1256_SELFCAL = 0xF0,
  ADS1256_SYNC = 0xFC,
  ADS1256_STANDBY = 0xFD,
  ADS1256_RESET = 0xFE,
};
inline uint8_t ads1256Rreg(uint8_t reg) { return (uint8_t)(0x10 | (reg & 0x0F)); }
inline uint8_t ads1256Wreg(uint8_t reg) { return (uint8_t)(0x50 | (reg & 0x0F)); }

enum : uint8_t { ADS1256_R_STATUS = 0, ADS1256_R_MUX = 1, ADS1256_R_ADCON = 2, ADS1256_R_DRATE = 3, ADS1256_R_IO = 4 };

// STATUS: ID[3:0] ORDER ACAL BUFEN DRDY (DRDY is read-only)
inline uint8_t ads1256Status(bool lsbFirst, bool autoCal, bool bufEn) {
  return (uint8_t)((lsbFirst ? 8 : 0) | (autoCal ? 4 : 0) | (bufEn ? 2 : 0));
}
// MUX: PSEL[3:0] NSEL[3:0]. 1000b (8) is AINCOM, which is how a single-ended input is taken.
inline uint8_t ads1256Mux(uint8_t pos, uint8_t neg) { return (uint8_t)(((pos & 0x0F) << 4) | (neg & 0x0F)); }
enum : uint8_t { ADS1256_AINCOM = 8 };
// ADCON: 0 CLK[1:0] SDCS[1:0] PGA[2:0]
inline uint8_t ads1256Adcon(uint8_t clkOut, uint8_t sensorDetect, uint8_t pgaIdx) {
  return (uint8_t)(((clkOut & 3) << 5) | ((sensorDetect & 3) << 3) | (pgaIdx & 7));
}
inline float ads1256GainFor(uint8_t idx) { return (idx & 7) >= 6 ? 64.f : (float)(1u << (idx & 7)); }
inline uint8_t ads1256GainIdx(float gain) {
  uint8_t best = 0;
  for (uint8_t i = 1; i <= 6; i++)
    if (fabsf(logf(ads1256GainFor(i) / gain)) < fabsf(logf(ads1256GainFor(best) / gain))) best = i;
  return best;
}

// DRATE is a byte code, not an index, and the datasheet warns that an invalid one does something
// undefined - so it only ever comes from this table (SBAS288K, DRATE register).
struct AdsRate { uint8_t code; float sps; };
inline int ads1256RateCount() { return 16; }
inline AdsRate ads1256RateAt(int i) {
  static const AdsRate t[16] = {
    {0x03, 2.5f}, {0x13, 5.f}, {0x23, 10.f}, {0x33, 15.f}, {0x43, 25.f}, {0x53, 30.f},
    {0x63, 50.f}, {0x72, 60.f}, {0x82, 100.f}, {0x92, 500.f}, {0xA1, 1000.f}, {0xB0, 2000.f},
    {0xC0, 3750.f}, {0xD0, 7500.f}, {0xE0, 15000.f}, {0xF0, 30000.f}};
  return t[i < 0 ? 0 : (i > 15 ? 15 : i)];
}
inline AdsRate ads1256RateFor(float want) {
  AdsRate best = ads1256RateAt(0);
  float bestErr = 1e30f;
  for (int i = 0; i < 16; i++) {
    const AdsRate r = ads1256RateAt(i);
    const float err = fabsf(logf(r.sps / (want > 0.f ? want : 1.f)));
    if (err < bestErr) { bestErr = err; best = r; }
  }
  return best;
}
inline float ads1256RateOf(uint8_t code) {
  for (int i = 0; i < 16; i++) if (ads1256RateAt(i).code == code) return ads1256RateAt(i).sps;
  return 0.f;
}

// ---- the PGA's common-mode window ---------------------------------------------------------------
// The one constraint that actually bites when a biopotential front end is biased at mid-supply.
// From SBAS501D section 8.3.2.1:
//   VCM_MIN >= AVSS + 1/4 (AVDD - AVSS)
//   VCM_MIN >= AVSS + 0.2 + 1/2 * gain * VIN_MAX
//   VCM_MAX <= AVDD - 0.2 - 1/2 * gain * VIN_MAX
// vinMax is the largest differential swing the application actually produces, not the full-scale
// range - a signal that uses a tenth of FSR buys back a much wider window. Returns false when the
// gain is high enough that no common-mode voltage works at all, which is the real answer to "why
// does it read a rail".
inline bool adsVcmWindow(float avdd, float avss, float gain, float vinMax, float* lo, float* hi) {
  const float half = 0.5f * gain * (vinMax > 0.f ? vinMax : 0.f);
  float l = avss + 0.25f * (avdd - avss);
  const float l2 = avss + 0.2f + half;
  if (l2 > l) l = l2;
  const float h = avdd - 0.2f - half;
  if (lo) *lo = l;
  if (hi) *hi = h;
  return h > l;
}

}  // namespace mg
