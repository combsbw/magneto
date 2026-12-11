// bio.h - biopotentials: what each one is, what the front end in front of the ADC has to be, and
// what the converter's own noise does to it.
//
// A biopotential is a differential voltage between two skin electrodes, and three things about it
// decide the whole design:
//
//   1. It is small. An EEG rhythm is tens of microvolts; a nerve action potential is single digits.
//   2. It arrives on top of a DC electrode offset that is three to five ORDERS of magnitude larger.
//      Two Ag/AgCl electrodes differ by up to a few hundred millivolts of half-cell potential, and
//      it drifts. DC-couple that into a gain of 128 and the amplifier sits on a rail - which is why
//      the gain a front end can use is set by the offset, not by the signal, unless the offset is
//      blocked first. Everything here assumes AC coupling and says so in the drawing.
//   3. The body is an antenna. Mains hum arrives on both electrodes nearly equally, so it is a
//      common-mode signal, and rejecting it is the differential amplifier's job - but only if the
//      two inputs see the same impedance. An input network whose two legs do not match converts
//      common mode into differential mode, and no amount of filtering afterwards undoes that.
//
// Which is what the component values below are for. Nothing in this file touches hardware, so
// test/host_test.cpp checks the arithmetic.
#pragma once
#include <math.h>
#include <stdint.h>

#include "ads.h"

namespace mg {

enum BioKind : uint8_t { BIO_NONE = 0, BIO_ECG = 1, BIO_EMG = 2, BIO_ENG = 3, BIO_EEG = 4 };

struct BioPreset {
  uint8_t kind;
  float hpHz, lpHz;      // the band the signal actually lives in
  float typUv, maxUv;    // typical and largest amplitude at the electrodes
  float sps;             // data rate that resolves the band (>= about 5x the top of it)
  float gain;            // PGA gain, chosen to leave headroom over maxUv
  bool drl;              // a driven reference electrode is expected
};

// Bands and amplitudes are the ordinary clinical/biosignal figures. The rate is set well above the
// Nyquist minimum because a delta-sigma's digital filter is not brick-wall and because morphology
// (an ECG's QRS, an EMG burst's envelope) needs samples, not just bandwidth.
inline BioPreset bioPreset(uint8_t kind) {
  switch (kind) {
    case BIO_ECG:  return BioPreset{BIO_ECG, 0.5f,   40.f,  1000.f, 5000.f,  500.f, 32.f, true};
    case BIO_EMG:  return BioPreset{BIO_EMG, 20.f,  450.f,   500.f, 5000.f, 2000.f, 32.f, true};
    case BIO_ENG:  return BioPreset{BIO_ENG, 100.f, 3000.f,    5.f,   50.f,15000.f,128.f, true};
    case BIO_EEG:  return BioPreset{BIO_EEG, 0.5f,   45.f,    30.f,  200.f,  500.f,128.f, true};
    default:       return BioPreset{BIO_NONE, 0.f,    0.f,     0.f,    0.f,    0.f,  1.f, false};
  }
}

inline const char* bioName(uint8_t kind) {
  switch (kind) {
    case BIO_ECG: return "cardiac";
    case BIO_EMG: return "muscle";
    case BIO_ENG: return "nerve";
    case BIO_EEG: return "EEG";
    default: return "none";
  }
}

// ---- component values ---------------------------------------------------------------------------
// The front end is the same shape for every modality and only the values move:
//
//   electrode --||--+--[Rs]--+---- AINP          Cin + Rbias  : AC coupling, blocks the electrode
//                Cin |        |                                 offset and sets the low corner
//                   Rbias    Cdiff               Rs + Cdiff   : differential low-pass / anti-alias
//                    |        |                  Rs + Ccm     : common-mode low-pass, one per leg
//                   VCM      ...                 Ccm <= Cdiff/10 so that a cap mismatch cannot
//   electrode --||--+--[Rs]--+---- AINN                         turn common mode into differential
//
// Rs is kept at 10k: large enough to limit fault current into the input, small enough that its
// Johnson noise (about 13 nV/rtHz for the pair) stays under the converter's own.
struct BioFrontEnd {
  float rsOhm;        // series resistor per leg
  float cDiffF;       // differential capacitor across the pair
  float cCmF;         // common-mode capacitor, each leg to VCM
  float cInF;         // AC coupling capacitor per leg
  float rBiasOhm;     // bias resistor per leg, electrode side to VCM
  float fHpHz;        // the high-pass the coupling actually makes
  float fDiffHz;      // the differential low-pass it actually makes
  float fCmHz;        // the common-mode low-pass it actually makes
};

// Nearest value in the E12 series, in the decade that fits. Component values that cannot be bought
// are not a design, so the numbers the page prints are ones that exist on a reel.
inline float e12Nearest(float v) {
  static const float e12[12] = {1.0f, 1.2f, 1.5f, 1.8f, 2.2f, 2.7f, 3.3f, 3.9f, 4.7f, 5.6f, 6.8f, 8.2f};
  if (!(v > 0.f)) return 0.f;
  const float dec = powf(10.f, floorf(log10f(v)));
  float best = e12[0] * dec, bestErr = 1e30f;
  for (int d = 0; d < 2; d++) {
    for (int i = 0; i < 12; i++) {
      const float c = e12[i] * dec * (d ? 10.f : 1.f);
      const float err = fabsf(logf(c / v));
      if (err < bestErr) { bestErr = err; best = c; }
    }
  }
  return best;
}

// Two series resistors and one differential capacitor make a low-pass at 1 / (2*pi*2*Rs*Cdiff) -
// the factor of two is the usual trap, because the differential signal sees BOTH series resistors.
inline float bioDiffHz(float rs, float cDiff) {
  return (rs > 0.f && cDiff > 0.f) ? 1.f / (6.2831853f * 2.f * rs * cDiff) : 0.f;
}
inline float bioOnePoleHz(float r, float c) {
  return (r > 0.f && c > 0.f) ? 1.f / (6.2831853f * r * c) : 0.f;
}

inline BioFrontEnd bioFrontEnd(const BioPreset& p, float rsOhm = 10000.f, float rBiasOhm = 10e6f) {
  BioFrontEnd f;
  f.rsOhm = rsOhm;
  f.rBiasOhm = rBiasOhm;
  // Differential low-pass a little above the top of the band, so the corner does not eat the signal
  // it is there to protect. 1.5x is the usual compromise between droop and alias rejection.
  const float lp = p.lpHz > 0.f ? p.lpHz * 1.5f : 0.f;
  f.cDiffF = lp > 0.f ? e12Nearest(1.f / (6.2831853f * 2.f * rsOhm * lp)) : 0.f;
  // Common mode an order of magnitude higher, which is what makes the leg-to-leg mismatch harmless.
  f.cCmF = f.cDiffF > 0.f ? e12Nearest(f.cDiffF / 10.f) : 0.f;
  // AC coupling at a third of the wanted high-pass, so the analog corner is well clear of the band
  // and the digital high-pass does the actual shaping with a phase response we know.
  const float hp = p.hpHz > 0.f ? p.hpHz / 3.f : 0.f;
  f.cInF = hp > 0.f ? e12Nearest(1.f / (6.2831853f * rBiasOhm * hp)) : 0.f;
  f.fHpHz = bioOnePoleHz(rBiasOhm, f.cInF);
  f.fDiffHz = bioDiffHz(rsOhm, f.cDiffF);
  f.fCmHz = bioOnePoleHz(rsOhm, f.cCmF);
  return f;
}

// ---- what the converter contributes ---------------------------------------------------------------
// ADS1220 input-referred noise, SBAS501D Table 7-1 (PGA enabled, AVDD = 3.3V, internal 2.048V
// reference, normal mode), in microvolts RMS. Measured by TI, not modelled - so the page can say
// what the floor is rather than implying the LSB size is the answer.
inline float ads1220NoiseUv(float sps, float gain) {
  static const float rate[7] = {20.f, 45.f, 90.f, 175.f, 330.f, 600.f, 1000.f};
  static const float noise[7][8] = {
    {3.71f, 1.54f, 1.15f, 0.80f, 0.35f, 0.23f, 0.10f, 0.09f},
    {7.36f, 2.93f, 1.71f, 0.88f, 0.50f, 0.29f, 0.19f, 0.12f},
    {10.55f, 4.50f, 2.43f, 1.51f, 0.65f, 0.42f, 0.27f, 0.18f},
    {11.90f, 6.45f, 3.26f, 1.82f, 1.01f, 0.57f, 0.34f, 0.26f},
    {19.19f, 9.38f, 4.25f, 2.68f, 1.45f, 0.79f, 0.50f, 0.34f},
    {24.78f, 13.35f, 6.68f, 3.66f, 2.10f, 1.14f, 0.70f, 0.55f},
    {37.53f, 18.87f, 9.53f, 5.37f, 2.95f, 1.65f, 1.03f, 0.70f}};
  int r = 0;
  float bestErr = 1e30f;
  for (int i = 0; i < 7; i++) {
    const float e = fabsf(logf(rate[i] / (sps > 0.f ? sps : 1.f)));
    if (e < bestErr) { bestErr = e; r = i; }
  }
  const int g = (int)ads1220GainIdx(gain);
  return noise[r][g < 0 ? 0 : (g > 7 ? 7 : g)];
}

// Signal-to-noise of the typical amplitude against the converter's floor, in dB. A number under
// about 20 dB means the part is the limit and no filtering will rescue it; the honest answer then
// is a different rate, a different gain, or a different chip.
inline float bioSnrDb(const BioPreset& p, float noiseUv) {
  if (!(noiseUv > 0.f) || !(p.typUv > 0.f)) return 0.f;
  return 20.f * log10f(p.typUv / noiseUv);
}

// Does this modality fit the chosen part at all? The ADS1220 tops out at 2 kSPS in turbo mode, so
// a 3 kHz nerve band cannot be sampled by it - that is a fact about the part, not a setting.
inline bool bioFitsChip(uint8_t chip, const BioPreset& p) {
  if (chip == ADS_1256) return p.sps <= 30000.f;
  if (chip == ADS_1220) return p.sps <= 2000.f;
  return false;
}

// The rate the chosen part will actually run at for this preset.
inline float bioRateOn(uint8_t chip, const BioPreset& p) {
  if (chip == ADS_1256) return ads1256RateFor(p.sps).sps;
  if (chip == ADS_1220) {
    const uint8_t mode = p.sps > 1000.f ? ADS1220_MODE_TURBO : ADS1220_MODE_NORMAL;
    return ads1220Rate(mode, ads1220DrFor(mode, p.sps));
  }
  return 0.f;
}

}  // namespace mg
