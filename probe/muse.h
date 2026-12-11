// muse.h - the Muse headband's BLE packets, unpacked.
//
// The Muse (MS-01 and its siblings) has no published protocol. What follows is the
// reverse-engineered one that the muse-lsl project documents and that every open client uses, and
// it is written down here with the reasoning rather than as magic numbers - because when a future
// firmware changes it, the only way to tell what broke is to know what each number meant.
//
// Two things about the wire format decide the whole decoder:
//
//   EEG is 12-BIT, PACKED.   A 20-byte notification is a 16-bit packet index followed by twelve
//                            12-bit samples with no padding - 16 + 144 = 160 bits exactly. So the
//                            samples do not land on byte boundaries: two of them share every three
//                            bytes, and reading them as bytes or as 16-bit words gives numbers
//                            that look like a signal and are not.
//
//   PPG is 24-BIT, ALIGNED.  The same 20 bytes carry a 16-bit index and six 24-bit samples, which
//                            do land on byte boundaries. Same packet length, completely different
//                            layout - so the length is no help in telling them apart, only the
//                            characteristic they arrived on.
//
// Scaling: a raw EEG sample is a 12-bit unsigned number centred on 2048, and one count is
// 0.48828125 uV (a 2000 uV span over 4096 codes). PPG counts are raw detector counts with no
// published scale, which is fine - like any photoplethysmogram, what matters is AC against DC.
//
// Pure C++, no Arduino headers; test/host_test.cpp drives it with packets built bit by bit.
#pragma once
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

namespace mg {

// The service and characteristics, as 128-bit UUID strings. All of them share the same base, with
// only the second group of the first word changing.
#define MUSE_UUID(x) "273e" x "-4c4d-454d-96be-f03bac821358"
static const char* const MUSE_SERVICE = "0000fe8d-0000-1000-8000-00805f9b34fb";
static const char* const MUSE_CONTROL = MUSE_UUID("0001");
static const char* const MUSE_EEG_TP9 = MUSE_UUID("0003");
static const char* const MUSE_EEG_AF7 = MUSE_UUID("0004");
static const char* const MUSE_EEG_AF8 = MUSE_UUID("0005");
static const char* const MUSE_EEG_TP10 = MUSE_UUID("0006");
static const char* const MUSE_EEG_AUX = MUSE_UUID("0007");
static const char* const MUSE_TELEMETRY = MUSE_UUID("000b");
static const char* const MUSE_PPG_AMB = MUSE_UUID("000f");
static const char* const MUSE_PPG_IR = MUSE_UUID("0010");
static const char* const MUSE_PPG_RED = MUSE_UUID("0011");

static const int MUSE_EEG_CH = 5;          // TP9, AF7, AF8, TP10, AUX - AUX is the fifth channel
static const int MUSE_PPG_CH = 3;          // ambient, infrared, red
static const int MUSE_EEG_PER_PKT = 12;
static const int MUSE_PPG_PER_PKT = 6;
static const float MUSE_EEG_HZ = 256.f;
static const float MUSE_PPG_HZ = 64.f;
static const float MUSE_EEG_UV_PER_LSB = 0.48828125f;   // 2000 uV over 4096 codes
static const int MUSE_EEG_MID = 2048;                   // 12-bit unsigned, centred

// Channel order, for a page that wants to name them.
inline const char* museEegName(int ch) {
  switch (ch) {
    case 0: return "TP9";
    case 1: return "AF7";
    case 2: return "AF8";
    case 3: return "TP10";
    default: return "AUX";
  }
}
inline const char* museEegUuid(int ch) {
  switch (ch) {
    case 0: return MUSE_EEG_TP9;
    case 1: return MUSE_EEG_AF7;
    case 2: return MUSE_EEG_AF8;
    case 3: return MUSE_EEG_TP10;
    default: return MUSE_EEG_AUX;
  }
}
inline const char* musePpgUuid(int ch) {
  return ch == 0 ? MUSE_PPG_AMB : (ch == 1 ? MUSE_PPG_IR : MUSE_PPG_RED);
}

// ---- commands -----------------------------------------------------------------------------------
// The control characteristic takes a length-prefixed ASCII string ending in a newline:
// [len+1, chars..., '\n'], where len is the number of characters. Writing the bare string does
// nothing at all, which is a confusing way for a connection to look alive and produce no data.
inline int museCmd(const char* text, uint8_t* out, int cap) {
  const int n = (int)strlen(text);
  if (n + 2 > cap) return 0;
  out[0] = (uint8_t)(n + 1);
  memcpy(out + 1, text, (size_t)n);
  out[n + 1] = 0x0A;
  return n + 2;
}
// 'd' starts streaming, 'h' halts it, 'k' keeps the link alive, 'v1' asks for the version.
// A preset decides which characteristics produce data at all: p21 is the usual one for EEG plus
// PPG on a Muse 2 or S. Sending 'd' without first choosing a preset is the other common way to
// get a connection that streams nothing.
inline int museCmdStart(uint8_t* out, int cap) { return museCmd("d", out, cap); }
inline int museCmdHalt(uint8_t* out, int cap) { return museCmd("h", out, cap); }
inline int museCmdKeepAlive(uint8_t* out, int cap) { return museCmd("k", out, cap); }
inline int museCmdPreset(const char* preset, uint8_t* out, int cap) {
  char buf[8];
  snprintf(buf, sizeof buf, "p%s", preset);
  return museCmd(buf, out, cap);
}

// ---- EEG ------------------------------------------------------------------------------------------
// 16-bit index then twelve 12-bit samples, big-endian, tightly packed: two samples per three bytes.
struct MuseEegPacket {
  bool ok;
  uint16_t index;
  float uv[MUSE_EEG_PER_PKT];
  uint16_t raw[MUSE_EEG_PER_PKT];
};

inline bool museEegParse(const uint8_t* p, int len, MuseEegPacket& out) {
  out = MuseEegPacket{};
  if (!p || len < 2 + (MUSE_EEG_PER_PKT * 12 + 7) / 8) return false;   // 2 + 18 = 20 bytes
  out.index = (uint16_t)((p[0] << 8) | p[1]);
  const uint8_t* s = p + 2;
  for (int k = 0; k < MUSE_EEG_PER_PKT; k++) {
    const int tri = k / 2;            // every pair of samples lives in three bytes
    const uint8_t a = s[tri * 3], b = s[tri * 3 + 1], c = s[tri * 3 + 2];
    const uint16_t v = (k & 1) ? (uint16_t)(((b & 0x0F) << 8) | c)
                               : (uint16_t)((a << 4) | (b >> 4));
    out.raw[k] = v;
    out.uv[k] = MUSE_EEG_UV_PER_LSB * ((float)v - (float)MUSE_EEG_MID);
  }
  out.ok = true;
  return true;
}

// A 12-bit converter pinned at either end is not a small signal, it is an electrode that has come
// off or a wearer who moved. Treated as a fault rather than a reading.
inline bool museEegRailed(uint16_t raw) { return raw <= 2 || raw >= 4093; }

// ---- PPG ------------------------------------------------------------------------------------------
// 16-bit index then six 24-bit samples, byte aligned. Same 20-byte length as an EEG packet and an
// entirely different layout - only the characteristic says which is which.
struct MusePpgPacket {
  bool ok;
  uint16_t index;
  uint32_t v[MUSE_PPG_PER_PKT];
};

inline bool musePpgParse(const uint8_t* p, int len, MusePpgPacket& out) {
  out = MusePpgPacket{};
  if (!p || len < 2 + MUSE_PPG_PER_PKT * 3) return false;              // 2 + 18 = 20 bytes
  out.index = (uint16_t)((p[0] << 8) | p[1]);
  for (int k = 0; k < MUSE_PPG_PER_PKT; k++) {
    const uint8_t* s = p + 2 + k * 3;
    out.v[k] = ((uint32_t)s[0] << 16) | ((uint32_t)s[1] << 8) | (uint32_t)s[2];
  }
  out.ok = true;
  return true;
}

// ---- telemetry ----------------------------------------------------------------------------------
// Five 16-bit words: an index, then the battery as a value over 512, a fuel-gauge reading, the
// supply voltage and the temperature.
struct MuseTelemetry {
  bool ok;
  uint16_t index;
  float batteryPct;
  float fuelMv;
  uint16_t adc;
  int16_t tempC;
};

inline bool museTelemetryParse(const uint8_t* p, int len, MuseTelemetry& out) {
  out = MuseTelemetry{};
  if (!p || len < 10) return false;
  uint16_t w[5];
  for (int i = 0; i < 5; i++) w[i] = (uint16_t)((p[i * 2] << 8) | p[i * 2 + 1]);
  out.index = w[0];
  out.batteryPct = (float)w[1] / 512.f;
  out.fuelMv = (float)w[2] * 2.2f;
  out.adc = w[3];
  out.tempC = (int16_t)w[4];
  out.ok = true;
  return true;
}

// ---- packet accounting ----------------------------------------------------------------------------
// The index counts packets, not samples, and wraps at 16 bits. A gap means notifications were
// dropped - which matters for EEG because the band powers below are computed against a sample rate
// that assumes none were. Returns how many packets went missing since the last one.
inline int museGap(uint16_t prev, uint16_t now, bool havePrev) {
  if (!havePrev) return 0;
  return (int)(uint16_t)(now - prev - 1);
}

}  // namespace mg
