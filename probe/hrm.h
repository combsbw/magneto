// hrm.h - the Bluetooth Heart Rate Measurement characteristic (0x2A37), parsed.
//
// A chest strap is a better source of beat timing than anything optical: it measures the ECG and
// reports the R-to-R interval the strap itself detected, at 1/1024 s resolution, which is finer
// than this board could resolve from a 500 SPS trace. For HRV - where the whole measurement IS the
// interval - that difference matters more than it looks.
//
// The payload is variable length. Heart rate is 8 or 16 bits depending on a flag, two optional
// fields may or may not be there, and several RR intervals can arrive in one notification because
// the strap sends on its own schedule rather than once per beat. Parsing it with fixed offsets
// works until the day it does not.
//
// Field order and flag bits are from the Bluetooth SIG characteristic definition:
//   bit 0    heart rate value format: 0 = uint8, 1 = uint16
//   bits 1-2 sensor contact: 0,1 = not supported, 2 = supported/no contact, 3 = contact
//   bit 3    energy expended present (uint16, kilojoules)
//   bit 4    one or more RR intervals present (uint16 each, units of 1/1024 s)
//   bits 5-7 reserved
//
// Pure C++, no Arduino headers; test/host_test.cpp drives it with real packet shapes.
#pragma once
#include <stdint.h>

namespace mg {

static const uint16_t BLE_UUID_HRS = 0x180D;      // Heart Rate service
static const uint16_t BLE_UUID_HRM = 0x2A37;      // Heart Rate Measurement characteristic
static const uint16_t BLE_UUID_BAS = 0x180F;      // Battery service
static const uint16_t BLE_UUID_BAT_LVL = 0x2A19;  // Battery Level

enum HrmContact : uint8_t { HRM_CONTACT_UNSUPPORTED = 0, HRM_CONTACT_NONE = 2, HRM_CONTACT_OK = 3 };

static const int HRM_RR_MAX = 8;        // more than any strap sends in one notification

struct HrmPacket {
  bool ok;              // the payload was long enough for everything its flags claimed
  uint16_t bpm;
  uint8_t contact;      // HrmContact, as reported
  bool contactKnown;    // ... and whether the strap supports saying so at all
  bool energyPresent;
  uint16_t energyKj;
  int rrN;
  float rrMs[HRM_RR_MAX];
};

// Returns false for a truncated or malformed payload rather than reporting whatever happened to be
// in the buffer. A short packet is not a packet with zeros in it.
inline bool hrmParse(const uint8_t* p, int len, HrmPacket& out) {
  out = HrmPacket{};
  if (!p || len < 2) return false;
  const uint8_t flags = p[0];
  int i = 1;

  if (flags & 0x01) {                       // uint16 heart rate
    if (i + 2 > len) return false;
    out.bpm = (uint16_t)(p[i] | ((uint16_t)p[i + 1] << 8));
    i += 2;
  } else {
    if (i + 1 > len) return false;
    out.bpm = p[i];
    i += 1;
  }

  const uint8_t contact = (uint8_t)((flags >> 1) & 0x03);
  out.contact = contact;
  out.contactKnown = contact >= 2;          // 0 and 1 both mean the strap does not report it

  if (flags & 0x08) {                       // energy expended, kilojoules
    if (i + 2 > len) return false;
    out.energyPresent = true;
    out.energyKj = (uint16_t)(p[i] | ((uint16_t)p[i + 1] << 8));
    i += 2;
  }

  if (flags & 0x10) {
    // Whatever is left is RR intervals, two bytes each. A strap sends however many beats happened
    // since the last notification, so this is one to four in practice - never assume exactly one.
    while (i + 2 <= len && out.rrN < HRM_RR_MAX) {
      const uint16_t raw = (uint16_t)(p[i] | ((uint16_t)p[i + 1] << 8));
      i += 2;
      out.rrMs[out.rrN++] = (float)raw * (1000.f / 1024.f);   // 1/1024 s, not milliseconds
    }
    // A trailing odd byte means the packet is not what its flags said it was.
    if (i != len) return false;
  }

  out.ok = true;
  return true;
}

}  // namespace mg
