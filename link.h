// link.h - the wire format between the Magneto controller and its measurement probe.
//
// The two boards talk over ESP-NOW: connectionless, no association, a few hundred microseconds per
// packet, and it keeps working when the Wi-Fi network does not. That last property is why the
// safety path can lean on it - but it also means nothing underneath guarantees delivery, so every
// frame is self-contained, carries its own sequence number, and is checked here rather than
// trusted. A controller that stops hearing a probe must be able to tell that apart from a probe
// that is reporting something safe, which is what LinkWatch is for.
//
// Pure C++ with no Arduino or ESP-IDF headers, so test/host_test.cpp covers the whole format.
#pragma once
#include <stddef.h>
#include <stdint.h>

namespace mg {

static const uint8_t LINK_MAGIC = 0xB7;
// Version 2 added measured pulse timing to the telemetry frame and a bio frame beside it. A
// mismatched pair rejects cleanly on the version rather than reading a shorter struct as a longer
// one, which is the only kind of wire-format bug that produces plausible numbers.
static const uint8_t LINK_VER = 2;
static const int LINK_MAC = 6;

enum LinkKind : uint8_t { LINK_NONE = 0, LINK_TELEM = 1, LINK_STATE = 2, LINK_HELLO = 3, LINK_BIO = 4 };

// What a telemetry frame is allowed to claim. A probe says which of its channels are real; the
// controller must never read a field whose bit is clear, because an unfitted probe reports 0.
enum LinkFlag : uint16_t {
  LF_COIL_T = 1 << 0,      // coil-face temperature is a real reading
  LF_FET_T  = 1 << 1,      // MOSFET temperature is a real reading
  LF_COIL_R = 1 << 2,      // coil dT/dt has enough history to be meaningful
  LF_FET_R  = 1 << 3,
  LF_FIELD  = 1 << 4,      // the field summary is real
  LF_FREQ   = 1 << 5,      // the measured frequency is real
  LF_FAULT  = 1 << 6,      // the probe itself is unhappy; the controller should not start
  LF_PULSE  = 1 << 7,      // the measured pulse timing is real
};

// The same idea for the bio frame: a probe with no oximeter must never look like a reading of
// zero percent saturation on the controller's side.
enum LinkBioFlag : uint16_t {
  LB_HR    = 1 << 0,       // a heart rate, from whichever instrument found it
  LB_HRV   = 1 << 1,       // the interval statistics are over consistent intervals
  LB_SPO2  = 1 << 2,       // every precondition for a saturation held
  LB_PERF  = 1 << 3,       // a perfusion index
  LB_EEG   = 1 << 4,       // at least one electrode was good
  LB_PAT   = 1 << 5,       // the pairings are consistent
  LB_ECG   = 1 << 6,       // the local ECG front end is running
};

// CRC-16/CCITT-FALSE. Small, and catches the bit errors a radio actually produces.
inline uint16_t linkCrc(const uint8_t* p, size_t n) {
  uint16_t c = 0xFFFF;
  for (size_t i = 0; i < n; i++) {
    c ^= (uint16_t)p[i] << 8;
    for (int b = 0; b < 8; b++) c = (c & 0x8000) ? (uint16_t)((c << 1) ^ 0x1021) : (uint16_t)(c << 1);
  }
  return c;
}

// Every frame starts with this, so a receiver can reject a foreign or mismatched packet before it
// reads anything it would have to trust.
struct __attribute__((packed)) LinkHead {
  uint8_t magic;
  uint8_t ver;
  uint8_t kind;
  uint8_t pad;
  uint32_t seq;
};

// probe -> controller
struct __attribute__((packed)) LinkTelem {
  LinkHead h;
  uint16_t flags;
  uint16_t pad2;
  uint32_t upMs;           // the probe's own uptime, so a restart is visible as a step backwards
  float tCoilF, tFetF;     // Fahrenheit, matching the controller's internal units
  float dtdtCoilF, dtdtFetF;
  float bPeakUt, bAvgUt;   // field summary
  float dbdtMax;           // mT/s
  float hz;                // measured drive frequency
  uint32_t onUs, perUs;    // measured pulse width and period, recovered from the field itself
  uint32_t cycles;         // pulses counted since the probe's last reset
  uint16_t crc;
};

// probe -> controller, once a second: the simplified bio summary the controller's page shows
// beside the coil numbers. Everything here is a conclusion, not a waveform - the probe's own page
// is where the traces live.
struct __attribute__((packed)) LinkBio {
  LinkHead h;
  uint16_t flags;
  uint16_t pad2;
  float bpm;
  float rmssdMs, sdnnMs;
  float spo2, perfusionPct;
  float eegAlphaRel;       // alpha as a fraction of 1-44 Hz, averaged over good electrodes
  uint8_t eegGood;         // how many electrodes were worth using
  uint8_t src;             // which instrument the heart rate came from, LinkBioSrc
  uint16_t pad3;
  float patMs, pwv;
  float ecgUvRms;          // the local front end's signal amplitude, microvolts
  uint16_t crc;
};

// Where a heart rate came from matters: a chest strap's intervals are better than an optical
// pulse's, which are better than a band-passed ECG trace's, and the page should say which.
enum LinkBioSrc : uint8_t { LBS_NONE = 0, LBS_STRAP = 1, LBS_ECG = 2, LBS_PPG = 3, LBS_MUSE = 4 };

// controller -> probe: enough for the probe to label and correlate what it is recording
struct __attribute__((packed)) LinkState {
  LinkHead h;
  uint8_t state;           // mg::State
  uint8_t stage;           // 0-based, 0xFF when none
  uint16_t flags;
  float hz, pwUs;
  float elapsed, total;    // seconds
  uint16_t crc;
};

template <typename T>
inline void linkSeal(T& f, LinkKind kind, uint32_t seq) {
  f.h.magic = LINK_MAGIC;
  f.h.ver = LINK_VER;
  f.h.kind = (uint8_t)kind;
  f.h.pad = 0;
  f.h.seq = seq;
  f.crc = linkCrc((const uint8_t*)&f, sizeof(T) - sizeof(uint16_t));
}

template <typename T>
inline bool linkOk(const void* data, int len, LinkKind kind) {
  if (!data || len != (int)sizeof(T)) return false;
  const T* f = (const T*)data;
  if (f->h.magic != LINK_MAGIC || f->h.ver != LINK_VER || f->h.kind != (uint8_t)kind) return false;
  return f->crc == linkCrc((const uint8_t*)f, sizeof(T) - sizeof(uint16_t));
}

// ---- freshness ---------------------------------------------------------------------------------
// Telemetry that has stopped arriving is not telemetry that says everything is fine. This is the
// controller's view of one probe: when it last spoke, whether it is still inside its deadline, and
// whether it restarted (which invalidates any rate-of-change history built from its readings).
struct LinkWatch {
  bool ever = false;
  bool up = false;
  uint32_t lastMs = 0;
  uint32_t lastSeq = 0;
  uint32_t lastUpMs = 0;
  uint32_t lost = 0;        // frames the sequence numbers say never arrived
  bool restarted = false;   // set for one step when the peer's uptime goes backwards

  void reset() { *this = LinkWatch(); }

  // A frame arrived and passed linkOk(). Returns false if it is older than one already seen.
  bool onFrame(uint32_t nowMs, uint32_t seq, uint32_t peerUpMs) {
    restarted = ever && peerUpMs < lastUpMs;
    if (ever && !restarted) {
      const int32_t d = (int32_t)(seq - lastSeq);
      if (d <= 0) return false;                 // a duplicate or a straggler
      if (d > 1) lost += (uint32_t)(d - 1);
    }
    if (restarted) { lost = 0; }
    ever = true;
    up = true;
    lastMs = nowMs;
    lastSeq = seq;
    lastUpMs = peerUpMs;
    return true;
  }

  // Call on a timer. The link is down once nothing has arrived inside the deadline.
  void step(uint32_t nowMs, uint32_t timeoutMs) {
    if (!ever) { up = false; return; }
    up = (uint32_t)(nowMs - lastMs) < timeoutMs;
  }

  uint32_t ageMs(uint32_t nowMs) const { return ever ? (uint32_t)(nowMs - lastMs) : 0xFFFFFFFFu; }
};

}  // namespace mg
