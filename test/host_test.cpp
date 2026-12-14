// host_test.cpp - PC tests of the treatment engine, the settings parser and the update helpers.
//   g++ -std=c++11 -Wall -Wextra -O1 -I. test/host_test.cpp -o test/host_test && test/host_test
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "../engine.h"
#include "../json.h"
#include "../config.h"
#include "../ghupdate.h"
#include "../netprobe.h"
#include "../batt.h"
#include "../link.h"
#include "../probe/pickup.h"
#include "../probe/pcfg.h"
#include "../probe/ads.h"
#include "../probe/bio.h"
#include "../probe/beat.h"
#include "../probe/max3010x.h"
#include "../probe/ppg.h"
#include "../probe/hrm.h"
#include "../probe/hrv.h"
#include "../probe/muse.h"
#include "../probe/eeg.h"
#include "../probe/ptt.h"
#include <cmath>
#include <initializer_list>

static int failures = 0;

#define CHECK(cond)                                                     \
  do {                                                                  \
    if (!(cond)) {                                                      \
      printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);            \
      failures++;                                                       \
    }                                                                   \
  } while (0)

static bool near(double a, double b, double eps = 1e-6) { return a > b - eps && a < b + eps; }

static void testPeriod() {
  CHECK(mg::periodUs(0.f) == 0);
  CHECK(mg::periodUs(10.f) == 100000);
  CHECK(mg::periodUs(250.f) == 4000);
  CHECK(mg::periodUs(0.1f) == 10000000);
  CHECK(near(mg::dutyOf(10.f, 100.f), 0.001));
  CHECK(near(mg::dutyOf(0.f, 100.f), 0.0));
  CHECK(near(mg::dutyOf(10.f, 200000.f), 1.0));   // pw past the period clamps to DC
  CHECK(mg::snapHz(123.456f) == 123.5f);
  CHECK(mg::snapHz(999.f) == 250.f);
}

// The two promises the pulse-width slider makes: nothing above the ceiling ever reaches the coil,
// and no setting can ask for a pulse as long as its own period (which would be DC, not a pulse).
static void testPwCap() {
  CHECK(mg::pwCapUs(0.f) == 0.f);                 // parked
  CHECK(mg::pwCapUs(10.f) == 99999.f);            // 100 ms period
  CHECK(mg::pwCapUs(250.f) == 3999.f);            // 4 ms period

  // the ceiling is the maximum, exactly
  CHECK(mg::pwFor(10.f, 5000.f, 1000.f) == 1000.f);
  CHECK(mg::pwFor(10.f, 1000.f, 1000.f) == 1000.f);
  CHECK(mg::pwFor(10.f, 999.f, 1000.f) == 999.f);
  CHECK(mg::pwFor(10.f, 1e9f, 1000.f) == 1000.f);

  // no ceiling: the period still caps it, and never equals the period
  CHECK(mg::pwFor(10.f, 500000.f, 0.f) == 99999.f);
  CHECK(mg::pwFor(200.f, 500000.f, 0.f) == 4999.f);
  CHECK(mg::pwFor(0.f, 100.f, 0.f) == 0.f);

  // the bug this closes: a pulse set at a low frequency, then the frequency raised
  CHECK(mg::pwFor(10.f, 10000.f, 0.f) == 10000.f);
  CHECK(mg::pwFor(200.f, 10000.f, 0.f) == 4999.f);
  for (float hz = 0.1f; hz <= 250.f; hz += 0.7f) {
    float pw = mg::pwFor(hz, 500000.f, 0.f);
    CHECK(pw < (float)mg::periodUs(hz));          // always an off phase
    CHECK(mg::dutyOf(hz, pw) < 1.f);
  }
  // a ceiling never lets anything through above itself, at any frequency
  for (float hz = 0.1f; hz <= 250.f; hz += 1.3f) {
    CHECK(mg::pwFor(hz, 500000.f, 250.f) <= 250.f);
  }
}

static void testWindows() {
  mg::Plan p;
  p.n = 3;
  p.st[0] = mg::Stage{true, 10, 100, 60, {0, 0, 0}};
  p.st[1] = mg::Stage{true, 20, 50, 30, {0, 0, 0}};
  p.st[2] = mg::Stage{true, 5, 200, 10, {0, 0, 0}};
  mg::Window w[mg::WINDOW_MAX];
  double total;
  int n = mg::buildWindows(p, w, &total);
  CHECK(n == 3);
  CHECK(near(total, 100));
  CHECK(w[1].start == 60 && w[1].len == 30);

  // repeat stages 0..1 three times: 0 1 0 1 0 1 2
  p.repFrom = 0; p.repTo = 1; p.repN = 3;
  n = mg::buildWindows(p, w, &total);
  CHECK(n == 7);
  CHECK(near(total, 3 * 90 + 10));
  CHECK(w[2].stage == 0 && near(w[2].start, 90));
  CHECK(w[6].stage == 2 && near(w[6].start, 270));

  // an open-ended stage ends the unroll
  p.st[1].sec = 0;
  n = mg::buildWindows(p, w, &total);
  CHECK(total == 0);
  CHECK(w[n - 1].len <= 0);
  CHECK(w[n - 1].stage == 1);
}

static void testEngine() {
  mg::Engine e;
  mg::Plan p;
  p.n = 2;
  p.st[0] = mg::Stage{true, 10, 100, 60, {0, 0, 0}};
  p.st[1] = mg::Stage{true, 20, 50, 0, {0, 0, 0}};
  e.configure(p);
  CHECK(e.state == mg::ST_IDLE);
  int64_t us = 1000000;
  CHECK(e.start(us));
  float hz, pw;
  int si;
  double st;
  CHECK(e.drive(us + 1000000, &hz, &pw, &si, &st));
  CHECK(hz == 10.f && si == 0);
  CHECK(e.drive(us + 61 * 1000000LL, &hz, &pw, &si, &st));
  CHECK(hz == 20.f && si == 1);

  // live tune applies only inside the current window
  CHECK(e.tune(us + 61 * 1000000LL, 25.f, 40.f));
  CHECK(e.drive(us + 62 * 1000000LL, &hz, &pw, &si, &st));
  CHECK(hz == 25.f && pw == 40.f);

  // pause holds the clock
  CHECK(e.pause(us + 70 * 1000000LL));
  double t1 = e.elapsed(us + 70 * 1000000LL);
  double t2 = e.elapsed(us + 90 * 1000000LL);
  CHECK(near(t1, t2));
  CHECK(!e.drive(us + 90 * 1000000LL, &hz, &pw, &si, &st));
  CHECK(e.start(us + 90 * 1000000LL));            // resume
  CHECK(near(e.elapsed(us + 91 * 1000000LL), 71));

  // trip latches: stop() does not clear it, tripReset() does
  e.tripNow(us + 95 * 1000000LL, mg::TR_STUCK);
  CHECK(e.state == mg::ST_TRIP);
  e.stop();
  CHECK(e.state == mg::ST_TRIP);
  e.tripReset();
  CHECK(e.state == mg::ST_IDLE && e.trip == mg::TR_NONE);

  // a timed plan finishes
  p.st[1].sec = 10;
  e.configure(p);
  CHECK(e.start(us));
  CHECK(!e.drive(us + 71 * 1000000LL, &hz, &pw, &si, &st));
  e.finish();
  CHECK(e.state == mg::ST_DONE);
}

// A settings push that changes nothing must leave a running plan - and its live tune - alone.
static void testSamePlan() {
  mg::Plan a;
  a.n = 2;
  a.st[0] = mg::Stage{true, 10, 100, 60, {1, 2, 3}};
  a.st[1] = mg::Stage{true, 20, 50, 30, {4, 5, 6}};
  mg::Plan b = a;
  CHECK(mg::samePlan(a, b));
  b.st[1].pwUs = 51;                       CHECK(!mg::samePlan(a, b));
  b = a; b.st[0].col.g = 9;                CHECK(!mg::samePlan(a, b));
  b = a; b.repN = 3;                       CHECK(!mg::samePlan(a, b));
  b = a; b.n = 1;                          CHECK(!mg::samePlan(a, b));
  // stages past n are not part of the plan
  b = a; b.st[3] = mg::Stage{true, 99, 9, 9, {0, 0, 0}};  CHECK(mg::samePlan(a, b));

  // configure() drops a live override, because it renumbers the windows the override indexes into
  mg::Engine e;
  e.configure(a);
  int64_t us = 1000000;
  CHECK(e.start(us));
  CHECK(e.tune(us, 25.f, 40.f));
  CHECK(e.tuneWin >= 0);
  e.configure(a);
  CHECK(e.tuneWin == -1);
}

static void testBatt() {
  // divider maths: 100k/100k halves the pack, and the ADC's load makes it read low until corrected
  CHECK(near(mg::battPackV(2.10f, 100.f, 100.f, 0.f), 4.20f, 1e-4));
  const float loaded = mg::battPackV(2.10f, 100.f, 100.f, 100.f);
  CHECK(loaded > 4.20f);                       // the correction adds back what the ADC pulled down
  CHECK(loaded < 4.20f * 1.6f);                // 50k source against 100k: ~1.5x, not unbounded
  CHECK(near(mg::battPackV(1.50f, 100.f, 100.f, 0.f), 3.00f, 1e-4));
  CHECK(mg::battPackV(2.0f, 100.f, 0.f, 0.f) == 0.f);        // a nonsense divider reports nothing

  // the curve: ends pinned, monotonic, and genuinely non-linear through the flat middle
  CHECK(mg::battSocFromOcv(4.30f) == 1.f);
  CHECK(mg::battSocFromOcv(2.50f) == 0.f);
  CHECK(near(mg::battSocFromOcv(4.20f), 1.0f, 1e-3));
  CHECK(near(mg::battSocFromOcv(3.00f), 0.0f, 1e-3));
  float prev = -1.f;
  for (float v = 3.0f; v <= 4.2f; v += 0.02f) {
    const float s2 = mg::battSocFromOcv(v);
    CHECK(s2 >= prev - 1e-4f);                 // never goes backwards as voltage rises
    prev = s2;
  }
  // 3.7 V is near half charge, which a 3.0-4.2 linear map would call 58%
  CHECK(mg::battSocFromOcv(3.70f) > 0.40f && mg::battSocFromOcv(3.70f) < 0.56f);

  // load compensation: the same pack under load must not read as flatter than at rest
  CHECK(mg::battSoc(3.60f, 0.0f, 0.15f) < mg::battSoc(3.60f, 1.0f, 0.15f));
  CHECK(near(mg::battSoc(3.60f, 0.0f, 0.15f), mg::battSocFromOcv(3.60f), 1e-5));

  // trend: silent until it has seen enough, then projects from the measured slope
  mg::BattTrend t;
  CHECK(t.secondsLeft(0.8f, 0.05f, 60000) < 0.f);            // nothing seen yet
  uint32_t ms = 0;
  float soc = 1.0f;
  const float perSec = 1.0f / 3600.f;                        // a flat hour from full to empty
  for (int i = 0; i < 40; i++) { t.push(ms, soc); ms += 1000; soc -= perSec; }
  CHECK(t.count() == 40);
  CHECK(near(t.slopePerSec(), perSec, 1e-6));
  const float left = t.secondsLeft(soc, 0.f, 10000);
  CHECK(left > 0.f);
  CHECK(near(left, soc / perSec, 60.0));                     // ~an hour minus what already elapsed
  // a floor above the present charge is already reached
  CHECK(t.secondsLeft(0.10f, 0.20f, 10000) == 0.f);
  // too short a window is never reported, however clean the data
  CHECK(t.secondsLeft(soc, 0.f, 10u * 60u * 1000u) < 0.f);

  // a charging pack has no finish line
  mg::BattTrend up;
  ms = 0; soc = 0.3f;
  for (int i = 0; i < 40; i++) { up.push(ms, soc); ms += 1000; soc += perSec; }
  CHECK(up.slopePerSec() < 0.f);
  CHECK(up.secondsLeft(soc, 0.f, 10000) < 0.f);

  // samples faster than 1 Hz are dropped rather than skewing the fit
  mg::BattTrend fast;
  for (int i = 0; i < 20; i++) fast.push(i * 100, 0.5f);   // 20 calls across 1.9 s
  CHECK(fast.count() == 2);                                 // only t=0 and t=1000 are kept

  // slope -> average current against the rated capacity
  CHECK(near(mg::battAmpsFromSlope(perSec, 1100.f), 1.1f, 1e-3));   // full pack in one hour = 1.1 A
  CHECK(mg::battAmpsFromSlope(0.f, 1100.f) == 0.f);
  CHECK(mg::battAmpsFromSlope(perSec, 0.f) == 0.f);
}

static void testLink() {
  // ---- the bio frame ----
  // It rides the same link as telemetry but is a different kind, and a receiver must never accept
  // one for the other: they are different sizes carrying different meanings at the same offsets.
  mg::LinkBio b = {};
  b.flags = mg::LB_HR | mg::LB_SPO2 | mg::LB_PAT;
  b.bpm = 61.5f;
  b.spo2 = 96.f;
  b.patMs = 214.f;
  b.src = mg::LBS_STRAP;
  mg::linkSeal(b, mg::LINK_BIO, 7);
  CHECK(mg::linkOk<mg::LinkBio>(&b, sizeof b, mg::LINK_BIO));
  CHECK(!mg::linkOk<mg::LinkBio>(&b, sizeof b, mg::LINK_TELEM));     // right frame, wrong kind
  CHECK(!mg::linkOk<mg::LinkTelem>(&b, sizeof b, mg::LINK_TELEM));   // and never as telemetry
  CHECK(!mg::linkOk<mg::LinkBio>(&b, sizeof b - 1, mg::LINK_BIO));   // truncated
  {
    mg::LinkBio bad = b;
    bad.bpm = 200.f;                                                  // one field changed
    CHECK(!mg::linkOk<mg::LinkBio>(&bad, sizeof bad, mg::LINK_BIO));  // ... and the seal catches it
  }
  CHECK(b.h.ver == mg::LINK_VER && mg::LINK_VER == 2);

  // a sealed frame validates; one bit anywhere in it does not
  mg::LinkTelem t = {};
  t.flags = mg::LF_COIL_T | mg::LF_FET_T;
  t.tCoilF = 101.5f; t.tFetF = 128.25f; t.upMs = 5000;
  // the measured pulse timing added in version 2
  t.flags |= mg::LF_PULSE;
  t.onUs = 420; t.perUs = 80000; t.cycles = 1234;
  mg::linkSeal(t, mg::LINK_TELEM, 42);
  CHECK(mg::linkOk<mg::LinkTelem>(&t, sizeof t, mg::LINK_TELEM));
  CHECK(t.onUs == 420 && t.perUs == 80000 && t.cycles == 1234);
  CHECK(!mg::linkOk<mg::LinkTelem>(&t, sizeof t, mg::LINK_BIO));
  // A frame from a version-1 peer is rejected on the version, not read as a shorter struct - the
  // one kind of wire-format bug that produces plausible numbers rather than obvious nonsense.
  {
    mg::LinkTelem old1 = t;
    old1.h.ver = 1;
    CHECK(!mg::linkOk<mg::LinkTelem>(&old1, sizeof old1, mg::LINK_TELEM));
  }
  CHECK(!mg::linkOk<mg::LinkTelem>(&t, sizeof t, mg::LINK_STATE));     // right frame, wrong kind
  CHECK(!mg::linkOk<mg::LinkTelem>(&t, (int)sizeof t - 1, mg::LINK_TELEM));
  CHECK(!mg::linkOk<mg::LinkTelem>(nullptr, sizeof t, mg::LINK_TELEM));
  for (size_t i = 0; i < sizeof t; i++) {                              // every byte is covered
    ((uint8_t*)&t)[i] ^= 0x01;
    CHECK(!mg::linkOk<mg::LinkTelem>(&t, sizeof t, mg::LINK_TELEM));
    ((uint8_t*)&t)[i] ^= 0x01;
  }
  CHECK(mg::linkOk<mg::LinkTelem>(&t, sizeof t, mg::LINK_TELEM));      // and it still passes after

  // a frame from a newer protocol is refused rather than misread
  t.h.ver = mg::LINK_VER + 1;
  t.crc = mg::linkCrc((const uint8_t*)&t, sizeof t - sizeof(uint16_t));
  CHECK(!mg::linkOk<mg::LinkTelem>(&t, sizeof t, mg::LINK_TELEM));

  mg::LinkState st = {};
  st.state = 1; st.stage = 0; st.hz = 10.f; st.pwUs = 100.f; st.total = 1800.f;
  mg::linkSeal(st, mg::LINK_STATE, 7);
  CHECK(mg::linkOk<mg::LinkState>(&st, sizeof st, mg::LINK_STATE));
  CHECK(!mg::linkOk<mg::LinkState>(&st, sizeof st, mg::LINK_TELEM));

  // ---- freshness: silence is not consent ----
  mg::LinkWatch w;
  CHECK(!w.up && !w.ever);
  w.step(1000, 1500);
  CHECK(!w.up);                                   // never heard from: down, not "fine"
  CHECK(w.ageMs(1000) == 0xFFFFFFFFu);

  CHECK(w.onFrame(1000, 1, 100));
  w.step(1000, 1500);
  CHECK(w.up && w.ever && w.lost == 0);
  w.step(2400, 1500);
  CHECK(w.up);                                    // inside the deadline
  w.step(2600, 1500);
  CHECK(!w.up);                                   // past it: the link is down

  // gaps are counted, duplicates and stragglers are dropped
  mg::LinkWatch g;
  CHECK(g.onFrame(0, 10, 1000));
  CHECK(!g.onFrame(10, 10, 1000));                // duplicate
  CHECK(!g.onFrame(20, 9, 1000));                 // older than one already seen
  CHECK(g.onFrame(30, 13, 1030));
  CHECK(g.lost == 2);                             // 11 and 12 never arrived
  CHECK(!g.restarted);

  // a probe that restarts resets the history rather than reporting a huge loss
  CHECK(g.onFrame(40, 1, 5));
  CHECK(g.restarted);
  CHECK(g.lost == 0);
  CHECK(g.onFrame(50, 2, 15));
  CHECK(!g.restarted);
}

// A pickup coil measures dB/dt, not B. These check the three pieces that recover something useful
// from that: the scaling, the integrator that must not run away on an offset, and the lock-in.
static void testAds() {
  // ---- conversion ----
  // 24-bit two's complement, MSB first.
  CHECK(mg::adsCode24(0x00, 0x00, 0x01) == 1);
  CHECK(mg::adsCode24(0x7F, 0xFF, 0xFF) == 8388607);
  CHECK(mg::adsCode24(0xFF, 0xFF, 0xFF) == -1);
  CHECK(mg::adsCode24(0x80, 0x00, 0x00) == -8388608);

  // The factor of two that separates the two parts: the ADS1220 spans +/-VREF/gain, the ADS1256
  // spans +/-2*VREF/gain, so for the same reference and gain its LSB is twice as big. Getting this
  // backwards scales every reading by two, plausibly and silently.
  CHECK(near(mg::adsLsbVolts(mg::ADS_1220, 2.048f, 1.f), 2.048 / 8388608.0, 1e-12));
  CHECK(near(mg::adsLsbVolts(mg::ADS_1256, 2.5f, 1.f), 2.5 / 4194304.0, 1e-12));
  CHECK(near(mg::adsFsrVolts(mg::ADS_1220, 2.048f, 32.f), 2.048 / 32.0, 1e-7));
  CHECK(near(mg::adsFsrVolts(mg::ADS_1256, 2.5f, 32.f), 2.0 * 2.5 / 32.0, 1e-9));

  // Against the user's own ADS1220 capture: gain 1, internal 2.048 V reference, and code -90 came
  // out of the logger as -0.000022 V. 244 nV per count.
  CHECK(near(mg::adsVolts(mg::ADS_1220, -90, 2.048f, 1.f), -0.000022, 1e-6));
  CHECK(near(mg::adsVolts(mg::ADS_1220, 106, 2.048f, 1.f), 0.000026, 1e-6));

  CHECK(mg::adsSaturated(8388607) && mg::adsSaturated(-8388608));
  CHECK(!mg::adsSaturated(1000000));

  // ---- ADS1220 commands (SBAS501D Table 8-7) ----
  // "the command to read three bytes (nn = 10b) starting at register 1 (rr = 01b) is 0010 0110b"
  CHECK(mg::ads1220Rreg(1, 3) == 0x26);
  CHECK(mg::ads1220Wreg(0, 4) == 0x43);          // all four registers in one go
  CHECK(mg::ads1220Wreg(2, 1) == 0x48);
  CHECK(mg::ADS1220_RESET == 0x06 && mg::ADS1220_START == 0x08 && mg::ADS1220_RDATA == 0x10);

  // ---- ADS1220 registers (Tables 8-10 to 8-14) ----
  CHECK(mg::ads1220Reg0(0x0, 0, false) == 0x00);                       // reset state
  CHECK(mg::ads1220Reg0(0x5, 5, false) == 0x5A);                       // AIN2-AIN3, gain 32
  CHECK(mg::ads1220Reg0(0x8, 0, true) == 0x81);                        // AIN0-AVSS, gain 1, PGA off
  CHECK(mg::ads1220Reg1(5, mg::ADS1220_MODE_NORMAL, true, false, false) == 0xA4);   // 600 SPS, continuous
  CHECK(mg::ads1220Reg1(0, mg::ADS1220_MODE_TURBO, true, false, false) == 0x14);
  CHECK(mg::ads1220Reg2(mg::ADS1220_VREF_INT, mg::ADS1220_FIR_BOTH, false, 0) == 0x10);
  CHECK(mg::ads1220Reg3(0, 0, true) == 0x02);

  // gain index <-> gain, and which gains may bypass the PGA
  CHECK(mg::ads1220GainFor(0) == 1.f && mg::ads1220GainFor(7) == 128.f);
  CHECK(mg::ads1220GainIdx(32.f) == 5 && mg::ads1220GainIdx(1.f) == 0);
  CHECK(mg::ads1220CanBypass(2) && !mg::ads1220CanBypass(3));

  // rates (Table 8-12): the DR index means a different rate in each operating mode
  CHECK(mg::ads1220Rate(mg::ADS1220_MODE_NORMAL, 0) == 20.f);
  CHECK(mg::ads1220Rate(mg::ADS1220_MODE_NORMAL, 6) == 1000.f);
  CHECK(mg::ads1220Rate(mg::ADS1220_MODE_TURBO, 6) == 2000.f);
  CHECK(mg::ads1220Rate(mg::ADS1220_MODE_DUTY, 0) == 5.f);
  CHECK(mg::ads1220Rate(mg::ADS1220_MODE_NORMAL, 7) == 0.f);           // reserved, not a rate
  CHECK(mg::ads1220Rate(mg::ADS1220_MODE_NORMAL, mg::ads1220DrFor(mg::ADS1220_MODE_NORMAL, 500.f)) == 600.f);
  CHECK(mg::ads1220Rate(mg::ADS1220_MODE_TURBO, mg::ads1220DrFor(mg::ADS1220_MODE_TURBO, 2000.f)) == 2000.f);

  // ---- ADS1256 (SBAS288K Tables 23, 24) ----
  CHECK(mg::ads1256Rreg(3) == 0x13 && mg::ads1256Wreg(3) == 0x53);
  CHECK(mg::ADS1256_SYNC == 0xFC && mg::ADS1256_RESET == 0xFE && mg::ADS1256_RDATAC == 0x03);
  CHECK(mg::ads1256Mux(0, 1) == 0x01);                                  // the reset value
  CHECK(mg::ads1256Mux(2, mg::ADS1256_AINCOM) == 0x28);                 // AIN2 single-ended
  CHECK(mg::ads1256Adcon(0, 0, 5) == 0x05);                             // gain 32, no clock out
  CHECK(mg::ads1256GainFor(5) == 32.f && mg::ads1256GainFor(6) == 64.f && mg::ads1256GainFor(7) == 64.f);
  // DRATE is a byte code, not an index, and an invalid one is undefined behaviour in the part
  CHECK(mg::ads1256RateFor(1000.f).code == 0xA1);
  CHECK(mg::ads1256RateFor(60.f).code == 0x72);
  CHECK(mg::ads1256RateFor(30000.f).code == 0xF0);
  CHECK(mg::ads1256RateOf(0x63) == 50.f);
  CHECK(mg::ads1256RateOf(0x99) == 0.f);                                // not a documented code

  // ---- the PGA's common-mode window (SBAS501D 8.3.2.1) ----
  // The datasheet's own worked example: AVDD 3.3, gain 16, VREF 2.5 external, full-scale input
  // +/-0.156 V gives 1.45 V <= VCM <= 1.85 V.
  float lo = 0, hi = 0;
  CHECK(mg::adsVcmWindow(3.3f, 0.f, 16.f, 2.5f / 16.f, &lo, &hi));
  CHECK(near(lo, 1.45, 0.01) && near(hi, 1.85, 0.01));
  // ... and the same example with the input limited to +/-0.1 V relaxes it to 1.0 V to 2.3 V
  CHECK(mg::adsVcmWindow(3.3f, 0.f, 16.f, 0.1f, &lo, &hi));
  CHECK(near(lo, 1.0, 0.01) && near(hi, 2.3, 0.01));
  // A gain high enough and a signal large enough leave no window at all, which is the real answer
  // to "why does it read a rail".
  CHECK(!mg::adsVcmWindow(3.3f, 0.f, 128.f, 0.05f, &lo, &hi));
  // At biopotential amplitudes the quarter-supply floor is what binds, not the signal.
  CHECK(mg::adsVcmWindow(3.3f, 0.f, 128.f, 5e-3f, &lo, &hi));
  CHECK(near(lo, 0.825, 0.001));
}

static void testBio() {
  // ---- the presets are self-consistent ----
  for (uint8_t k = mg::BIO_ECG; k <= mg::BIO_EEG; k++) {
    const mg::BioPreset p = mg::bioPreset(k);
    CHECK(p.kind == k);
    CHECK(p.hpHz > 0.f && p.lpHz > p.hpHz);
    CHECK(p.typUv > 0.f && p.maxUv >= p.typUv);
    CHECK(p.sps >= 4.f * p.lpHz);                       // the rate actually resolves the band
    // The gain must leave the largest expected signal inside full scale, with headroom.
    CHECK(mg::adsFsrVolts(mg::ADS_1220, 2.048f, p.gain) > 2.f * p.maxUv * 1e-6f);
  }
  CHECK(mg::bioPreset(mg::BIO_NONE).sps == 0.f);

  // ---- which modality fits which part ----
  // The ADS1220 tops out at 2 kSPS in turbo mode, so a 3 kHz nerve band is out of its reach. That
  // is a fact about the part, and the page has to say so rather than quietly resampling.
  CHECK(mg::bioFitsChip(mg::ADS_1220, mg::bioPreset(mg::BIO_ECG)));
  CHECK(mg::bioFitsChip(mg::ADS_1220, mg::bioPreset(mg::BIO_EMG)));
  CHECK(mg::bioFitsChip(mg::ADS_1220, mg::bioPreset(mg::BIO_EEG)));
  CHECK(!mg::bioFitsChip(mg::ADS_1220, mg::bioPreset(mg::BIO_ENG)));
  CHECK(mg::bioFitsChip(mg::ADS_1256, mg::bioPreset(mg::BIO_ENG)));
  CHECK(!mg::bioFitsChip(mg::ADS_NONE, mg::bioPreset(mg::BIO_ECG)));
  CHECK(mg::bioRateOn(mg::ADS_1220, mg::bioPreset(mg::BIO_EMG)) == 2000.f);
  CHECK(mg::bioRateOn(mg::ADS_1256, mg::bioPreset(mg::BIO_ENG)) == 15000.f);

  // ---- E12 ----
  CHECK(mg::e12Nearest(1.0f) == 1.0f);
  CHECK(near(mg::e12Nearest(2.4e-9), 2.2e-9, 1e-12));
  CHECK(near(mg::e12Nearest(30e-9), 33e-9, 1e-11));
  CHECK(mg::e12Nearest(0.f) == 0.f);

  // ---- front end ----
  // The differential corner uses BOTH series resistors - 1/(2*pi*2*Rs*Cdiff) - which is the factor
  // of two everybody drops. 10k and 2.2 nF is 3.6 kHz, not 7.2 kHz.
  CHECK(near(mg::bioDiffHz(10000.f, 2.2e-9f), 3617.0, 1.0));
  CHECK(near(mg::bioOnePoleHz(10000.f, 220e-12f), 72343.0, 50.0));
  CHECK(mg::bioDiffHz(0.f, 1e-9f) == 0.f);

  const mg::BioPreset ecg = mg::bioPreset(mg::BIO_ECG);
  const mg::BioFrontEnd f = mg::bioFrontEnd(ecg);
  // The differential low-pass lands above the band it protects, not inside it.
  CHECK(f.fDiffHz > ecg.lpHz && f.fDiffHz < ecg.lpHz * 4.f);
  // Common mode an order of magnitude above differential, so a cap mismatch between the legs
  // cannot turn mains hum into signal.
  CHECK(f.cCmF <= f.cDiffF / 8.f);
  CHECK(f.fCmHz > f.fDiffHz * 5.f);
  // AC coupling well below the band, so the analog corner is not what shapes the signal.
  CHECK(f.fHpHz > 0.f && f.fHpHz < ecg.hpHz / 2.f);
  // ... and every value is one that exists on a reel
  CHECK(mg::e12Nearest(f.cDiffF) == f.cDiffF);
  CHECK(mg::e12Nearest(f.cInF) == f.cInF);

  // A faster band asks for smaller capacitors, in both legs and in the same proportion.
  const mg::BioFrontEnd fe = mg::bioFrontEnd(mg::bioPreset(mg::BIO_EMG));
  CHECK(fe.cDiffF < f.cDiffF && fe.fDiffHz > f.fDiffHz);

  // ---- the converter's own floor (SBAS501D Table 7-1) ----
  CHECK(near(mg::ads1220NoiseUv(20.f, 1.f), 3.71, 1e-3));
  CHECK(near(mg::ads1220NoiseUv(1000.f, 128.f), 0.70, 1e-3));
  CHECK(near(mg::ads1220NoiseUv(600.f, 32.f), 1.14, 1e-3));
  CHECK(near(mg::ads1220NoiseUv(500.f, 32.f), 1.14, 1e-3));      // nearest tabulated rate
  // An ECG at 1 mV against about a microvolt of converter noise has enormous headroom; an EEG
  // rhythm at tens of microvolts has much less, and a nerve potential at 5 uV has almost none -
  // which is the whole reason the nerve preset asks for a different chip.
  CHECK(mg::bioSnrDb(mg::bioPreset(mg::BIO_ECG), mg::ads1220NoiseUv(500.f, 32.f)) > 55.f);
  CHECK(mg::bioSnrDb(mg::bioPreset(mg::BIO_EEG), mg::ads1220NoiseUv(500.f, 128.f)) > 25.f);
  CHECK(mg::bioSnrDb(mg::bioPreset(mg::BIO_ENG), mg::ads1220NoiseUv(1000.f, 128.f)) < 20.f);
  CHECK(mg::bioSnrDb(mg::bioPreset(mg::BIO_ECG), 0.f) == 0.f);
}

// A crude ECG, as a function of time SINCE the beat: a narrow biphasic QRS with a T wave after it
// big enough to fool a plain threshold. The T wave is the point - rejecting it is what the slope
// emphasis and the refractory period are for.
static float ecgComplex(double ph) {
  if (ph < 0 || ph > 0.45) return 0.f;
  double v = 0.30 * exp(-pow((ph - 0.22) / 0.06, 2.0));       // T wave, 30% of R, broad
  v -= 0.25 * exp(-pow((ph - 0.018) / 0.006, 2.0));           // Q
  v += 1.00 * exp(-pow((ph - 0.030) / 0.007, 2.0));           // R
  v -= 0.35 * exp(-pow((ph - 0.044) / 0.008, 2.0));           // S
  return (float)v;
}

// Feed a detector a recording whose beats are at chosen times. Phase has to be measured from the
// last BEAT, not from absolute time modulo a period - with a changing interval those are not the
// same thing, and getting it wrong produces a stimulus with no steady rhythm in it at all.
struct EcgGen {
  double t = 0, nextBeat = 0, lastBeat = -10;
  // rrSec(k) gives the interval before beat k.
  int placed = 0;
  // Returns how many beats the detector accepted, which is not the same as how many intervals it
  // kept: the HRV ring only holds the newest BEAT_RR_MAX of them.
  template <typename F>
  int run(mg::BeatDetect& b, float fs, double seconds, F rrSec) {
    int k = 0, hits = 0;
    const int n = (int)(seconds * fs);
    for (int i = 0; i < n; i++) {
      t = i / (double)fs;
      if (t >= nextBeat) { lastBeat = nextBeat; nextBeat += rrSec(k++); placed++; }
      const float wander = (float)(0.08 * sin(2 * M_PI * 0.25 * t));
      if (b.push(ecgComplex(t - lastBeat) + wander)) hits++;
    }
    return hits;
  }
};

static void testBeat() {
  const float fs = 500.f;

  // ---- 72 bpm, 60 seconds ----
  mg::BeatDetect b;
  b.configure(fs);
  const double rr = 60.0 / 72.0;
  EcgGen g;
  const int found = g.run(b, fs, 60.0, [rr](int) { return rr; });
  // Every beat but the first second's worth, spent learning the scale - and no extras: the T wave
  // in this stimulus is 30% of the R wave and must not be counted.
  CHECK(found >= g.placed - 3 && found <= g.placed);
  CHECK(b.count() == mg::BEAT_RR_MAX);           // the ring holds the newest, and is full
  CHECK(near(b.bpm(), 72.0, 1.5));
  CHECK(near(b.meanRrMs(), 1000.0 * rr, 8.0));
  CHECK(b.count() > 30);
  // A metronome has no variability. Allow a little for the sample grid quantising the interval.
  CHECK(b.sdnnMs() < 4.f);
  CHECK(b.rmssdMs() < 6.f);
  CHECK(b.pnn50() == 0.f);

  // ---- a different rate is found without retuning anything ----
  mg::BeatDetect fastB;
  fastB.configure(fs);
  EcgGen gf;
  gf.run(fastB, fs, 40.0, [](int) { return 60.0 / 150.0; });
  CHECK(near(fastB.bpm(), 150.0, 4.0));

  // ---- variability shows up in the statistics, and in the right one ----
  // Intervals alternating +/- 60 ms around 1000 ms: a big beat-to-beat change with almost no drift,
  // so RMSSD and pNN50 must see it and SDNN must stay small-ish. That asymmetry IS the measurement.
  mg::BeatDetect v;
  v.configure(fs);
  EcgGen gv;
  gv.run(v, fs, 60.0, [](int k) { return (k & 1) ? 1.06 : 0.94; });
  CHECK(v.count() > 20);
  CHECK(v.rmssdMs() > 90.f);                 // ~120 ms of alternation
  CHECK(v.pnn50() > 0.9f);
  CHECK(v.sdnnMs() < v.rmssdMs());           // the slow part cancels in RMSSD, not in SDNN

  // ---- confidence: missed beats look like enormous variability, and must not be reported as it ----
  CHECK(b.confident() && b.cv() < 0.02f);          // the clean 72 bpm run
  CHECK(v.confident());                            // real alternation is still confident
  mg::BeatDetect miss;
  miss.configure(fs);
  // Intervals of 800 and 1600 ms: what a detector that drops every other beat produces. The mean
  // is a believable 1200 ms and the rate a believable 50 bpm - which is exactly why the scatter,
  // not the mean, has to be what decides whether to show it.
  for (int i = 0; i < 12; i++) {
    miss.rrMs[miss.rrW] = (i & 1) ? 1600.f : 800.f;
    miss.rrW = (miss.rrW + 1) % mg::BEAT_RR_MAX;
    miss.rrN++;
  }
  CHECK(near(miss.meanRrMs(), 1200.0, 1.0));
  CHECK(miss.cv() > 0.3f);
  CHECK(!miss.confident());
  mg::BeatDetect few;
  few.configure(fs);
  few.rrMs[0] = 900.f; few.rrW = 1; few.rrN = 1;
  CHECK(!few.confident());                         // one interval is not a measurement

  // ---- flat input produces no beats, rather than beats made of noise ----
  mg::BeatDetect flat;
  flat.configure(fs);
  int spurious = 0;
  for (int i = 0; i < (int)(20 * fs); i++) spurious += flat.push(0.001f * sinf(0.01f * i)) ? 1 : 0;
  CHECK(flat.bpm() == 0.f || spurious < 3);
  CHECK(!flat.confident());

  // ---- the statistics themselves, against hand arithmetic ----
  mg::BeatDetect st;
  st.configure(fs);
  const float got[5] = {800.f, 900.f, 800.f, 900.f, 800.f};
  for (int i = 0; i < 5; i++) { st.rrMs[st.rrW] = got[i]; st.rrW = (st.rrW + 1) % mg::BEAT_RR_MAX; st.rrN++; }
  CHECK(near(st.meanRrMs(), 840.0, 0.01));
  CHECK(near(st.sdnnMs(), 54.7723, 0.01));         // sd of {800,900,800,900,800}, n-1
  CHECK(near(st.rmssdMs(), 100.0, 0.01));          // every successive difference is 100
  CHECK(near(st.pnn50(), 1.0, 0.001));
  CHECK(near(st.lastRrMs(), 800.0, 0.01));
  CHECK(st.rrAt(0) == 800.f && st.rrAt(1) == 900.f);

  // The ring keeps the newest BEAT_RR_MAX intervals, oldest first, and does not wrap into nonsense.
  mg::BeatDetect ring;
  ring.configure(fs);
  for (int i = 0; i < mg::BEAT_RR_MAX + 10; i++) {
    ring.rrMs[ring.rrW] = 500.f + i;
    ring.rrW = (ring.rrW + 1) % mg::BEAT_RR_MAX;
    if (ring.rrN < mg::BEAT_RR_MAX) ring.rrN++;
  }
  CHECK(ring.count() == mg::BEAT_RR_MAX);
  CHECK(ring.rrAt(0) == 510.f);
  CHECK(ring.rrAt(mg::BEAT_RR_MAX - 1) == 500.f + mg::BEAT_RR_MAX + 9);
  CHECK(ring.rrAt(-1) == 0.f && ring.rrAt(mg::BEAT_RR_MAX) == 0.f);
}

static void testMax3010x() {
  // ---- addressing and identity (Table 17, register map) ----
  CHECK(mg::MAX3010X_ADDR == 0x57);           // 1010111b; 0xAE write, 0xAF read
  CHECK(mg::MAX3010X_PART_ID == 0x15);
  CHECK(mg::MAXR_FIFO_DATA == 0x07 && mg::MAXR_SPO2_CFG == 0x0A && mg::MAXR_PART_ID == 0xFF);

  // ---- FIFO configuration (0x08) and Table 3 ----
  CHECK(mg::maxFifoCfg(2, true, 15) == 0x5F);      // 4x averaging, rollover on, A_FULL = 15
  CHECK(mg::maxFifoCfg(0, false, 0) == 0x00);
  CHECK(mg::maxSmpAve(0) == 1 && mg::maxSmpAve(4) == 16 && mg::maxSmpAve(5) == 32);
  CHECK(mg::maxSmpAve(7) == 32);                   // 110b and 111b are also 32, not 64 and 128
  CHECK(mg::maxSmpAveIdx(4) == 2 && mg::maxSmpAveIdx(1) == 0 && mg::maxSmpAveIdx(32) == 5);

  // ---- mode (0x09) and Table 4 ----
  CHECK(mg::maxModeCfg(mg::MAX_MODE_SPO2, false, false) == 0x03);
  CHECK(mg::maxModeCfg(0, false, true) == 0x40);   // RESET
  CHECK(mg::maxModeCfg(mg::MAX_MODE_HR, true, false) == 0x82);
  CHECK(mg::MAX_MODE_HR == 2 && mg::MAX_MODE_SPO2 == 3 && mg::MAX_MODE_MULTI == 7);

  // ---- SpO2 configuration (0x0A) and Tables 5, 6, 7 ----
  CHECK(mg::maxSpo2Cfg(1, 3, 3) == 0x2F);          // 4096 nA, 400 SPS, 411 us / 18 bits
  CHECK(mg::maxSpo2Cfg(0, 0, 0) == 0x00);
  CHECK(mg::maxAdcFullScaleNa(0) == 2048.f && mg::maxAdcFullScaleNa(3) == 16384.f);
  CHECK(near(mg::maxAdcLsbPa(1), 15.63, 1e-3));
  CHECK(mg::maxSampleRate(0) == 50.f && mg::maxSampleRate(5) == 1000.f && mg::maxSampleRate(7) == 3200.f);
  CHECK(mg::maxSampleRateIdx(100.f) == 1 && mg::maxSampleRateIdx(400.f) == 3);
  CHECK(near(mg::maxPulseWidthUs(3), 410.75, 1e-2));
  CHECK(mg::maxAdcBits(0) == 15 && mg::maxAdcBits(3) == 18);

  // The rate is bounded by the pulse width, because one sample is TWO conversions. The part
  // silently programs the fastest legal rate instead of the one it was asked for, so asking for
  // an impossible one has to be caught here rather than discovered as a wrong time base.
  CHECK(!mg::maxRateFits(mg::maxSampleRateIdx(3200.f), 3));    // 3200 SPS with 411 us: impossible
  CHECK(mg::maxRateFits(mg::maxSampleRateIdx(100.f), 3));      // 100 SPS with 411 us: fine
  CHECK(mg::maxSampleRate(mg::maxRateIdxFitting(3200.f, 3)) <= 1000.f);
  CHECK(mg::maxSampleRate(mg::maxRateIdxFitting(100.f, 3)) == 100.f);
  CHECK(mg::maxSampleRate(mg::maxRateIdxFitting(3200.f, 0)) == 3200.f);   // 69 us leaves room

  // ---- LED current (Table 8) ----
  CHECK(mg::maxLedMa(0) == 0.f);
  CHECK(near(mg::maxLedMa(0xFF), 50.0, 0.01));
  CHECK(near(mg::maxLedMa(0x7F), 24.9, 0.2));      // datasheet says 25.4 typical at 0x7F
  CHECK(near(mg::maxLedMa(0x1F), 6.1, 0.4));       // ... and 6.4 at 0x1F
  CHECK(mg::maxLedCode(6.4f) == 33 || mg::maxLedCode(6.4f) == 32);
  CHECK(mg::maxLedCode(1000.f) == 255 && mg::maxLedCode(-5.f) == 0);

  // ---- FIFO data ----
  // Three bytes per channel, left-justified, and FIFO_DATA[18] to [23] are NOT used. Forgetting
  // that mask turns a good reading into one four times too large.
  CHECK(mg::maxFifoSample(0x03, 0xFF, 0xFF) == 0x03FFFF);
  CHECK(mg::maxFifoSample(0xFF, 0xFF, 0xFF) == 0x03FFFF);      // the top six bits are discarded
  CHECK(mg::maxFifoSample(0x00, 0x80, 0x00) == 32768);
  CHECK(mg::maxFifoSample(0, 0, 0) == 0);

  // ---- holding the baseline where the pulse has room ----
  // Too dim and the pulse is under the noise; too bright and it is clipped flat. Both read as
  // "no signal", so neither is allowed to persist.
  CHECK(mg::maxAutoLed(50, 20000) == 52);       // too dim: up one step
  CHECK(mg::maxAutoLed(50, 200000) == 48);      // too bright: down one step
  CHECK(mg::maxAutoLed(50, 100000) == 50);      // in the window: leave it alone
  CHECK(mg::maxAutoLed(0xFF, 1000) == 0xFF);    // ... and it cannot run off either end
  CHECK(mg::maxAutoLed(1, 250000) == 0);
  CHECK(mg::maxRailed(262143u) && mg::maxRailed(262000u));
  CHECK(!mg::maxRailed(200000u));

  // ---- die temperature ----
  CHECK(near(mg::maxDieTempC(25, 8), 25.5, 1e-4));
  CHECK(near(mg::maxDieTempC(-5, 4), -4.75, 1e-4));
}

// A synthetic plethysmogram: a large steady level with a small pulsing part on top, which is what
// the sensor actually sees - the AC is a few percent of the DC, not a waveform on zero.
static float plethAt(double t, double rrSec, double dc, double acFrac) {
  const double ph = fmod(t, rrSec) / rrSec;
  // a systolic upstroke, a dicrotic notch, then decay - crude but the right shape
  const double p = exp(-pow((ph - 0.12) / 0.07, 2.0)) + 0.35 * exp(-pow((ph - 0.33) / 0.10, 2.0));
  return (float)(dc * (1.0 + acFrac * (p - 0.35)));
}

static void testPpg() {
  const float fs = 100.f;

  // ---- one channel finds its own baseline and its pulsing part ----
  mg::PpgChannel ir;
  ir.configure(fs);
  for (int i = 0; i < (int)(20 * fs); i++) ir.push(plethAt(i / (double)fs, 0.8, 100000.0, 0.02));
  // The DC estimate is the steady level, not the mean of the pulse shape's peak.
  CHECK(ir.dc() > 90000.f && ir.dc() < 110000.f);
  // 2% modulation of 100000 is a couple of thousand counts peak to peak.
  CHECK(ir.acPp() > 800.f && ir.acPp() < 4000.f);
  CHECK(ir.acOverDc() > 0.005f && ir.acOverDc() < 0.04f);
  CHECK(near(mg::ppgPerfusionPct(ir), 100.0 * ir.acOverDc(), 1e-4));

  // Normalising by DC is the whole trick: the same modulation on a four-times-brighter signal has
  // to give the same AC/DC, because that is what cancels skin tone and LED brightness.
  mg::PpgChannel bright;
  bright.configure(fs);
  for (int i = 0; i < (int)(20 * fs); i++) bright.push(plethAt(i / (double)fs, 0.8, 400000.0, 0.02));
  CHECK(near(bright.acOverDc(), ir.acOverDc(), 0.002));

  // ---- the ratio of ratios ----
  // Equal modulation in both colours is R = 1. Different modulation moves R proportionally.
  mg::PpgChannel red;
  red.configure(fs);
  for (int i = 0; i < (int)(20 * fs); i++) red.push(plethAt(i / (double)fs, 0.8, 80000.0, 0.02));
  CHECK(near(mg::ppgRatioOfRatios(red, ir), 1.0, 0.05));

  mg::PpgChannel redLess;
  redLess.configure(fs);
  for (int i = 0; i < (int)(20 * fs); i++) redLess.push(plethAt(i / (double)fs, 0.8, 80000.0, 0.012));
  CHECK(near(mg::ppgRatioOfRatios(redLess, ir), 0.6, 0.06));

  // A channel with no pulse at all gives no ratio, rather than a divide or a plausible number.
  mg::PpgChannel flat;
  flat.configure(fs);
  for (int i = 0; i < (int)(10 * fs); i++) flat.push(100000.f);
  CHECK(mg::ppgRatioOfRatios(red, flat) == 0.f);
  CHECK(mg::ppgRatioOfRatios(flat, ir) == 0.f);

  // ---- the empirical curve ----
  // R = 0.4 is the healthy end, R = 1 is around 85%, and the output is clamped to a believable
  // span so a bad ratio cannot print a saturation over 100%.
  CHECK(near(mg::ppgSpo2FromR(0.4f), 100.0, 0.001));      // 110 - 10 = 100, clamped at 100
  CHECK(near(mg::ppgSpo2FromR(0.6f), 95.0, 0.001));
  CHECK(near(mg::ppgSpo2FromR(1.0f), 85.0, 0.001));
  CHECK(mg::ppgSpo2FromR(3.0f) == 50.f);                  // clamped, not negative
  CHECK(mg::ppgSpo2FromR(0.f) == 0.f);                    // no ratio means no answer

  // ---- validity: WHY it is not a reading matters more than a number ----
  CHECK(mg::ppgValidity(100000.f, 2.f, true, false) == mg::PPG_OK);
  CHECK(mg::ppgValidity(900.f, 2.f, true, false) == mg::PPG_NO_FINGER);
  CHECK(mg::ppgValidity(100000.f, 0.05f, true, false) == mg::PPG_WEAK);
  CHECK(mg::ppgValidity(100000.f, 2.f, false, false) == mg::PPG_NO_BEAT);
  CHECK(mg::ppgValidity(100000.f, 2.f, true, true) == mg::PPG_SAT);
  CHECK(!mg::ppgFingerPresent(0.f) && mg::ppgFingerPresent(80000.f));
  CHECK(strcmp(mg::ppgWhy(mg::PPG_NO_FINGER), "no finger") == 0);

  // ---- the beat detector works on a plethysmogram too, which is the point of sharing it ----
  mg::PpgChannel pulse;
  pulse.configure(fs);
  mg::BeatDetect pb;
  pb.configure(fs);
  for (int i = 0; i < (int)(60 * fs); i++) {
    pulse.push(plethAt(i / (double)fs, 60.0 / 64.0, 100000.0, 0.02));
    pb.push(pulse.ac());
  }
  CHECK(pb.confident());
  CHECK(near(pb.bpm(), 64.0, 3.0));
}

static void testHrm() {
  mg::HrmPacket h;

  // The simplest real packet: flags 0x00, uint8 heart rate, nothing else.
  const uint8_t simple[2] = {0x00, 72};
  CHECK(mg::hrmParse(simple, 2, h));
  CHECK(h.ok && h.bpm == 72 && h.rrN == 0);
  CHECK(!h.contactKnown && !h.energyPresent);

  // What a Polar strap actually sends: contact detected, RR intervals present.
  // flags 0x16 = uint8 HR, contact supported and detected, RR present.
  const uint8_t polar[6] = {0x16, 61, 0x20, 0x04, 0x30, 0x04};   // 1056 and 1072 in 1/1024 s
  CHECK(mg::hrmParse(polar, 6, h));
  CHECK(h.bpm == 61);
  CHECK(h.contact == mg::HRM_CONTACT_OK && h.contactKnown);
  CHECK(h.rrN == 2);
  // 1/1024 s, NOT milliseconds: 1056 ticks is 1031.25 ms. Treating the raw value as ms is a 2.3%
  // error in every interval, which is larger than most of the variability being measured.
  CHECK(near(h.rrMs[0], 1056.0 * 1000.0 / 1024.0, 0.01));
  CHECK(near(h.rrMs[0], 1031.25, 0.01));
  CHECK(near(h.rrMs[1], 1046.875, 0.01));

  // uint16 heart rate (flag bit 0), which a strap uses above 255 bpm or just because.
  const uint8_t wide[5] = {0x11, 0x48, 0x00, 0x00, 0x04};        // 72 bpm, one RR of 1024 = 1000 ms
  CHECK(mg::hrmParse(wide, 5, h));
  CHECK(h.bpm == 72 && h.rrN == 1);
  CHECK(near(h.rrMs[0], 1000.0, 0.01));

  // Energy expended sits BETWEEN the heart rate and the intervals, so a parser with fixed offsets
  // reads the energy as an RR interval and gets a plausible, wrong answer.
  // 0x1A = uint8 HR, contact field present, energy present, RR present.
  const uint8_t energy[6] = {0x1A, 65, 0xE8, 0x03, 0x00, 0x04};
  CHECK(mg::hrmParse(energy, 6, h));
  CHECK(h.bpm == 65);
  CHECK(h.energyPresent && h.energyKj == 1000);
  CHECK(h.rrN == 1 && near(h.rrMs[0], 1000.0, 0.01));

  // Several intervals in one notification: a strap sends what happened since the last one, not one
  // beat per packet.
  const uint8_t many[10] = {0x10, 60, 0x00, 0x04, 0x10, 0x04, 0x20, 0x04, 0x30, 0x04};
  CHECK(mg::hrmParse(many, 10, h));
  CHECK(h.rrN == 4);

  // Malformed payloads are refused rather than read as zeros.
  CHECK(!mg::hrmParse(simple, 1, h));
  const uint8_t truncEnergy[3] = {0x08, 70, 0x10};        // energy flagged, only one byte of it
  CHECK(!mg::hrmParse(truncEnergy, 3, h));
  const uint8_t oddRr[5] = {0x10, 70, 0x00, 0x04, 0x11};  // a trailing half-interval
  CHECK(!mg::hrmParse(oddRr, 5, h));
  CHECK(!mg::hrmParse(nullptr, 4, h));

  CHECK(mg::BLE_UUID_HRS == 0x180D && mg::BLE_UUID_HRM == 0x2A37);
}

static void testHrv() {
  // ---- the ring ----
  mg::RrSeries rs;
  for (int i = 0; i < 10; i++) rs.push(800.f + i);
  CHECK(rs.n == 10 && rs.at(0) == 800.f && rs.at(9) == 809.f);
  rs.push(-5.f);                                   // a nonsense interval is not an interval
  CHECK(rs.n == 10);
  for (int i = 0; i < mg::HRV_RR_MAX + 5; i++) rs.push(900.f + i);
  CHECK(rs.n == mg::HRV_RR_MAX);
  CHECK(rs.at(mg::HRV_RR_MAX - 1) == 900.f + mg::HRV_RR_MAX + 4);
  float buf[64];
  CHECK(rs.copy(buf, 64) == 64);
  CHECK(buf[63] == rs.at(mg::HRV_RR_MAX - 1));

  // ---- time domain, against hand arithmetic ----
  const float five[5] = {800.f, 900.f, 800.f, 900.f, 800.f};
  CHECK(near(mg::hrvMean(five, 5), 840.0, 1e-3));
  CHECK(near(mg::hrvSdnn(five, 5), 54.7723, 1e-3));
  CHECK(near(mg::hrvRmssd(five, 5), 100.0, 1e-3));
  CHECK(near(mg::hrvPnn50(five, 5), 1.0, 1e-4));
  CHECK(near(mg::hrvBpm(five, 5), 60000.0 / 840.0, 1e-3));
  CHECK(mg::hrvSdnn(five, 1) == 0.f && mg::hrvRmssd(five, 2) == 0.f);

  // ---- artefact rejection ----
  // One missed beat doubles an interval. RMSSD is built on successive differences, so a single bad
  // interval roughly doubles it - which is why the cleaner runs first.
  float dirty[40], clean[40];
  for (int i = 0; i < 40; i++) dirty[i] = 1000.f + ((i & 1) ? 10.f : -10.f);
  const float rmssdGood = mg::hrvRmssd(dirty, 40);
  dirty[20] = 2000.f;                              // a beat the strap missed
  CHECK(mg::hrvRmssd(dirty, 40) > rmssdGood * 3.f);
  int dropped = 0;
  const int kept = mg::hrvClean(dirty, 40, clean, &dropped);
  CHECK(dropped == 1 && kept == 39);
  CHECK(near(mg::hrvRmssd(clean, kept), rmssdGood, rmssdGood * 0.5));
  // ... and a clean series loses nothing
  for (int i = 0; i < 40; i++) dirty[i] = 1000.f + ((i & 1) ? 10.f : -10.f);
  CHECK(mg::hrvClean(dirty, 40, clean, &dropped) == 40 && dropped == 0);

  // ---- DFA ----
  // The exponent is the point: it separates uncorrelated beats from structured variation, and the
  // three reference cases have known answers. White noise is 0.5, a random walk is 1.5.
  static float white[400], walk[400];
  uint32_t seed = 12345;
  float w = 1000.f;
  for (int i = 0; i < 400; i++) {
    seed = seed * 1664525u + 1013904223u;
    const float u = (float)((seed >> 8) & 0xFFFF) / 65535.f - 0.5f;
    white[i] = 1000.f + 60.f * u;                  // uncorrelated
    w += 12.f * u;
    walk[i] = w;                                   // integrated: a random walk
  }
  const float aWhite = mg::hrvDfa(white, 400);
  const float aWalk = mg::hrvDfa(walk, 400);
  CHECK(aWhite > 0.35f && aWhite < 0.70f);
  CHECK(aWalk > 1.25f && aWalk < 1.75f);
  CHECK(aWalk > aWhite + 0.5f);                    // the measure actually discriminates
  // A series too short for four boxes at the largest size gets no number, not a bad one.
  CHECK(mg::hrvDfa(white, 20) == 0.f);
  CHECK(mg::hrvDfa(white, 400, 16, 64) > 0.f);     // alpha2 needs more beats, and has them here

  // ---- Lomb-Scargle ----
  // A respiratory oscillation put into the intervals at 0.25 Hz has to come out in HF, and one at
  // 0.1 Hz in LF. Interval times are cumulative, so this is genuinely unevenly sampled data.
  static float hfSeries[300], lfSeries[300];
  double th = 0, tl = 0;
  for (int i = 0; i < 300; i++) {
    hfSeries[i] = (float)(1000.0 + 40.0 * sin(2 * M_PI * 0.25 * th));
    th += hfSeries[i] / 1000.0;
    lfSeries[i] = (float)(1000.0 + 40.0 * sin(2 * M_PI * 0.10 * tl));
    tl += lfSeries[i] / 1000.0;
  }
  const mg::HrvSpectrum sh = mg::hrvSpectrum(hfSeries, 300);
  CHECK(sh.ok);
  CHECK(sh.hf > sh.lf * 3.f);
  CHECK(sh.lfhf < 0.5f && sh.hfNu > 0.7f);
  CHECK(near(sh.peakHfHz, 0.25, 0.03));

  const mg::HrvSpectrum sl = mg::hrvSpectrum(lfSeries, 300);
  CHECK(sl.ok);
  CHECK(sl.lf > sl.hf * 3.f);
  CHECK(sl.lfhf > 2.f && sl.lfNu > 0.7f);
  CHECK(near(sl.peakLfHz, 0.10, 0.02));

  // Normalised units are a partition of LF and HF, by definition.
  CHECK(near(sl.lfNu + sl.hfNu, 1.0, 1e-4));
  // Too few beats, or too short a recording, gets no spectrum rather than a meaningless one.
  CHECK(!mg::hrvSpectrum(hfSeries, 10).ok);
}

// Build a Muse EEG packet by hand: 16-bit index then twelve 12-bit samples, big-endian and tightly
// packed, so two samples share every three bytes. The packing IS the thing being tested - reading
// these as bytes or as 16-bit words gives numbers that look like a signal.
static void museBuildEeg(uint8_t* out, uint16_t index, const uint16_t* v12) {
  out[0] = (uint8_t)(index >> 8);
  out[1] = (uint8_t)index;
  for (int pair = 0; pair < 6; pair++) {
    const uint16_t a = v12[pair * 2] & 0x0FFF, b = v12[pair * 2 + 1] & 0x0FFF;
    out[2 + pair * 3] = (uint8_t)(a >> 4);
    out[3 + pair * 3] = (uint8_t)(((a & 0x0F) << 4) | (b >> 8));
    out[4 + pair * 3] = (uint8_t)(b & 0xFF);
  }
}

static void testMuse() {
  // ---- commands ----
  // The control characteristic takes [len+1, chars..., '\n']. Writing the bare string connects
  // fine and streams nothing, which is a confusing way to look alive.
  uint8_t cmd[16];
  int n = mg::museCmdStart(cmd, sizeof cmd);
  CHECK(n == 3 && cmd[0] == 0x02 && cmd[1] == 'd' && cmd[2] == 0x0A);
  n = mg::museCmdHalt(cmd, sizeof cmd);
  CHECK(n == 3 && cmd[1] == 'h');
  n = mg::museCmdKeepAlive(cmd, sizeof cmd);
  CHECK(n == 3 && cmd[1] == 'k');
  n = mg::museCmdPreset("21", cmd, sizeof cmd);
  CHECK(n == 5 && cmd[0] == 0x04 && cmd[1] == 'p' && cmd[2] == '2' && cmd[3] == '1' && cmd[4] == 0x0A);
  CHECK(mg::museCmd("toolongforthisbuffer", cmd, 4) == 0);

  // ---- EEG ----
  uint8_t pkt[20];
  const uint16_t vals[12] = {0, 1, 2047, 2048, 2049, 4095, 1024, 3072, 100, 200, 300, 400};
  museBuildEeg(pkt, 0x1234, vals);
  mg::MuseEegPacket e;
  CHECK(mg::museEegParse(pkt, 20, e));
  CHECK(e.index == 0x1234);
  for (int i = 0; i < 12; i++) CHECK(e.raw[i] == vals[i]);
  // 12-bit unsigned centred on 2048, one count is 0.48828125 uV (2000 uV over 4096 codes).
  CHECK(e.uv[3] == 0.f);                                        // exactly mid-scale is zero
  CHECK(near(e.uv[4], 0.48828125, 1e-6));                       // one count above
  CHECK(near(e.uv[0], -2048.0 * 0.48828125, 1e-3));             // the bottom end
  CHECK(near(e.uv[5], 2047.0 * 0.48828125, 1e-3));              // the top
  // A packet one byte short is not a packet with a zero in it.
  CHECK(!mg::museEegParse(pkt, 19, e));
  CHECK(!mg::museEegParse(nullptr, 20, e));
  // Railed codes are an electrode that has come off, not a small signal.
  CHECK(mg::museEegRailed(0) && mg::museEegRailed(4095) && !mg::museEegRailed(2048));

  // ---- PPG ----
  // The SAME 20-byte length, an entirely different layout: six 24-bit samples, byte aligned. Only
  // the characteristic says which is which, so a decoder that guesses from the length is wrong.
  uint8_t ppg[20] = {0x00, 0x07,
                     0x01, 0x02, 0x03,  0xFF, 0xFF, 0xFF,  0x00, 0x00, 0x00,
                     0x12, 0x34, 0x56,  0x00, 0x80, 0x00,  0x0A, 0x0B, 0x0C};
  mg::MusePpgPacket pp;
  CHECK(mg::musePpgParse(ppg, 20, pp));
  CHECK(pp.index == 7);
  CHECK(pp.v[0] == 0x010203);
  CHECK(pp.v[1] == 0xFFFFFF);
  CHECK(pp.v[2] == 0);
  CHECK(pp.v[3] == 0x123456);
  CHECK(pp.v[4] == 0x008000);
  CHECK(!mg::musePpgParse(ppg, 19, pp));
  // An EEG packet parsed as PPG gives numbers, which is exactly why the two are never guessed at.
  CHECK(mg::musePpgParse(pkt, 20, pp));

  // ---- telemetry ----
  const uint8_t tel[10] = {0x00, 0x05, 0x6A, 0x00, 0x01, 0x90, 0x08, 0x00, 0x00, 0x1B};
  mg::MuseTelemetry t;
  CHECK(mg::museTelemetryParse(tel, 10, t));
  CHECK(t.index == 5);
  CHECK(near(t.batteryPct, 27136.0 / 512.0, 0.01));             // 0x6A00 / 512 = 53%
  CHECK(near(t.fuelMv, 400.0 * 2.2, 0.01));
  CHECK(t.tempC == 27);
  CHECK(!mg::museTelemetryParse(tel, 9, t));

  // ---- packet accounting ----
  // The index counts packets and wraps at 16 bits. A gap means notifications were dropped, which
  // matters because the band powers are computed against a rate that assumes none were.
  CHECK(mg::museGap(10, 11, true) == 0);
  CHECK(mg::museGap(10, 14, true) == 3);
  CHECK(mg::museGap(65535, 0, true) == 0);                      // the wrap is not a gap
  CHECK(mg::museGap(65534, 2, true) == 3);
  CHECK(mg::museGap(10, 99, false) == 0);                       // nothing to compare against yet
}

static void testEeg() {
  const int N = 512;
  const float fs = 256.f;
  static float x[512], re[512], im[512];

  // ---- a pure alpha rhythm lands in alpha, and nowhere else ----
  for (int i = 0; i < N; i++) x[i] = 20.f * sinf(2.f * (float)M_PI * 10.f * i / fs);
  mg::EegBands b = mg::eegAnalyse(x, N, fs, re, im);
  CHECK(b.ok);
  CHECK(b.rel[mg::EEG_ALPHA] > 0.9f);
  CHECK(b.rel[mg::EEG_DELTA] < 0.05f && b.rel[mg::EEG_BETA] < 0.05f);
  CHECK(near(b.peakHz, 10.0, 0.6));
  // A 20 uV peak sine is 200 uV^2 of power. The Hann correction is what makes this come out right
  // instead of 2.7x low.
  CHECK(near(b.uv2[mg::EEG_ALPHA], 200.0, 30.0));
  CHECK(near(b.rmsUv, 20.0 / 1.41421356, 0.3));
  // Relative powers are a partition of the 1-44 Hz total.
  float sum = 0;
  for (int i = 0; i < mg::EEG_BANDS; i++) sum += b.rel[i];
  CHECK(near(sum, 1.0, 0.02));

  // ---- the ratios move the way they are supposed to ----
  for (int i = 0; i < N; i++)
    x[i] = 20.f * sinf(2.f * (float)M_PI * 10.f * i / fs) + 40.f * sinf(2.f * (float)M_PI * 6.f * i / fs);
  mg::EegBands th = mg::eegAnalyse(x, N, fs, re, im);
  CHECK(th.rel[mg::EEG_THETA] > th.rel[mg::EEG_ALPHA]);
  // 20 uV against 40 uV is 400 vs 1600 uV^2, so the ratio is exactly a quarter - which is also a
  // check that the Hann power correction is right, since it cancels in a ratio only if applied.
  CHECK(near(th.alphaTheta, 0.25, 0.02));
  // With no theta at all the ratio is ENORMOUS, not zero: a band with nothing in it must not read
  // as "there is no alpha". It is capped rather than left to divide by almost-nothing.
  CHECK(b.alphaTheta > 100.f);
  CHECK(b.alphaTheta <= mg::EEG_RATIO_MAX);
  CHECK(b.alphaTheta > th.alphaTheta);
  // The one honest zero is "no spectrum at all".
  CHECK(mg::eegRatio(5.f, 0.f, 0.f) == 0.f);

  // ---- a DC offset belongs to nobody ----
  // Without removing it first, a steady level lands entirely in delta and swamps everything.
  for (int i = 0; i < N; i++) x[i] = 500.f + 20.f * sinf(2.f * (float)M_PI * 10.f * i / fs);
  mg::EegBands dc = mg::eegAnalyse(x, N, fs, re, im);
  CHECK(dc.rel[mg::EEG_ALPHA] > 0.9f);
  CHECK(near(dc.uv2[mg::EEG_ALPHA], b.uv2[mg::EEG_ALPHA], b.uv2[mg::EEG_ALPHA] * 0.1));

  // ---- too short a window gets no answer, not a bad one ----
  CHECK(!mg::eegAnalyse(x, 32, fs, re, im).ok);
  CHECK(!mg::eegAnalyse(x, N, 0.f, re, im).ok);

  // ---- band edges ----
  float lo = 0, hi = 0;
  mg::eegBandRange(mg::EEG_ALPHA, &lo, &hi);
  CHECK(lo == 8.f && hi == 13.f);
  mg::eegBandRange(mg::EEG_GAMMA, &lo, &hi);
  CHECK(hi == 44.f);
  CHECK(strcmp(mg::eegBandName(mg::EEG_THETA), "theta") == 0);

  // ---- quality is decided before anything is reported from the channel ----
  // All three failure modes produce a perfectly computable spectrum, which is the whole problem.
  CHECK(mg::eegQuality(0.f, 25.f) == mg::EEG_GOOD);
  CHECK(mg::eegQuality(0.10f, 25.f) == mg::EEG_RAILED);
  CHECK(mg::eegQuality(0.f, 0.4f) == mg::EEG_FLAT);
  CHECK(mg::eegQuality(0.f, 900.f) == mg::EEG_NOISY);
  CHECK(strcmp(mg::eegQualityName(mg::EEG_FLAT), "flat") == 0);
}

static void testPtt() {
  const float fs = 100.f;

  // ---- finding the foot ----
  // A pulse that is flat, then rises, then falls back. The foot is where it stops being flat -
  // measuring to the PEAK instead would fold in the systolic rise time, which varies on its own.
  // Streamed, and asked at the moment a beat detector would fire: just after the systolic peak.
  // The look-back window reaches behind that, not behind "whenever we happen to ask" - calling it
  // a second later finds nothing, which is a property of the method, not a bug in it.
  mg::PulseFoot pf;
  pf.configure(fs);
  const double footAtUs = 500000.0;          // the upstroke starts half a second in
  double peakUs = 0;
  float peakV = -1e30f;
  for (int i = 0; i <= 62; i++) {            // up to ~120 ms past the peak of this pulse
    const double tUs = i * (1e6 / fs);
    const double since = (tUs - footAtUs) / 1e6;
    float v = 0.f;
    if (since > 0) v = (float)(100.0 * since * exp(-since / 0.09));   // rise then decay
    if (v > peakV) { peakV = v; peakUs = tUs; }
    pf.push(v, tUs);
  }
  CHECK(peakUs > footAtUs);                  // the detector fires after the foot, never before
  const double foundUs = pf.findFoot();
  CHECK(foundUs > 0.0);
  // Within a couple of samples of the true foot. At 100 S/s that is 20 ms, which is the resolution
  // the sample rate allows - and is itself a reason the oximeter is run fast for this.
  CHECK(fabs(foundUs - footAtUs) < 2.5 * (1e6 / fs));
  // Not enough history is not a foot at time zero.
  mg::PulseFoot empty;
  empty.configure(fs);
  empty.push(1.f, 0.0);
  CHECK(empty.findFoot() == 0.0);

  // ---- pairing ----
  mg::PttTracker pt;
  pt.configure(100.f, 400.f);
  const double trueMs = 220.0;
  for (int k = 0; k < 20; k++) {
    const double r = k * 900000.0;                       // a beat every 900 ms
    pt.onBeat(r);
    CHECK(pt.onFoot(r + trueMs * 1000.0) > 0.f);
  }
  CHECK(pt.n == 20 && pt.paired == 20 && pt.unpaired == 0);
  CHECK(near(pt.mean(), trueMs, 0.01));
  CHECK(pt.sd() < 0.01f);
  CHECK(pt.confident());
  CHECK(near(pt.last(), trueMs, 0.01));

  // A foot too soon or too late is not this beat's pulse. The R wave stays waiting rather than
  // being spent on it - pairing a beat with the NEXT beat's pulse gives a plausible, wrong number.
  mg::PttTracker odd;
  odd.configure(100.f, 400.f);
  odd.onBeat(0.0);
  CHECK(odd.onFoot(30000.0) == 0.f);                     // 30 ms: too soon
  CHECK(odd.onFoot(900000.0) == 0.f);                    // 900 ms: the next beat's pulse
  CHECK(odd.haveR);                                      // still waiting for its own
  CHECK(odd.onFoot(200000.0) > 0.f);                     // ... and here it is
  CHECK(odd.n == 1);

  // Two R waves with no pulse between them: the first never found one.
  mg::PttTracker miss;
  miss.configure(100.f, 400.f);
  miss.onBeat(0.0);
  miss.onBeat(900000.0);
  CHECK(miss.unpaired == 1);

  // ---- confidence ----
  // Beat-to-beat PAT moves by a few milliseconds. Scatter a tenth of its own length is mispairing,
  // and a confident-looking mean over mispaired intervals is the failure worth catching.
  mg::PttTracker noisy;
  noisy.configure(100.f, 400.f);
  for (int k = 0; k < 20; k++) {
    const double r = k * 900000.0;
    noisy.onBeat(r);
    noisy.onFoot(r + ((k & 1) ? 150000.0 : 330000.0));
  }
  CHECK(noisy.n == 20);
  CHECK(!noisy.confident());
  mg::PttTracker few;
  few.configure(100.f, 400.f);
  few.onBeat(0.0);
  few.onFoot(200000.0);
  CHECK(!few.confident());                               // one pair is not a measurement

  // ---- velocity, and the thing it is not ----
  // 0.5 m of path in 220 ms is 2.3 m/s.
  CHECK(near(mg::pttVelocity(0.5f, 220.f), 0.5 / 0.220, 0.01));
  CHECK(mg::pttVelocity(0.f, 220.f) == 0.f);
  CHECK(mg::pttVelocity(0.5f, 0.f) == 0.f);
  // PAT = PEP + PTT, and PEP is a large fraction of it. Subtracting an assumed PEP is an estimate
  // resting entirely on that assumption, which is why it is only ever shown beside PAT.
  CHECK(near(mg::pttFromPat(220.f, 90.f), 130.0, 0.01));
  CHECK(mg::pttFromPat(60.f, 90.f) == 0.f);              // never negative
  // The velocity implied by the two differs by a lot, which IS the point of labelling them apart.
  CHECK(mg::pttVelocity(0.5f, mg::pttFromPat(220.f, 90.f)) > 1.5f * mg::pttVelocity(0.5f, 220.f));
}

static void testProbeCfg() {
  mg::ProbeCfg c;
  bool pinsOk = true;

  // The page's document, round trip.
  const char* doc =
    "{\"pins\":{\"hallC\":1,\"hallP\":2,\"thC\":3,\"thF\":4,\"pickup\":7,\"exc\":12,\"sda\":5,\"scl\":6},"
    "\"pickup\":{\"turns\":80,\"area\":314,\"gain\":0.1,\"corner\":2,\"bias\":0.5,\"exc\":1000,\"tau\":0.02},"
    "\"qmc\":{\"on\":true,\"mode\":1,\"odr\":2,\"rng\":3}}";
  CHECK(mg::pcfgFromJson(doc, strlen(doc), c, &pinsOk));
  CHECK(pinsOk);
  CHECK(c.pins.pickup == 7 && c.pins.exc == 12);
  CHECK(c.pk.turns == 80.f && c.pk.areaMm2 == 314.f);
  CHECK(c.qmc.mode == 1 && c.qmc.odr == 2 && c.qmc.rng == 3);
  // mm^2 on the wire, m^2 in the physics
  CHECK(near(c.pickup().areaM2, 314e-6, 1e-9));
  CHECK(c.pickup().exciteHz == 1000.f);

  // No excitation pin, no active mode - whatever the frequency field says.
  const char* noExc =
    "{\"pins\":{\"hallC\":1,\"hallP\":2,\"thC\":3,\"thF\":4,\"pickup\":7,\"sda\":5,\"scl\":6},"
    "\"pickup\":{\"exc\":1000}}";
  CHECK(mg::pcfgFromJson(noExc, strlen(noExc), c, &pinsOk));
  CHECK(c.pins.exc == -1);
  CHECK(c.pk.exciteHz == 1000.f && c.pickup().exciteHz == 0.f);

  // A pickup pin off ADC1 is not a pickup pin: the whole set is refused and the defaults come
  // back - and the defaults assign nothing, so a board left in that state claims no hardware at
  // all rather than sitting half-wired on whatever the firmware guessed.
  const char* offAdc = "{\"pins\":{\"hallC\":1,\"hallP\":2,\"thC\":3,\"thF\":4,\"pickup\":14}}";
  CHECK(mg::pcfgFromJson(offAdc, strlen(offAdc), c, &pinsOk));
  CHECK(!pinsOk);
  CHECK(c.pins.hallC == -1 && c.pins.pickup == -1);

  // Nor is one already spoken for.
  const char* dup = "{\"pins\":{\"hallC\":1,\"hallP\":2,\"thC\":3,\"thF\":4,\"pickup\":2}}";
  CHECK(mg::pcfgFromJson(dup, strlen(dup), c, &pinsOk));
  CHECK(!pinsOk);

  // The excitation output may be any ordinary GPIO, including one the ADC cannot use.
  const char* excDigital = "{\"pins\":{\"hallC\":1,\"hallP\":2,\"thC\":3,\"thF\":4,\"pickup\":7,\"exc\":17}}";
  CHECK(mg::pcfgFromJson(excDigital, strlen(excDigital), c, &pinsOk));
  CHECK(pinsOk && c.pins.exc == 17);

  // Out-of-band numbers are clamped, not taken: 0 is off, anything below the band snaps up to it.
  const char* band = "{\"pickup\":{\"exc\":40,\"corner\":5000,\"gain\":0,\"tau\":0}}";
  CHECK(mg::pcfgFromJson(band, strlen(band), c, &pinsOk));
  CHECK(c.pk.exciteHz == 200.f);
  CHECK(c.pk.cornerHz == 100.f);
  CHECK(c.pk.gain > 0.f && c.pk.tauSec > 0.f);
  const char* offBand = "{\"pickup\":{\"exc\":5000}}";
  CHECK(mg::pcfgFromJson(offBand, strlen(offBand), c, &pinsOk));
  CHECK(c.pk.exciteHz == 2000.f);

  // Unstated turns and area mean the coil has not been described yet - and must not divide.
  const char* bare = "{\"pickup\":{\"turns\":0,\"area\":0}}";
  CHECK(mg::pcfgFromJson(bare, strlen(bare), c, &pinsOk));
  mg::PickupChain bare_ch;
  bare_ch.configure(10000.f, c.pickup());
  bare_ch.push(1.0f);
  CHECK(bare_ch.out().dbdt == 0.f);

  // A string where a number belongs is ignored, not coerced to zero - which would quietly assign
  // GPIO 0. The strap's name is the one string the document carries.
  const char* strs = "{\"pins\":{\"hallC\":1,\"hallP\":\"two\"},\"strap\":{\"on\":true,\"name\":\"H10\"}}";
  CHECK(mg::pcfgFromJson(strs, strlen(strs), c, &pinsOk));
  CHECK(c.pins.hallC == 1 && c.pins.hallP == -1);        // hallP kept its default, not 0
  CHECK(c.strap.on && strcmp(c.strap.name, "H10") == 0);
  // ... and an over-long name is truncated rather than overrunning the buffer
  const char* longName = "{\"strap\":{\"name\":\"0123456789012345678901234567890123456789\"}}";
  CHECK(mg::pcfgFromJson(longName, strlen(longName), c, &pinsOk));
  CHECK(strlen(c.strap.name) == sizeof(c.strap.name) - 1);
  const char* longPreset = "{\"muse\":{\"preset\":\"012345678901234567890\"}}";
  CHECK(mg::pcfgFromJson(longPreset, strlen(longPreset), c, &pinsOk));
  CHECK(strlen(c.muse.preset) == sizeof(c.muse.preset) - 1);

  CHECK(!mg::pcfgFromJson("{nope", 5, c, &pinsOk));

  // The ADS pins are digital and may sit anywhere ordinary, but they still have to be unique.
  const char* adsDoc =
    "{\"pins\":{\"hallC\":1,\"hallP\":2,\"thC\":3,\"thF\":4,\"aSck\":12,\"aMiso\":13,"
    "\"aMosi\":11,\"aCs\":10,\"aDrdy\":9},"
    "\"ads\":{\"chip\":2,\"kind\":3,\"gain\":0,\"sps\":0,\"vref\":2.5,\"intref\":false,"
    "\"notch\":true,\"nhz\":50,\"pair\":1}}";
  CHECK(mg::pcfgFromJson(adsDoc, strlen(adsDoc), c, &pinsOk));
  CHECK(pinsOk);
  CHECK(c.ads.chip == mg::ADS_1256 && c.ads.kind == mg::BIO_ENG);
  CHECK(c.ads.gain == 0.f && c.ads.sps == 0.f);     // 0 = take the preset's
  CHECK(c.ads.notchHz == 50 && c.ads.pair == 1 && !c.ads.intRef);
  CHECK(c.pins.aSck == 12 && c.pins.aDrdy == 9);
  const char* adsDup = "{\"pins\":{\"hallC\":1,\"aSck\":12,\"aMiso\":12}}";
  CHECK(mg::pcfgFromJson(adsDup, strlen(adsDup), c, &pinsOk));
  CHECK(!pinsOk);
  // A document from before the front end existed describes a board without one.
  const char* old2 = "{\"pins\":{\"hallC\":1,\"hallP\":2,\"thC\":3,\"thF\":4}}";
  CHECK(mg::pcfgFromJson(old2, strlen(old2), c, &pinsOk));
  CHECK(pinsOk && c.pins.aSck == -1 && c.pins.aCs == -1);
  // Fresh out of setDefaults, nothing is fitted and nothing is switched on. A default assignment
  // is a claim about hardware the firmware cannot see.
  {
    mg::ProbeCfg d;
    d.setDefaults();
    int8_t all[15];
    const int np = mg::pcfgPinList(d.pins, all);
    for (int i = 0; i < np; i++) CHECK(all[i] == -1);
    CHECK(!d.qmc.on && !d.max.on && !d.strap.on && !d.muse.on);
    CHECK(d.ads.chip == mg::ADS_NONE);
    CHECK(d.pk.exciteHz == 0.f);
    CHECK(mg::pcfgPinsValid(d.pins));                    // ... and that is a valid board
  }
  CHECK(c.ads.chip == mg::ADS_NONE);
  CHECK(c.pins.mSda == -1 && c.pins.mScl == -1 && !c.max.on);

  // The oximeter has its own I2C bus, so its pins must not collide with the magnetometer's.
  const char* twoBus = "{\"pins\":{\"hallC\":1,\"sda\":5,\"scl\":6,\"mSda\":15,\"mScl\":16}}";
  CHECK(mg::pcfgFromJson(twoBus, strlen(twoBus), c, &pinsOk));
  CHECK(pinsOk && c.pins.mSda == 15 && c.pins.mScl == 16);
  const char* sameBus = "{\"pins\":{\"sda\":5,\"scl\":6,\"mSda\":5,\"mScl\":6}}";
  CHECK(mg::pcfgFromJson(sameBus, strlen(sameBus), c, &pinsOk));
  CHECK(!pinsOk);

  // What the board writes, the board reads back: every field, through the text.
  mg::ProbeCfg w;
  w.setDefaults();
  w.pins = mg::ProbePins{1, 2, 3, 4, 7, 17, 8, 9, 12, 13, 11, 10, 14, 15, 16};
  w.pk = mg::PickupUi{120.f, 254.5f, 0.0996f, 1.5f, 0.25f, 1500.f, 0.015f};
  w.qmc = mg::QmcUi{false, 1, 2, 0};
  w.ads = mg::AdsUi{mg::ADS_1220, mg::BIO_EEG, 64.f, 330.f, 2.048f, true, true, 50, 1};
  w.max = mg::MaxUi{true, false, 400.f, 12.5f, 2, 3, 4};
  w.strap = mg::StrapUi{true, "Polar H10 035AD23E"};
  w.muse = mg::MuseUi{true, false, "Muse-ABCD", "20"};
  w.ptt = mg::PttUi{0.62f, 85.f};
  char doc2[1792];
  const int wrote = mg::pcfgToJson(doc2, sizeof doc2, w);
  CHECK(wrote > 0 && wrote < (int)sizeof doc2);
  mg::ProbeCfg r;
  CHECK(mg::pcfgFromJson(doc2, strlen(doc2), r, &pinsOk));
  CHECK(pinsOk);
  CHECK(memcmp(&r.pins, &w.pins, sizeof w.pins) == 0);
  CHECK(near(r.pk.turns, 120.0, 0.05) && near(r.pk.areaMm2, 254.5, 0.005));
  CHECK(near(r.pk.gain, 0.0996, 1e-4) && near(r.pk.cornerHz, 1.5, 1e-3));
  CHECK(near(r.pk.biasHz, 0.25, 1e-3) && near(r.pk.tauSec, 0.015, 1e-4));
  CHECK(r.pk.exciteHz == 1500.f);
  CHECK(r.qmc.on == false && r.qmc.mode == 1 && r.qmc.odr == 2 && r.qmc.rng == 0);
  CHECK(r.ads.chip == mg::ADS_1220 && r.ads.kind == mg::BIO_EEG);
  CHECK(r.ads.gain == 64.f && r.ads.sps == 330.f && r.ads.notchHz == 50 && r.ads.pair == 1);
  CHECK(near(r.ads.vref, 2.048, 1e-4));
  CHECK(r.max.on && !r.max.autoLed && r.max.sps == 400.f);
  CHECK(r.strap.on && strcmp(r.strap.name, "Polar H10 035AD23E") == 0);
  CHECK(r.muse.on && !r.muse.ppg);
  CHECK(strcmp(r.muse.name, "Muse-ABCD") == 0 && strcmp(r.muse.preset, "20") == 0);
  CHECK(near(r.ptt.pathM, 0.62, 1e-3) && r.ptt.pepMs == 85.f);
  CHECK(near(r.max.ledMa, 12.5, 0.01) && r.max.pw == 2 && r.max.range == 3 && r.max.avg == 4);
}

static void testPickup() {
  // Faraday scaling: V = N*A*dB/dt
  CHECK(near(mg::pickupDbdt(0.5f, 100.f, 1e-4f), 50.0, 1e-4));     // 0.5 V, 100 turns, 1 cm^2
  CHECK(mg::pickupDbdt(1.f, 0.f, 1e-4f) == 0.f);                   // no turns: no answer, not a divide
  CHECK(mg::pickupDbdt(1.f, 100.f, 0.f) == 0.f);

  const float fs = 10000.f;

  // The integrator turns a rate back into a field. A square dB/dt of +1 T/s held for 10 ms should
  // integrate to about 10 mT, a little under because of the leak.
  mg::LeakyIntegrator li;
  li.configure(fs, 1.0f);
  float y = 0;
  for (int i = 0; i < 100; i++) y = li.push(1.0f);
  CHECK(y > 0.0094f && y <= 0.0100f);

  // ... and the leak is the point: a constant offset must settle, not ramp forever. A pure
  // integrator would reach 60 at this point; the leak holds it near x/(2*pi*f).
  mg::LeakyIntegrator off;
  off.configure(fs, 1.0f);
  for (int i = 0; i < 600000; i++) off.push(1.0f);
  CHECK(off.y < 0.20f);                                            // 1/(2*pi) = 0.159
  CHECK(off.y > 0.10f);

  // A zero-mean input stays bounded at its analytic amplitude instead of accumulating. Integrating
  // sin(wt) gives -cos(wt)/w, so a 100 Hz unit rate integrates to 1/(2*pi*100) = 1.59 mT peak - and
  // it must still be there, not drifting, after many cycles. Switching the tone on is itself a step
  // the 1 Hz leak has to shake off, with a 1/(2*pi) = 159 ms time constant, so the first second and
  // a half is transient and the amplitude only means anything after it: at 0.2 s the peak still
  // reads 28% high, at 1.5 s it is within 0.03%.
  mg::LeakyIntegrator ac;
  ac.configure(fs, 1.0f);
  float acMax = 0;
  for (int i = 0; i < 25000; i++) {
    const float v = ac.push(sinf(6.2831853f * 100.f * i / fs));
    if (i > 15000 && fabsf(v) > acMax) acMax = fabsf(v);
  }
  CHECK(near(acMax, 1.f / (6.2831853f * 100.f), 2e-5));

  // ---- the whole chain ----
  // A 1 V peak 100 Hz tone on a 1.8 V midpoint, through a 10:1 divider, into 50 turns of 10 cm^2.
  // The chain has to find the midpoint on its own, undo the divider, and report both the rate and
  // the integrated field: 10 V peak at the coil / (50 * 1e-3) = 200 T/s, which integrates to
  // 200/(2*pi*100) = 318 mT peak.
  mg::PickupCfg pc = {50.f, 1e-3f, 0.1f, 1.0f, 0.5f, 0.f, 0.05f};
  // Switching the tone on is a step the leak needs about a second to forget, and the peak holds
  // whatever happened during it - so settle first, clear, then read the peaks of the steady tone.
  mg::PickupChain pch;
  pch.configure(fs, pc);
  for (int i = 0; i < 20000; i++) pch.push(1.8f + 1.0f * sinf(6.2831853f * 100.f * i / fs));
  pch.clearStats();
  for (int i = 20000; i < 40000; i++) pch.push(1.8f + 1.0f * sinf(6.2831853f * 100.f * i / fs));
  mg::PickupOut po = pch.out();
  CHECK(near(po.bias, 1.8, 0.01));                                 // the midpoint, found not told
  CHECK(near(po.dbdtMax, 200.0, 2.0));                             // T/s
  CHECK(near(po.bMaxUt, 1e6 * 200.0 / (6.2831853 * 100.0), 2000.0));
  CHECK(near(po.vRms, 10.0 / 1.41421356, 0.05));                   // RMS of a 10 V peak sine
  CHECK(!po.active && po.lkMag == 0.f);                            // no excitation: no lock-in

  // Clearing resets the peaks and the RMS window but not the live reading.
  pch.clearStats();
  pch.push(1.8f);
  po = pch.out();
  CHECK(po.dbdtMax < 1.f && po.vRms < 1.f && po.statSec < 0.001f);

  // An unfitted turns/area entry must not divide: the chain reports nothing, not infinity.
  mg::PickupCfg bad = {0.f, 0.f, 1.f, 1.f, 0.5f, 0.f, 0.05f};
  mg::PickupChain bch;
  bch.configure(fs, bad);
  for (int i = 0; i < 1000; i++) bch.push(1.0f + 0.5f * sinf(0.1f * i));
  CHECK(bch.out().dbdt == 0.f && bch.out().bUt == 0.f);

  // Active mode: the lock-in rides along on the same chain and reports the coil-side amplitude at
  // the excitation frequency. 0.2 V peak at the ADC through the same 10:1 divider is 2 V at the coil.
  mg::PickupCfg ac2 = {50.f, 1e-3f, 0.1f, 1.0f, 0.5f, 1000.f, 0.02f};
  mg::PickupChain ach;
  ach.configure(fs, ac2);
  for (int i = 0; i < 20000; i++) ach.push(1.8f + 0.2f * sinf(6.2831853f * 1000.f * i / fs));
  mg::PickupOut ao = ach.out();
  CHECK(ao.active);
  CHECK(near(ao.lkMag, 2.0, 0.1));
  // ... and it ignores a tone that is not the excitation, which is what active mode is for
  mg::PickupChain och;
  och.configure(fs, ac2);
  for (int i = 0; i < 20000; i++) och.push(1.8f + 0.2f * sinf(6.2831853f * 1600.f * i / fs));
  CHECK(och.out().lkMag < 0.2f);

  // Retune is what the measured sample rate drifting once a second goes through: coefficients move,
  // the integrated field and the peaks do not.
  mg::PickupChain rch;
  rch.configure(fs, pc);
  for (int i = 0; i < 20000; i++) rch.push(1.8f + 1.0f * sinf(6.2831853f * 100.f * i / fs));
  const float before = rch.out().bUt, pkBefore = rch.out().dbdtMax;
  rch.retune(fs * 1.002f);
  CHECK(rch.out().bUt == before && rch.out().dbdtMax == pkBefore);
  CHECK(near(rch.integ.dt, 1.0 / (fs * 1.002f), 1e-9));

  // ---- lock-in ----
  // A unit sine exactly at the reference recovers amplitude 1 after a few time constants.
  mg::Lockin lk;
  lk.configure(fs, 1000.f, 0.02f);
  for (int i = 0; i < 4000; i++) lk.push(sinf(6.2831853f * 1000.f * i / fs));
  CHECK(near(lk.mag(), 1.0, 0.05));
  CHECK(lk.samplesPerCycle() == 10.f);

  // Amplitude is linear
  mg::Lockin lk2;
  lk2.configure(fs, 1000.f, 0.02f);
  for (int i = 0; i < 4000; i++) lk2.push(0.25f * sinf(6.2831853f * 1000.f * i / fs));
  CHECK(near(lk2.mag(), 0.25, 0.02));

  // An off-frequency tone is rejected - that is the entire point of doing this
  mg::Lockin lk3;
  lk3.configure(fs, 1000.f, 0.05f);
  for (int i = 0; i < 20000; i++) lk3.push(sinf(6.2831853f * 1600.f * i / fs));
  CHECK(lk3.mag() < 0.08f);

  // So is DC, and so is broadband noise at the same amplitude as the signal
  mg::Lockin lk4;
  lk4.configure(fs, 1000.f, 0.05f);
  for (int i = 0; i < 20000; i++) lk4.push(1.0f);
  CHECK(lk4.mag() < 0.05f);

  // Phase moves with the input's phase, and the reference stays a unit vector over a long run
  mg::Lockin lk5;
  lk5.configure(fs, 1000.f, 0.02f);
  for (int i = 0; i < 200000; i++) lk5.push(sinf(6.2831853f * 1000.f * i / fs + 1.0f));
  const float mref = sqrtf(lk5.cr * lk5.cr + lk5.ci * lk5.ci);
  CHECK(near(mref, 1.0, 1e-3));                                    // no drift after 200k samples
  CHECK(near(lk5.mag(), 1.0, 0.05));
  const float dphase = lk5.phase() - lk.phase();
  CHECK(near(fabsf(dphase), 1.0, 0.05));                           // the 1 radian we put in
}

static void testConfig() {
  const char* js =
    "{\"pins\":{\"drive\":7,\"r\":6,\"g\":4,\"b\":3,\"com\":5,\"bat\":1,\"anode\":true},"
    "\"run\":{\"stages\":[{\"on\":true,\"hz\":12.3,\"pw\":55,\"sec\":120,\"col\":\"#ff8800\"},{\"on\":true,\"hz\":7,\"pw\":1000,\"sec\":60}],"
    "\"rFrom\":0,\"rTo\":1,\"rN\":2},"
    "\"max\":{\"hz\":100,\"pw\":5000},"
    "\"led\":{\"mode\":1,\"col\":\"#22ccff\",\"master\":70,\"dataSrc\":2,\"dataMin\":0,\"dataMax\":500,\"coilBright\":60},"
    "\"link\":{\"on\":true,\"required\":false,\"lostSec\":3},"
    "\"bat\":{\"on\":true,\"rTop\":100,\"rBot\":100,\"mAh\":1100,\"esr\":0.15,\"adcLoad\":0,\"floor\":0.03,\"warnOn\":true,\"warnMin\":10}}";
  mg::Config c;
  bool pinsOk = false;
  CHECK(mg::cfgFromJson(js, strlen(js), c, &pinsOk));
  CHECK(pinsOk);
  CHECK(c.pins.drive == 7 && c.pins.com == 5 && c.pins.bat == 1);
  CHECK(c.plan.n == 2);
  CHECK(near(c.plan.st[0].hz, 12.3, 1e-4));
  CHECK(near(c.plan.st[0].col.r, 255) && near(c.plan.st[0].col.g, 136));
  CHECK(c.plan.repFrom == 0 && c.plan.repTo == 1 && c.plan.repN == 2);
  CHECK(c.maxHz == 100.f && c.maxPw == 5000.f);
  CHECK(c.led.mode == 1 && c.led.master == 70);
  CHECK(c.bat.on && c.bat.mAh == 1100.f);
  CHECK(c.link.on && !c.link.required);

  // a duplicate pin falls back to defaults but keeps polarity
  const char* bad = "{\"pins\":{\"drive\":7,\"r\":7,\"g\":4,\"b\":3,\"com\":5,\"anode\":false}}";
  CHECK(mg::cfgFromJson(bad, strlen(bad), c, &pinsOk));
  CHECK(!pinsOk);
  CHECK(c.pins.drive == 7 && c.pins.r == 6);
  CHECK(c.pins.anode == false);

  // a config written before com/bat existed describes a board without them - it must not inherit
  // the defaults, because those could collide with a pin it already uses
  const char* oldCfg = "{\"pins\":{\"drive\":7,\"r\":5,\"g\":6,\"b\":8}}";
  CHECK(mg::cfgFromJson(oldCfg, strlen(oldCfg), c, &pinsOk));
  CHECK(pinsOk);
  CHECK(c.pins.com == -1 && c.pins.bat == -1);
  CHECK(c.pins.r == 5);

  // the battery divider is analog and cannot share a pin
  const char* badBat = "{\"pins\":{\"drive\":7,\"r\":6,\"g\":4,\"b\":3,\"com\":5,\"bat\":18}}";
  CHECK(mg::cfgFromJson(badBat, strlen(badBat), c, &pinsOk));
  CHECK(!pinsOk);
  const char* dupBat = "{\"pins\":{\"drive\":7,\"r\":6,\"g\":4,\"b\":3,\"com\":5,\"bat\":7}}";
  CHECK(mg::cfgFromJson(dupBat, strlen(dupBat), c, &pinsOk));
  CHECK(!pinsOk);

  // ceilings clamp the plan itself
  const char* ceil =
    "{\"run\":{\"stages\":[{\"on\":true,\"hz\":200,\"pw\":9000,\"sec\":10}]},\"max\":{\"hz\":50,\"pw\":500}}";
  CHECK(mg::cfgFromJson(ceil, strlen(ceil), c, &pinsOk));
  CHECK(c.plan.st[0].hz == 50.f && c.plan.st[0].pwUs == 500.f);
  const char* noCeil = "{\"run\":{\"stages\":[{\"on\":true,\"hz\":200,\"pw\":9000,\"sec\":10}]}}";
  CHECK(mg::cfgFromJson(noCeil, strlen(noCeil), c, &pinsOk));
  CHECK(c.plan.st[0].pwUs == 4999.f);        // the period caps it, and never equals the period

  CHECK(mg::presetsJsonOk("[]", 2));
  CHECK(mg::presetsJsonOk("[{\"name\":\"a\"}]", 14));
  CHECK(!mg::presetsJsonOk("{}", 2));
  CHECK(!mg::presetsJsonOk("[{", 2));
}

static void testGh() {
  CHECK(mg::ghRepoOk("combsbw/magneto"));
  CHECK(!mg::ghRepoOk("nope"));
  CHECK(!mg::ghRepoOk("a/b/c"));
  CHECK(mg::ghTokenOk("ghp_abc123"));
  CHECK(!mg::ghTokenOk("bad token"));
  char host[80];
  mg::ghUrlHost("https://api.github.com/repos/x", host, sizeof host);
  CHECK(strcmp(host, "api.github.com") == 0);
  CHECK(mg::ghIsApiHost(host));
  const char* rel =
    "{\"assets\":[{\"url\":\"https://api.github.com/repos/combsbw/magneto/releases/assets/1\",\"name\":\"other.bin\"},"
    "{\"url\":\"https://api.github.com/repos/combsbw/magneto/releases/assets/2\",\"name\":\"magneto.ota.bin\"}]}";
  char out[200];
  CHECK(mg::ghFindAssetUrl(rel, strlen(rel), "magneto.ota.bin", out, sizeof out));
  CHECK(strstr(out, "/assets/2") != nullptr);
}

static void testTuneCap() {
  mg::Engine e;
  mg::Plan p;
  p.n = 1;
  p.st[0] = mg::Stage{true, 10, 100, 0, {0, 0, 0}};
  e.configure(p);
  CHECK(e.start(0));
  // a tune asking for more than the period gets the period cap, not DC
  CHECK(e.tune(0, 200.f, 10000.f));
  float hz = 0, pw = 0;
  int si = 0;
  double st = 0;
  CHECK(e.drive(0, &hz, &pw, &si, &st));
  CHECK(hz == 200.f);
  CHECK(pw == 4999.f);
  CHECK(mg::dutyOf(hz, pw) < 1.f);
}

// The secure socket reads command arguments with this, so a bug here means buttons do nothing.
static void testQs() {
  char v[16];
  CHECK(mg::qsParam("c=tune&hz=12.5&pw=100", "c", v, sizeof v) && !strcmp(v, "tune"));
  CHECK(mg::qsParam("c=tune&hz=12.5&pw=100", "hz", v, sizeof v) && !strcmp(v, "12.5"));
  CHECK(mg::qsParam("c=tune&hz=12.5&pw=100", "pw", v, sizeof v) && !strcmp(v, "100"));
  CHECK(!mg::qsParam("c=tune&hz=12.5", "pw", v, sizeof v) && v[0] == 0);
  CHECK(mg::qsParam("c=start", "c", v, sizeof v) && !strcmp(v, "start"));
  CHECK(mg::qsParam("c=clear&w=max", "w", v, sizeof v) && !strcmp(v, "max"));
  CHECK(mg::qsParam("ch=1", "ch", v, sizeof v) && !strcmp(v, "1"));
  CHECK(mg::qsParam("a=1&c=", "c", v, sizeof v) && v[0] == 0);     // present, empty value
  CHECK(mg::qsParam("c=&hz=9", "c", v, sizeof v) && v[0] == 0);
  CHECK(!mg::qsParam("", "c", v, sizeof v));
  CHECK(!mg::qsParam(nullptr, "c", v, sizeof v));
  CHECK(!mg::qsParam("hzx=5", "hz", v, sizeof v));                 // no prefix match
  CHECK(!mg::qsParam("xhz=5", "hz", v, sizeof v));
  CHECK(mg::qsParam("a=1&&hz=7", "hz", v, sizeof v) && !strcmp(v, "7"));
  // a value longer than the buffer is truncated, never overrun
  char small[4];
  CHECK(mg::qsParam("hz=123456789", "hz", small, sizeof small) && !strcmp(small, "123"));
}

// The soft AP answers every name, so a phone's internet check lands here. Replying with the page
// is what makes iOS call the network a captive portal and leave it for cellular within seconds, so
// each probe has to get the exact reply its OS expects - and everything else must still reach the
// page.
static void testProbe() {
  using namespace mg;
  // answered as a working network
  CHECK(probeKind("/hotspot-detect.html", "captive.apple.com") == PROBE_APPLE);
  CHECK(probeKind("/library/test/success.html", "www.apple.com") == PROBE_APPLE);
  CHECK(probeKind("/hotspot-detect.html", "192.168.4.1") == PROBE_APPLE);      // path alone is enough
  CHECK(probeKind("/", "captive.apple.com") == PROBE_APPLE);                   // host alone is enough
  CHECK(probeKind("/generate_204", "connectivitycheck.gstatic.com") == PROBE_204);
  CHECK(probeKind("/generate_204", "clients3.google.com") == PROBE_204);
  CHECK(probeKind("/gen_204", "www.google.com") == PROBE_204);
  CHECK(probeKind("/connecttest.txt", "www.msftconnecttest.com") == PROBE_CONNECTTEST);
  // the legacy Windows check shares a host with the newer one and wants its own body
  CHECK(probeKind("/ncsi.txt", "www.msftncsi.com") == PROBE_NCSI_TXT);
  CHECK(strcmp(probeBody(PROBE_NCSI_TXT), "Microsoft NCSI") == 0);
  CHECK(strcmp(probeBody(PROBE_CONNECTTEST), "Microsoft Connect Test") == 0);
  CHECK(strcmp(probeBody(PROBE_APPLE),
               "<HTML><HEAD><TITLE>Success</TITLE></HEAD><BODY>Success</BODY></HTML>") == 0);
  CHECK(probeCode(PROBE_204) == 204 && probeCode(PROBE_APPLE) == 200);
  CHECK(strcmp(probeType(PROBE_APPLE), "text/html") == 0);
  CHECK(strcmp(probeType(PROBE_204), "text/plain") == 0);

  // everything else still goes to the page
  CHECK(probeKind("/", "example.com") == PROBE_NONE);
  CHECK(probeKind("/favicon.ico", "192.168.4.1") == PROBE_NONE);
  CHECK(probeKind("/whatever", "magneto.local") == PROBE_NONE);
  CHECK(probeKind("/news", "news.ycombinator.com") == PROBE_NONE);
  CHECK(probeKind("/api/state", "192.168.4.1") == PROBE_NONE);
  CHECK(probeKind(nullptr, nullptr) == PROBE_NONE);
}

int main() {
  testPeriod();
  testProbe();
  testQs();
  testPwCap();
  testTuneCap();
  testWindows();
  testEngine();
  testSamePlan();
  testBatt();
  testLink();
  testPickup();
  testProbeCfg();
  testAds();
  testBio();
  testBeat();
  testMax3010x();
  testPpg();
  testHrm();
  testHrv();
  testMuse();
  testEeg();
  testPtt();
  testConfig();
  testGh();
  if (failures) {
    printf("%d failure(s)\n", failures);
    return 1;
  }
  printf("all tests passed\n");
  return 0;
}
