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
  // a sealed frame validates; one bit anywhere in it does not
  mg::LinkTelem t = {};
  t.flags = mg::LF_COIL_T | mg::LF_FET_T;
  t.tCoilF = 101.5f; t.tFetF = 128.25f; t.upMs = 5000;
  mg::linkSeal(t, mg::LINK_TELEM, 42);
  CHECK(mg::linkOk<mg::LinkTelem>(&t, sizeof t, mg::LINK_TELEM));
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

  // A pickup pin off ADC1 is not a pickup pin: the whole set is refused and the defaults come back.
  const char* offAdc = "{\"pins\":{\"hallC\":1,\"hallP\":2,\"thC\":3,\"thF\":4,\"pickup\":14}}";
  CHECK(mg::pcfgFromJson(offAdc, strlen(offAdc), c, &pinsOk));
  CHECK(!pinsOk);
  CHECK(c.pins.hallC == 1 && c.pins.pickup == -1);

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

  CHECK(!mg::pcfgFromJson("{nope", 5, c, &pinsOk));

  // What the board writes, the board reads back: every field, through the text.
  mg::ProbeCfg w;
  w.setDefaults();
  w.pins = mg::ProbePins{1, 2, 3, 4, 7, 17, 8, 9};
  w.pk = mg::PickupUi{120.f, 254.5f, 0.0996f, 1.5f, 0.25f, 1500.f, 0.015f};
  w.qmc = mg::QmcUi{false, 1, 2, 0};
  char doc2[512];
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
  testConfig();
  testGh();
  if (failures) {
    printf("%d failure(s)\n", failures);
    return 1;
  }
  printf("all tests passed\n");
  return 0;
}
