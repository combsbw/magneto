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

static void testConfig() {
  const char* js =
    "{\"pins\":{\"drive\":7,\"r\":6,\"g\":4,\"b\":3,\"com\":5,\"coil\":-1,\"bat\":1,\"anode\":true,\"coilLow\":false},"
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
  CHECK(c.pins.coil == -1 && !mg::pinFitted(c.pins.coil));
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
  const char* oldCfg = "{\"pins\":{\"drive\":7,\"r\":5,\"g\":6,\"b\":8,\"coil\":9}}";
  CHECK(mg::cfgFromJson(oldCfg, strlen(oldCfg), c, &pinsOk));
  CHECK(pinsOk);
  CHECK(c.pins.com == -1 && c.pins.bat == -1);
  CHECK(c.pins.r == 5 && c.pins.coil == 9);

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
  testConfig();
  testGh();
  if (failures) {
    printf("%d failure(s)\n", failures);
    return 1;
  }
  printf("all tests passed\n");
  return 0;
}
