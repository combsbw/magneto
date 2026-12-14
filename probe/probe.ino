/*
 * Magneto probe - the measurement half of the pair, for an ESP32-S3.
 *
 *   Board   : esp32:esp32:esp32s3 (arduino-esp32 core 2.0.17), USB CDC On Boot = enabled
 *   Wi-Fi   : open soft AP "Magneto-probe" -> http://192.168.4.1, or a saved local network
 *   Link    : ESP-NOW telemetry to the Magneto controller (link.h is the shared wire format)
 *
 * This board measures; it drives nothing. The pulse train it folds and triggers on is recovered
 * from the field itself (edge.h) rather than from a timer, so what it reports is the pulse that
 * actually happened rather than the one that was commanded.
 *
 * Default wiring (all remappable from the page; anything analog must sit on GPIO 1-10, ADC1):
 *   GPIO 1  49E hall, coil centre        GPIO 2  49E hall, coil perimeter
 *   GPIO 3  10k NTC, coil face           GPIO 4  10k NTC, MOSFET
 *   GPIO 5  I2C SDA                      GPIO 6  I2C SCL        (QMC5883P at 0x2C, optional)
 *   pickup coil in: unassigned            excitation out: unassigned  (both set from the page)
 *   ADS1220 / ADS1256 on SPI: unassigned  (SCK / MISO / MOSI / CS / DRDY, also set from the page)
 *   MAX30102 on its own I2C: unassigned   (second peripheral, so it does not share the QMC's bus)
 *   a Bluetooth heart-rate strap (Polar H10 or any standard one) needs no pins - see strap.cpp
 *   a Muse headband (EEG x5 + PPG) likewise - see musedrv.cpp; ble.cpp owns the one scanner
 *
 * Files: sense.cpp (the DMA ADC, rings, stats, fold, FFT), edge.h/.cpp (pulse recovery), pickup.h
 * (Faraday scaling, leaky integrator, lock-in), pcfg.h (settings), filt.h / fft.h / sclock.h (DSP),
 * link.h (wire format, byte-identical to the controller's copy).
 */
#include <WiFi.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <ESPmDNS.h>
#include <ArduinoOTA.h>
#include <Preferences.h>
#include <esp_now.h>
#include <esp_wifi.h>

#include "sense.h"
#include "edge.h"
#include "qmc.h"
#include "pickup.h"
#include "adsdrv.h"
#include "maxdrv.h"
#include "strap.h"
#include "musedrv.h"
#include "pttlink.h"
#include "eeg.h"
#include "ppg.h"
#include "pcfg.h"
#include "link.h"
#include "json.h"
#include "probeui.h"

#define FW_VERSION "0.1.0"
#define AP_SSID "Magneto-probe"
#define HOST_NAME "magneto-probe"
#define AP_CHANNEL 6

static WebServer server(80);
static DNSServer dns;
static Preferences prefs;
static bool radioSta = false;
static uint32_t txSeq = 0;
static mg::LinkState rxState;
static bool rxHave = false;
static uint32_t rxAtMs = 0;

// Settings. The board serialises its own document (pcfg.h) instead of storing the page's text, so
// a POST from the Settings tab and a mode button on the Live tab produce the same saved state.
static mg::ProbeCfg cfg;
static QmcCfg qcfg = {true, 5, 6, QMC_CONTINUOUS, QMC_ODR_200, 0, 0, QMC_RNG_8G, 0};
static uint32_t cfgRev = 1;
static bool cfgDirty = false;
static uint32_t cfgDirtyAt = 0;
static const size_t CFG_MAX_BYTES = 2048;

// ---- settings ---------------------------------------------------------------------------------
// Everything the page can change lands in one of three places: the ADC scan (which has to be
// rebuilt when a pin moves), the pickup chain, or the magnetometer driver. applyHardware() is the
// one path to all three, so a push from the page and a reload out of NVS cannot diverge.
static void applyHardware() {
  senseBegin(cfg.pins.hallC, cfg.pins.hallP, cfg.pins.thC, cfg.pins.thF, -1, cfg.pins.pickup);
  senseSetPickup(cfg.pickup());
  senseExcite(cfg.pins.exc, cfg.pk.exciteHz);
  AdsCfg a;
  a.chip = cfg.ads.chip;
  a.sck = cfg.pins.aSck; a.miso = cfg.pins.aMiso; a.mosi = cfg.pins.aMosi;
  a.cs = cfg.pins.aCs; a.drdy = cfg.pins.aDrdy;
  a.kind = cfg.ads.kind;
  a.gain = cfg.ads.gain;
  a.sps = cfg.ads.sps;
  a.vref = cfg.ads.vref;
  a.intRef = cfg.ads.intRef;
  a.notch = cfg.ads.notch;
  a.notchHz = cfg.ads.notchHz;
  a.pair = cfg.ads.pair;
  adsBegin(a);
  MaxCfg m;
  m.on = cfg.max.on;
  m.sda = cfg.pins.mSda;
  m.scl = cfg.pins.mScl;
  m.sps = cfg.max.sps;
  m.pwIdx = cfg.max.pw;
  m.rangeIdx = cfg.max.range;
  m.avgIdx = cfg.max.avg;
  m.autoLed = cfg.max.autoLed;
  m.ledMa = cfg.max.ledMa;
  maxBegin(m);
  StrapCfg st;
  st.on = cfg.strap.on;
  snprintf(st.name, sizeof st.name, "%s", cfg.strap.name);
  strapBegin(st);
  MuseCfg mu;
  mu.on = cfg.muse.on;
  mu.ppg = cfg.muse.ppg;
  snprintf(mu.name, sizeof mu.name, "%s", cfg.muse.name);
  snprintf(mu.preset, sizeof mu.preset, "%s", cfg.muse.preset);
  museBegin(mu);
  pttSetPath(cfg.ptt.pathM, cfg.ptt.pepMs);
  // An I2C bus with no pins assigned is not a bus. Starting Wire on -1 is a quiet way to get a
  // driver that scans forever and a page that says "not answering" about nothing.
  qcfg.on = cfg.qmc.on && cfg.pins.sda >= 0 && cfg.pins.scl >= 0;
  qcfg.sda = (int8_t)cfg.pins.sda;
  qcfg.scl = (int8_t)cfg.pins.scl;
  qcfg.mode = cfg.qmc.mode;
  qcfg.odr = cfg.qmc.odr;
  qcfg.rng = cfg.qmc.rng;
  qmcSetCfg(qcfg);
}

// NVS writes sit behind a couple of seconds of quiet: the Settings tab pushes on every keystroke
// and a flash write inside the sampler's stride is what made the controller trip its own probe
// watchdog mid-treatment.
static void cfgSaveNow() {
  static char doc[1792];
  const int n = mg::pcfgToJson(doc, sizeof doc, cfg);
  if (n > 0 && n < (int)sizeof doc) prefs.putBytes("cfg", doc, (size_t)n);
  cfgDirty = false;
}

static void cfgTouch() {
  cfgDirty = true;
  cfgDirtyAt = millis();
  cfgRev++;
}

static void cfgLoad() {
  mg::ProbeCfg c;
  c.setDefaults();
  size_t n = prefs.getBytesLength("cfg");
  if (n > 0 && n <= CFG_MAX_BYTES) {
    char* buf = (char*)malloc(n + 1);
    if (buf) {
      prefs.getBytes("cfg", buf, n);
      buf[n] = 0;
      bool pinsOk = true;
      if (!mg::pcfgFromJson(buf, n, c, &pinsOk)) c.setDefaults();
      free(buf);
    }
  }
  cfg = c;
}

// ---- ESP-NOW ---------------------------------------------------------------------------------
static const uint8_t kBroadcast[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
static uint8_t peer[6] = {0};
static bool paired = false;

static bool peerAdd(const uint8_t mac[6]) {
  if (esp_now_is_peer_exist(mac)) return true;
  esp_now_peer_info_t p = {};
  memcpy(p.peer_addr, mac, 6);
  p.channel = 0;
  p.encrypt = false;
  p.ifidx = (WiFi.getMode() & WIFI_MODE_AP) ? WIFI_IF_AP : WIFI_IF_STA;
  return esp_now_add_peer(&p) == ESP_OK;
}

static void onRecv(const uint8_t* mac, const uint8_t* data, int len) {
  if (!mg::linkOk<mg::LinkState>(data, len, mg::LINK_STATE)) return;
  memcpy(&rxState, data, sizeof rxState);
  rxHave = true;
  rxAtMs = millis();
  if (!paired) {                     // the controller answered: talk to it directly from now on
    memcpy(peer, mac, 6);
    paired = true;
    peerAdd(peer);
    prefs.putBytes("peer", peer, 6);
  }
}

static void linkStart() {
  size_t n = prefs.getBytesLength("peer");
  if (n == 6) { prefs.getBytes("peer", peer, 6); paired = memcmp(peer, "\0\0\0\0\0\0", 6) != 0; }
  if (esp_now_init() != ESP_OK) { Serial.println("link: esp-now did not start"); return; }
  esp_now_register_recv_cb(onRecv);
  peerAdd(kBroadcast);
  if (paired) peerAdd(peer);
  uint8_t ch = 0; wifi_second_chan_t sec;
  esp_wifi_get_channel(&ch, &sec);
  Serial.printf("link: esp-now up on channel %d%s\n", ch, paired ? "" : ", looking for a controller");
}

// Telemetry says what is real and what is not: an unfitted probe must never look like a reading of
// zero on the controller's side.
static void linkSend(const SenseSnap& s) {
  mg::LinkTelem t = {};
  t.upMs = millis();
  uint16_t f = 0;
  if (s.okC) { t.tCoilF = s.tC; f |= mg::LF_COIL_T; if (fabsf(s.dtdtC) > 0.001f) f |= mg::LF_COIL_R; }
  if (s.okF) { t.tFetF = s.tF; f |= mg::LF_FET_T;  if (fabsf(s.dtdtF) > 0.001f) f |= mg::LF_FET_R; }
  t.dtdtCoilF = s.dtdtC;
  t.dtdtFetF = s.dtdtF;
  if (s.fs > 1.f) {
    t.bPeakUt = s.bMax0;
    t.bAvgUt = s.bAvg0;
    t.dbdtMax = s.dbMax;
    f |= mg::LF_FIELD;
  }
  if (s.pkHz > 0.f && s.pkSnr > 3.f) { t.hz = s.pkHz; f |= mg::LF_FREQ; }
  // The pulse the probe actually saw, so the controller's page can put measured beside commanded
  // rather than showing only what it asked for.
  CoilEdge e;
  if (coilEdge(&e) && coilRunning()) {
    t.onUs = e.onUs;
    t.perUs = e.perUs;
    t.cycles = e.cycles;
    f |= mg::LF_PULSE;
  }
  // If the hall sensors are not fitted but the magnetometer is, it carries the field instead.
  if (!(f & mg::LF_FIELD)) {
    QmcSnap q;
    qmcCopy(q);
    if (q.present && q.ok) { t.bPeakUt = q.magMax; t.bAvgUt = q.mag; f |= mg::LF_FIELD; }
  }
  t.flags = f;
  mg::linkSeal(t, mg::LINK_TELEM, ++txSeq);
  esp_now_send(paired ? peer : kBroadcast, (const uint8_t*)&t, sizeof t);
}

// The bio summary: conclusions only, once a second. The traces live on this board's own page -
// what crosses the link is what the controller's page can act on at a glance.
static void linkSendBioSummary() {
  MaxSnap ox;
  maxCopy(ox);
  StrapSnap st;
  strapCopy(st);
  MuseSnap mu;
  museCopy(mu);
  AdsSnap ad;
  adsCopy(ad);
  PttSnap pt;
  pttCopy(pt);

  mg::LinkBio b = {};
  uint16_t f = 0;
  // Heart rate, from the best source that has one. A strap's intervals beat an optical pulse's,
  // which beat a band-passed ECG trace's - and the controller is told which, because "62 bpm" from
  // a finger that moved is not the same claim as 62 bpm from a chest strap.
  if (st.connected && st.meanRrMs > 0.f) { b.bpm = 60000.f / st.meanRrMs; b.src = mg::LBS_STRAP; f |= mg::LB_HR; }
  else if (ad.present && ad.beatOk) { b.bpm = ad.bpm; b.src = mg::LBS_ECG; f |= mg::LB_HR; }
  else if (ox.present && ox.beatOk) { b.bpm = ox.bpm; b.src = mg::LBS_PPG; f |= mg::LB_HR; }
  else if (mu.connected && mu.ppgBeatOk) { b.bpm = mu.ppgBpm; b.src = mg::LBS_MUSE; f |= mg::LB_HR; }

  if (st.connected && st.sdnnMs > 0.f) { b.rmssdMs = st.rmssdMs; b.sdnnMs = st.sdnnMs; f |= mg::LB_HRV; }
  else if (ad.present && ad.beatOk) { b.rmssdMs = ad.rmssdMs; b.sdnnMs = ad.sdnnMs; f |= mg::LB_HRV; }

  if (ox.present && ox.why == mg::PPG_OK) { b.spo2 = ox.spo2; f |= mg::LB_SPO2; }
  if (ox.present && ox.perfusionPct > 0.f) { b.perfusionPct = ox.perfusionPct; f |= mg::LB_PERF; }
  if (mu.connected && mu.headOk) { b.eegAlphaRel = mu.headRel[mg::EEG_ALPHA]; b.eegGood = (uint8_t)mu.goodChans; f |= mg::LB_EEG; }
  if (pt.ok) { b.patMs = pt.patMs; b.pwv = pt.pwvPat; f |= mg::LB_PAT; }
  if (ad.present && ad.ok) { b.ecgUvRms = ad.rmsUv; f |= mg::LB_ECG; }

  b.flags = f;
  mg::linkSeal(b, mg::LINK_BIO, ++txSeq);
  esp_now_send(paired ? peer : kBroadcast, (const uint8_t*)&b, sizeof b);
}

// ---- web ---------------------------------------------------------------------------------------
static void sendJson(int code, const char* body) {
  server.sendHeader("Cache-Control", "no-store");
  server.send(code, "application/json", body);
}

static void handleState() {
  SenseSnap s;
  senseCopy(s);
  CoilEdge e;
  const bool haveEdge = coilEdge(&e);
  QmcSnap q;
  qmcCopy(q);
  AdsSnap a;
  adsCopy(a);
  MaxSnap x;
  maxCopy(x);
  StrapSnap st;
  strapCopy(st);
  MuseSnap mu;
  museCopy(mu);
  PttSnap pt;
  pttCopy(pt);
  // Five EEG channels, each with its own verdict: a headband half off still produces a perfectly
  // computable spectrum on the electrode that fell off, so the quality travels with the numbers.
  // STATIC, not on the stack. The Arduino loop task - which is where every web handler runs - has
  // an 8 kB stack, and this reply plus the snapshot structs above had grown past 7 kB of locals as
  // each sensor was added. The result was a stack overflow on the first /api/state the page asked
  // for: the board paniced, rebooted, and the UI never finished loading. These handlers are only
  // ever entered from that one task, one at a time, so a static buffer is safe and is the right
  // shape for a device whose whole stack is 8 kB.
  static char muCh[640];
  {
    int p = 0;
    muCh[0] = 0;
    for (int i = 0; i < mg::MUSE_EEG_CH; i++) {
      const MuseChan& c = mu.ch[i];
      p += snprintf(muCh + p, sizeof muCh - p,
        "%s{\"n\":\"%s\",\"q\":%u,\"qt\":\"%s\",\"rms\":%.1f,\"rail\":%.3f,\"pk\":%.1f,"
        "\"at\":%.2f,\"ba\":%.2f,\"drop\":%lu,\"rel\":[%.4f,%.4f,%.4f,%.4f,%.4f]}",
        i ? "," : "", mg::museEegName(i), (unsigned)c.quality, mg::eegQualityName(c.quality),
        c.rmsUv, c.railedFrac, c.peakHz, c.alphaTheta, c.betaAlpha, (unsigned long)c.drops,
        c.bandRel[0], c.bandRel[1], c.bandRel[2], c.bandRel[3], c.bandRel[4]);
    }
  }
  // The front end the page draws is computed here, from the same code the tests cover, rather than
  // mirrored in JavaScript - one implementation, so the drawing and the firmware cannot disagree.
  const mg::BioPreset bp = mg::bioPreset(cfg.ads.kind);
  const mg::BioFrontEnd fe = mg::bioFrontEnd(bp);
  float vcmLo = 0, vcmHi = 0;
  const bool vcmOk = mg::adsVcmWindow(3.3f, 0.f, a.gain > 0.f ? a.gain : 1.f,
                                      bp.maxUv * 1e-6f, &vcmLo, &vcmHi);
  static char buf[6144];
  snprintf(buf, sizeof buf,
    "{\"app\":\"magneto-probe\",\"ver\":\"%s\",\"up\":%lu,\"rev\":%lu,\"heap\":%lu,\"net\":\"%s\",\"rssi\":%d,"
    "\"b0\":%.2f,\"b1\":%.2f,\"db\":%.3f,\"db1\":%.3f,\"bm0\":%.2f,\"bm1\":%.2f,\"dbm\":%.3f,\"dbm1\":%.3f,"
    "\"ba0\":%.2f,\"ba1\":%.2f,\"brms\":%.2f,\"ss\":%.1f,\"f\":%.2f,\"fa\":%.2f,\"snr\":%.1f,"
    "\"z0\":%d,\"z1\":%d,\"clip\":%d,\"fs\":%.0f,\"clk\":%d,"
    "\"tc\":%.1f,\"tf\":%.1f,\"dc\":%.1f,\"dfr\":%.1f,\"okc\":%d,\"okf\":%d,"
    "\"eon\":%lu,\"eper\":%lu,\"ecyc\":%lu,\"erun\":%d,"
    "\"lk\":%d,\"lkhz\":%.1f,\"lkpw\":%.0f,\"lkstate\":%d,\"lkel\":%.1f,\"lktot\":%.1f,"
    "\"qp\":%d,\"qok\":%d,\"qx\":%.2f,\"qy\":%.2f,\"qz\":%.2f,\"qm\":%.2f,\"qmax\":%.2f,"
    "\"qrate\":%.0f,\"qovf\":%d,\"qz0\":%d,\"qmode\":%d,\"qrng\":%d,"
    "\"pkOn\":%d,\"pkV\":%.5f,\"pkBias\":%.3f,\"pkRate\":%.4f,\"pkB\":%.3f,"
    "\"pkRateMax\":%.4f,\"pkBMax\":%.3f,\"pkVrms\":%.5f,"
    "\"pkAct\":%d,\"pkMag\":%.5f,\"pkPh\":%.3f,\"pkExc\":%.0f,"
    "\"adOn\":%d,\"adOk\":%d,\"adChip\":%u,\"adKind\":%u,\"adSps\":%.0f,\"adGain\":%.0f,"
    "\"adMeas\":%.0f,\"adLsb\":%.4f,\"adUv\":%.3f,\"adRaw\":%.1f,\"adPp\":%.2f,\"adRms\":%.3f,"
    "\"adNoise\":%.2f,\"adSat\":%d,\"adHp\":%.2f,\"adLp\":%.0f,"
    "\"adBpm\":%.1f,\"adBeatOk\":%d,\"adBeats\":%lu,\"adRr\":%.0f,"
    "\"adSdnn\":%.1f,\"adRmssd\":%.1f,\"adPnn\":%.3f,"
    "\"adFits\":%d,\"adSnr\":%.1f,\"adTyp\":%.0f,\"adMax\":%.0f,\"adFsr\":%.0f,"
    "\"feRs\":%.0f,\"feCd\":%.4g,\"feCc\":%.4g,\"feCin\":%.4g,\"feRb\":%.0f,"
    "\"feHp\":%.3f,\"feDiff\":%.0f,\"feCm\":%.0f,\"vcmLo\":%.3f,\"vcmHi\":%.3f,\"vcmOk\":%d,"
    "\"oxOn\":%d,\"oxOk\":%d,\"oxSps\":%.1f,\"oxBits\":%u,\"oxLed\":%.1f,"
    "\"oxRed\":%lu,\"oxIr\":%lu,\"oxRedDc\":%.0f,\"oxIrDc\":%.0f,\"oxIrPp\":%.0f,"
    "\"oxPi\":%.3f,\"oxR\":%.3f,\"oxSpo2\":%.1f,\"oxWhy\":%u,\"oxWhyT\":\"%s\","
    "\"oxBpm\":%.1f,\"oxBeatOk\":%d,\"oxBeats\":%lu,\"oxRr\":%.0f,"
    "\"oxSdnn\":%.1f,\"oxRmssd\":%.1f,\"oxPnn\":%.3f,\"oxDie\":%.1f,"
    "\"stOn\":%d,\"stScan\":%d,\"stConn\":%d,\"stPeer\":\"%s\",\"stRssi\":%d,\"stBat\":%u,"
    "\"stBpm\":%u,\"stCk\":%d,\"stContact\":%d,\"stBeats\":%lu,\"stDrop\":%lu,\"stN\":%d,"
    "\"stRr\":%.0f,\"stMeanRr\":%.0f,\"stSdnn\":%.1f,\"stRmssd\":%.1f,\"stPnn\":%.3f,"
    "\"stDfa1\":%.3f,\"stDfa2\":%.3f,\"stSpec\":%d,\"stVlf\":%.1f,\"stLf\":%.1f,\"stHf\":%.1f,"
    "\"stTot\":%.1f,\"stLfhf\":%.2f,\"stLfNu\":%.3f,\"stHfNu\":%.3f,"
    "\"stPkLf\":%.3f,\"stPkHf\":%.3f,"
    "\"muOn\":%d,\"muConn\":%d,\"muPeer\":\"%s\",\"muRssi\":%d,\"muBat\":%.0f,\"muTemp\":%.0f,"
    "\"muEegHz\":%.0f,\"muPpgHz\":%.0f,\"muPkts\":%lu,\"muGood\":%d,\"muHeadOk\":%d,"
    "\"muHead\":[%.4f,%.4f,%.4f,%.4f,%.4f],\"muHeadAt\":%.2f,"
    "\"muPpgOn\":%d,\"muIr\":%lu,\"muRed\":%lu,\"muPi\":%.3f,\"muBpm\":%.1f,\"muBeatOk\":%d,"
    "\"muCh\":[%s],"
    "\"ptOk\":%d,\"ptEcg\":%d,\"ptPpg\":%d,\"ptPat\":%.1f,\"ptSd\":%.1f,\"ptN\":%d,"
    "\"ptPaired\":%lu,\"ptLost\":%lu,\"ptPath\":%.3f,\"ptPep\":%.0f,"
    "\"ptPwvPat\":%.2f,\"ptPtt\":%.1f,\"ptPwv\":%.2f}",
    FW_VERSION, (unsigned long)(millis() / 1000), (unsigned long)cfgRev,
    (unsigned long)ESP.getFreeHeap(), radioSta ? "sta" : "ap", radioSta ? (int)WiFi.RSSI() : 0,
    s.b0, s.b1, s.db, s.db1, s.bMax0, s.bMax1, s.dbMax, s.dbMax1,
    s.bAvg0, s.bAvg1, s.bRms0, s.statSec, s.pkHz, s.pkAmp, s.pkSnr,
    s.zeroed0 ? 1 : 0, s.zeroed1 ? 1 : 0, s.clip ? 1 : 0, s.fs, s.clk ? 1 : 0,
    isnan(s.tC) ? 0.0 : s.tC, isnan(s.tF) ? 0.0 : s.tF, s.dtdtC, s.dtdtF, s.okC ? 1 : 0, s.okF ? 1 : 0,
    (unsigned long)(haveEdge ? e.onUs : 0), (unsigned long)(haveEdge ? e.perUs : 0),
    (unsigned long)(haveEdge ? e.cycles : 0), coilRunning() ? 1 : 0,
    (rxHave && millis() - rxAtMs < 3000) ? 1 : 0,
    rxHave ? rxState.hz : 0.f, rxHave ? rxState.pwUs : 0.f,
    rxHave ? (int)rxState.state : 0, rxHave ? rxState.elapsed : 0.f, rxHave ? rxState.total : 0.f,
    q.present ? 1 : 0, q.ok ? 1 : 0, q.x, q.y, q.z, q.mag, q.magMax,
    q.rate, q.overflow ? 1 : 0, q.zeroed ? 1 : 0, (int)qcfg.mode, (int)qcfg.rng,
    s.pkFitted ? 1 : 0, s.pkV, s.pkBias, s.pkDbdt, s.pkB,
    s.pkDbdtMax, s.pkBMax, s.pkVrms,
    s.pkActive ? 1 : 0, s.pkLkMag, s.pkLkPhase, s.pkExcHz,
    a.present ? 1 : 0, a.ok ? 1 : 0, (unsigned)a.chip, (unsigned)a.kind, a.sps, a.gain,
    a.measSps, a.lsbUv, a.uv, a.rawUv, a.ppUv, a.rmsUv,
    a.noiseUv, a.sat ? 1 : 0, a.hpHz, a.lpHz,
    a.bpm, a.beatOk ? 1 : 0, (unsigned long)a.beats, a.meanRrMs,
    a.sdnnMs, a.rmssdMs, a.pnn50,
    mg::bioFitsChip(cfg.ads.chip, bp) ? 1 : 0,
    a.noiseUv > 0.f ? mg::bioSnrDb(bp, a.noiseUv) : 0.f, bp.typUv, bp.maxUv,
    1e6f * mg::adsFsrVolts(cfg.ads.chip, a.vref > 0.f ? a.vref : 2.048f, a.gain > 0.f ? a.gain : 1.f),
    fe.rsOhm, fe.cDiffF, fe.cCmF, fe.cInF, fe.rBiasOhm,
    fe.fHpHz, fe.fDiffHz, fe.fCmHz, vcmLo, vcmHi, vcmOk ? 1 : 0,
    x.present ? 1 : 0, x.ok ? 1 : 0, x.sps, (unsigned)x.bits, x.ledMa,
    (unsigned long)x.red, (unsigned long)x.ir, x.redDc, x.irDc, x.irPp,
    x.perfusionPct, x.r, x.spo2, (unsigned)x.why, mg::ppgWhy(x.why),
    x.bpm, x.beatOk ? 1 : 0, (unsigned long)x.beats, x.meanRrMs,
    x.sdnnMs, x.rmssdMs, x.pnn50, isnan(x.dieC) ? 0.0 : x.dieC,
    st.on ? 1 : 0, st.scanning ? 1 : 0, st.connected ? 1 : 0, st.peer, st.rssi,
    (unsigned)st.battery, (unsigned)st.bpm, st.contactKnown ? 1 : 0, st.contact ? 1 : 0,
    (unsigned long)st.beats, (unsigned long)st.dropped, st.rrCount,
    st.lastRrMs, st.meanRrMs, st.sdnnMs, st.rmssdMs, st.pnn50,
    st.dfa1, st.dfa2, st.specOk ? 1 : 0, st.vlf, st.lf, st.hf,
    st.total, st.lfhf, st.lfNu, st.hfNu, st.peakLfHz, st.peakHfHz,
    mu.on ? 1 : 0, mu.connected ? 1 : 0, mu.peer, mu.rssi, mu.battery, mu.tempC,
    mu.eegHz, mu.ppgHz, (unsigned long)mu.packets, mu.goodChans, mu.headOk ? 1 : 0,
    mu.headRel[0], mu.headRel[1], mu.headRel[2], mu.headRel[3], mu.headRel[4], mu.headAlphaTheta,
    mu.ppgOn ? 1 : 0, (unsigned long)mu.ppgIr, (unsigned long)mu.ppgRed,
    mu.ppgPerfusionPct, mu.ppgBpm, mu.ppgBeatOk ? 1 : 0, muCh,
    pt.ok ? 1 : 0, pt.haveEcg ? 1 : 0, pt.havePpg ? 1 : 0, pt.patMs, pt.patSdMs, pt.pairs,
    (unsigned long)pt.paired, (unsigned long)pt.unpaired, pt.pathM, pt.pepMs,
    pt.pwvPat, pt.pttMs, pt.pwvPtt);
  sendJson(200, buf);
}

static char* bigBuf(size_t cap) {
  static char* b = nullptr;
  static size_t have = 0;
  if (cap > have) { free(b); b = (char*)malloc(cap); have = b ? cap : 0; }
  return b;
}

static void handleWave() {
  const int ch = server.hasArg("ch") ? server.arg("ch").toInt() : 0;
  uint32_t us = server.hasArg("us") ? (uint32_t)server.arg("us").toInt() : 1000000;
  const bool trig = server.hasArg("trig") && server.arg("trig") == "1";
  static float mn[240], mx[240];
  float fs = 0, x0 = 0, dx = 0;
  bool trigOk = false;
  const int n = senseWave(ch, us, trig, 240, mn, mx, &fs, &x0, &dx, &trigOk);
  const size_t cap = 160 + (size_t)n * 26;
  char* out = bigBuf(cap);
  if (!out) { sendJson(500, "{\"ok\":false}"); return; }
  int p = snprintf(out, cap, "{\"fs\":%.0f,\"n\":%d,\"x0\":%.1f,\"dx\":%.3f,\"trig\":%d,\"mn\":[", fs, n, x0, dx, trigOk ? 1 : 0);
  for (int i = 0; i < n; i++) p += snprintf(out + p, cap - p, "%s%.1f", i ? "," : "", mn[i]);
  p += snprintf(out + p, cap - p, "],\"mx\":[");
  for (int i = 0; i < n; i++) p += snprintf(out + p, cap - p, "%s%.1f", i ? "," : "", mx[i]);
  snprintf(out + p, cap - p, "]}");
  sendJson(200, out);
}

static void handleSpec() {
  static float bins[256];
  float df = 0;
  const int n = senseSpec(bins, 256, &df);
  const size_t cap = 120 + (size_t)n * 13;
  char* out = bigBuf(cap);
  if (!out) { sendJson(500, "{\"ok\":false}"); return; }
  int p = snprintf(out, cap, "{\"df\":%.4f,\"n\":%d,\"a\":[", df, n);
  for (int i = 0; i < n; i++) p += snprintf(out + p, cap - p, "%s%.2f", i ? "," : "", bins[i]);
  snprintf(out + p, cap - p, "]}");
  sendJson(200, out);
}

static void handleFold() {
  const uint32_t win = server.hasArg("us") ? (uint32_t)server.arg("us").toInt() : 0;
  static float c[240], pp[240];
  uint32_t per = 0, on = 0, cyc = 0;
  float w = 0, pre = 0;
  int filled = 0;
  const int n = senseFold(win, c, pp, 240, &per, &on, &cyc, &w, &pre, &filled);
  const size_t cap = 200 + (size_t)n * 26;
  char* out = bigBuf(cap);
  if (!out) { sendJson(500, "{\"ok\":false}"); return; }
  int p = snprintf(out, cap, "{\"per\":%u,\"on\":%u,\"cyc\":%u,\"win\":%.1f,\"pre\":%.1f,\"fill\":%d,\"n\":%d,\"c\":[",
                   (unsigned)per, (unsigned)on, (unsigned)cyc, w, pre, filled, n);
  for (int i = 0; i < n; i++) p += snprintf(out + p, cap - p, "%s%.1f", i ? "," : "", c[i]);
  p += snprintf(out + p, cap - p, "],\"p\":[");
  for (int i = 0; i < n; i++) p += snprintf(out + p, cap - p, "%s%.1f", i ? "," : "", pp[i]);
  snprintf(out + p, cap - p, "]}");
  sendJson(200, out);
}

static void handleConfigGet() {
  static char doc[1792];
  const int n = mg::pcfgToJson(doc, sizeof doc, cfg);
  sendJson(200, (n > 0 && n < (int)sizeof doc) ? doc : "{}");
}

static void handleConfigPost() {
  if (!server.hasArg("plain")) { sendJson(400, "{\"ok\":false,\"err\":\"no body\"}"); return; }
  const String& body = server.arg("plain");
  if (body.length() > CFG_MAX_BYTES) { sendJson(413, "{\"ok\":false,\"err\":\"too big\"}"); return; }
  mg::ProbeCfg c;
  bool pinsOk = true;
  if (!mg::pcfgFromJson(body.c_str(), body.length(), c, &pinsOk)) {
    sendJson(400, "{\"ok\":false,\"err\":\"bad json\"}");
    return;
  }
  // A pin set the board cannot wire is reported as such and the rest of the push still lands -
  // refusing the whole document over one dropdown is what made the controller unsettable.
  const bool pinsMoved = memcmp(&c.pins, &cfg.pins, sizeof c.pins) != 0;
  cfg = c;
  applyHardware();
  cfgTouch();
  char buf[96];
  snprintf(buf, sizeof buf, "{\"ok\":true,\"rev\":%lu,\"pins\":%s,\"rewired\":%s}",
           (unsigned long)cfgRev, pinsOk ? "true" : "false", pinsMoved ? "true" : "false");
  sendJson(200, buf);
}

// The front end's own scope trace: band-passed microvolts, newest last.
static void handleBio() {
  static float buf[480];
  float fs = 0;
  const int n = adsWave(buf, 480, &fs);
  const size_t cap = 120 + (size_t)n * 12;
  char* out = bigBuf(cap);
  if (!out) { sendJson(500, "{\"ok\":false}"); return; }
  int p = snprintf(out, cap, "{\"fs\":%.1f,\"n\":%d,\"a\":[", fs, n);
  for (int i = 0; i < n; i++) p += snprintf(out + p, cap - p, "%s%.2f", i ? "," : "", buf[i]);
  snprintf(out + p, cap - p, "]}");
  sendJson(200, out);
}

// The oximeter's own trace: band-passed infrared, newest last. That is the pulse - the raw count
// is dominated by a baseline tens of times larger than the pulsing part.
static void handleOx() {
  static float buf[480];
  float fs = 0;
  const int n = maxWave(buf, 480, &fs);
  const size_t cap = 120 + (size_t)n * 12;
  char* out = bigBuf(cap);
  if (!out) { sendJson(500, "{\"ok\":false}"); return; }
  int p = snprintf(out, cap, "{\"fs\":%.1f,\"n\":%d,\"a\":[", fs, n);
  for (int i = 0; i < n; i++) p += snprintf(out + p, cap - p, "%s%.1f", i ? "," : "", buf[i]);
  snprintf(out + p, cap - p, "]}");
  sendJson(200, out);
}

// The tachogram: the interval series itself. It is the one view where a missed beat is obvious to
// a human eye, which matters because a missed beat is what wrecks every statistic computed below.
static void handleRr() {
  static float buf[300];
  const int n = strapRr(buf, 300);
  const size_t cap = 80 + (size_t)n * 7;
  char* out = bigBuf(cap);
  if (!out) { sendJson(500, "{\"ok\":false}"); return; }
  int p = snprintf(out, cap, "{\"n\":%d,\"a\":[", n);
  for (int i = 0; i < n; i++) p += snprintf(out + p, cap - p, "%s%.0f", i ? "," : "", buf[i]);
  snprintf(out + p, cap - p, "]}");
  sendJson(200, out);
}

// One EEG channel's raw trace. Microvolts, newest last.
static void handleEeg() {
  const int ch = server.hasArg("ch") ? server.arg("ch").toInt() : 0;
  static float buf[512];
  float fs = 0;
  const int n = museWave(ch, buf, 512, &fs);
  const size_t cap = 120 + (size_t)n * 10;
  char* out = bigBuf(cap);
  if (!out) { sendJson(500, "{\"ok\":false}"); return; }
  int p = snprintf(out, cap, "{\"fs\":%.0f,\"ch\":%d,\"n\":%d,\"a\":[", fs, ch, n);
  for (int i = 0; i < n; i++) p += snprintf(out + p, cap - p, "%s%.1f", i ? "," : "", buf[i]);
  snprintf(out + p, cap - p, "]}");
  sendJson(200, out);
}

// The paired intervals themselves. Beat-to-beat PAT moves by a few milliseconds, so the scatter
// of this series is how a reader tells a measurement from a run of mispairings.
static void handlePtt() {
  static float buf[64];
  const int n = pttSeries(buf, 64);
  const size_t cap = 80 + (size_t)n * 8;
  char* out = bigBuf(cap);
  if (!out) { sendJson(500, "{\"ok\":false}"); return; }
  int p = snprintf(out, cap, "{\"n\":%d,\"a\":[", n);
  for (int i = 0; i < n; i++) p += snprintf(out + p, cap - p, "%s%.1f", i ? "," : "", buf[i]);
  snprintf(out + p, cap - p, "]}");
  sendJson(200, out);
}

static void handleCmd() {
  const String c = server.arg("c");
  if (c == "zero") senseZero(server.arg("ch").toInt());
  else if (c == "zeroclear") senseZeroClear(server.arg("ch").toInt());
  else if (c == "clear") {
    const String w = server.arg("w");
    senseClearStats(w == "max" ? SENSE_CLR_MAX : (w == "avg" ? SENSE_CLR_AVG : SENSE_CLR_ALL));
  } else if (c == "edgereset") edgeReset();
  else if (c == "qzero") qmcZero();
  else if (c == "qzeroclear") qmcZeroClear();
  else if (c == "qclearmax") qmcClearMax();
  else if (c == "qmode") {
    // Normal is paced by ODR and sips current; continuous free-runs near 1500 Hz. The ODR setting
    // does nothing in continuous mode, which is worth not hiding from whoever is reading the page.
    const int m = server.arg("m").toInt();
    cfg.qmc.mode = (uint8_t)(m == 1 ? QMC_NORMAL : QMC_CONTINUOUS);
    if (server.hasArg("odr")) cfg.qmc.odr = (uint8_t)constrain(server.arg("odr").toInt(), 0, 3);
    if (server.hasArg("rng")) cfg.qmc.rng = (uint8_t)constrain(server.arg("rng").toInt(), 0, 3);
    applyHardware();
    cfgTouch();
  }
  else if (c == "exc") {
    // Active mode from the Live tab: 0 stops the excitation, anything else is the drive frequency
    // (pcfg.h holds it to the 200-2000 Hz band). The lock-in follows whatever is driving.
    const float hz = server.arg("hz").toFloat();
    cfg.pk.exciteHz = hz <= 0.f ? 0.f : (hz < 200.f ? 200.f : (hz > 2000.f ? 2000.f : hz));
    applyHardware();
    cfgTouch();
  }
  else if (c == "pkclear") senseClearStats(SENSE_CLR_PICK);
  else if (c == "adclear") adsClearStats();
  else if (c == "oxclear") maxClearStats();
  else if (c == "stclear") strapClear();
  else if (c == "muclear") museClear();
  else if (c == "ptclear") pttClear();
  else if (c == "defaults") {
    // Back to a board that claims nothing: every pin unassigned, every device off. A board that
    // has been rewired needs this more than it needs eight dropdowns set back one at a time.
    cfg.setDefaults();
    applyHardware();
    cfgTouch();
  }
  else if (c == "adkind") {
    // Picking a modality from the Live tab is a settings change: the band, the rate and the gain
    // all move together, which is the entire point of a preset.
    cfg.ads.kind = (uint8_t)constrain(server.arg("k").toInt(), 0, (int)mg::BIO_EEG);
    cfg.ads.gain = 0.f;        // back to whatever the new preset recommends
    cfg.ads.sps = 0.f;
    applyHardware();
    cfgTouch();
  }
  else { sendJson(400, "{\"ok\":false,\"err\":\"cmd\"}"); return; }
  handleState();
}

static void handleRoot() {
  server.sendHeader("Content-Encoding", "gzip");
  server.sendHeader("Cache-Control", "no-cache");
  server.send_P(200, "text/html; charset=utf-8", (const char*)PROBEUI_GZ, PROBEUI_GZ_LEN);
}

void setup() {
  Serial.begin(115200);
  delay(150);
  prefs.begin("mag-probe", false);

  cfgLoad();
  applyHardware();                 // the ADC scan, the pickup chain and the magnetometer, from cfg
  qmcBegin(qcfg);                  // ... after applyHardware has filled qcfg, so it starts on the
                                   // saved pins rather than probing the defaults first
  SenseCal cal{1.4f, 1.4f, 3.3f, true, 3950.f, 10.f, 10.f, false};
  senseSetCal(cal);
  SenseFilt filt{0, false, 60, 0, 0.f, 0.f};
  senseSetFilt(filt);

  WiFi.persistent(false);
  const String ssid = prefs.getString("wSsid", "");
  if (ssid.length() && prefs.getString("wMode", "ap") == "sta") {
    WiFi.mode(WIFI_STA);
    WiFi.setHostname(HOST_NAME);
    WiFi.begin(ssid.c_str(), prefs.getString("wPass", "").c_str());
    const uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 12000) delay(100);
    radioSta = WiFi.status() == WL_CONNECTED;
  }
  if (!radioSta) {
    WiFi.mode(WIFI_AP);
    WiFi.softAPConfig(IPAddress(192, 168, 4, 1), IPAddress(192, 168, 4, 1), IPAddress(255, 255, 255, 0));
    WiFi.softAP(AP_SSID, nullptr, AP_CHANNEL, 0, 4);
    dns.start(53, "*", IPAddress(192, 168, 4, 1));
  } else if (MDNS.begin(HOST_NAME)) {
    MDNS.addService("http", "tcp", 80);
  }
  esp_wifi_set_ps(WIFI_PS_NONE);
  linkStart();

  server.on("/", HTTP_GET, handleRoot);
  server.on("/api/state", HTTP_GET, handleState);
  server.on("/api/config", HTTP_GET, handleConfigGet);
  server.on("/api/config", HTTP_POST, handleConfigPost);
  server.on("/api/wave", HTTP_GET, handleWave);
  server.on("/api/spec", HTTP_GET, handleSpec);
  server.on("/api/fold", HTTP_GET, handleFold);
  server.on("/api/bio", HTTP_GET, handleBio);
  server.on("/api/ox", HTTP_GET, handleOx);
  server.on("/api/rr", HTTP_GET, handleRr);
  server.on("/api/eeg", HTTP_GET, handleEeg);
  server.on("/api/ptt", HTTP_GET, handlePtt);
  server.on("/api/cmd", HTTP_POST, handleCmd);
  server.onNotFound([]() {
    if (radioSta) { server.send(404, "text/plain", "not found"); return; }
    server.sendHeader("Location", "http://192.168.4.1/");
    server.send(302, "text/plain", "");
  });
  server.begin();

  ArduinoOTA.setHostname(HOST_NAME);
  ArduinoOTA.onStart([]() { senseHold(true); adsHold(true); maxHold(true); });
  ArduinoOTA.onError([](ota_error_t) { senseHold(false); adsHold(false); maxHold(false); });
  ArduinoOTA.begin();

  Serial.printf("Magneto probe %s  %s  free heap %lu\n", FW_VERSION,
                radioSta ? WiFi.localIP().toString().c_str() : "AP 192.168.4.1",
                (unsigned long)ESP.getFreeHeap());
}

void loop() {
  if (!radioSta) dns.processNextRequest();
  server.handleClient();
  ArduinoOTA.handle();

  const uint32_t ms = millis();
  // The two ways this board runs out of room, both of which present as "the page will not load"
  // and neither of which says anything on the serial port unless it is asked to.
  //
  // Stack: every web handler runs on this task, whose stack is 8 kB, and the reply buffers that
  // used to live there grew with each sensor added until one overflowed it and paniced the board.
  // Heap: with Wi-Fi, an AP, a web server, a continuous DMA ADC and a drawer of sensor drivers,
  // the margin is not large, and a server that cannot allocate a connection buffer simply does
  // not answer. Complaining once every five seconds is cheaper than finding either of these twice.
  static uint32_t healthAt = 0;
  if ((uint32_t)(ms - healthAt) >= 5000) {
    healthAt = ms;
    const UBaseType_t headroom = uxTaskGetStackHighWaterMark(nullptr);
    if (headroom < 1024) Serial.printf("loop: only %u bytes of stack left\n", (unsigned)headroom);
    const uint32_t heap = ESP.getFreeHeap();
    if (heap < 24000) Serial.printf("heap: down to %lu bytes - the web server needs room to answer\n",
                                    (unsigned long)heap);
  }
  if (cfgDirty && (uint32_t)(ms - cfgDirtyAt) > 2000) cfgSaveNow();
  static uint32_t txAt = 0, idleAt = 0;
  if ((uint32_t)(ms - idleAt) >= 100) {        // let the edge detector notice the field stopping
    idleAt = ms;
    edgeIdle(esp_timer_get_time());
  }
  if ((uint32_t)(ms - txAt) >= 250) {          // telemetry at 4 Hz: temperatures are slow news
    txAt = ms;
    SenseSnap s;
    senseCopy(s);
    linkSend(s);
  }
  static uint32_t bioAt = 0;
  if ((uint32_t)(ms - bioAt) >= 1000) {        // bio at 1 Hz: all of it moves on the scale of beats
    bioAt = ms;
    linkSendBioSummary();
  }
  delay(2);
}
