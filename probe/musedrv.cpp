#include "musedrv.h"

#include <Arduino.h>
#include <NimBLEDevice.h>
#include <math.h>
#include <string.h>

#include "beat.h"
#include "ble.h"
#include "filt.h"
#include "ppg.h"

// 512 samples at 256 Hz is two seconds per analysis window: long enough that the FFT resolves
// 0.5 Hz (so delta is more than one bin) and short enough that the page feels live.
static const int WIN = 512;

static MuseCfg sCfg = {false, "", "21", true};
static MuseCfg sPend;
static volatile bool sDirty = false;
static volatile bool sClear = false;
static portMUX_TYPE sMux = portMUX_INITIALIZER_UNLOCKED;
static MuseSnap sSnap = {};
static TaskHandle_t sTask = nullptr;

static NimBLEClient* sClient = nullptr;
static NimBLERemoteCharacteristic* sControl = nullptr;
static volatile bool sConnected = false;
static char sPeer[32] = {0};

// Per EEG channel: a ring of the newest WIN samples, plus the counters quality is decided from.
// The rings and the FFT scratch are 16 kB between them, allocated only once a headband is actually
// configured. Held statically they were 16 kB of internal RAM permanently unavailable to the web
// server on a board that usually has no headband attached.
struct Chan {
  float* ring;
  volatile uint32_t w;
  uint32_t railed, total;
  uint16_t lastIdx;
  bool haveIdx;
  uint32_t drops;
};
static Chan sCh[mg::MUSE_EEG_CH];
static float* sScratchA = nullptr;
static float* sScratchB = nullptr;
static float* sScratchC = nullptr;

// One block for all of it, PSRAM first. Either every buffer is there or none is, so the rest of
// the file only has to check one pointer.
static bool museAlloc() {
  if (sScratchA) return true;
  const size_t n = (size_t)WIN * (mg::MUSE_EEG_CH + 3);
  float* blk = (float*)heap_caps_malloc(n * sizeof(float), MALLOC_CAP_SPIRAM);
  if (!blk) blk = (float*)malloc(n * sizeof(float));
  if (!blk) {
    Serial.println("muse: not enough memory for the EEG buffers");
    return false;
  }
  memset(blk, 0, n * sizeof(float));
  for (int i = 0; i < mg::MUSE_EEG_CH; i++) sCh[i].ring = blk + (size_t)i * WIN;
  sScratchA = blk + (size_t)mg::MUSE_EEG_CH * WIN;
  sScratchB = sScratchA + WIN;
  sScratchC = sScratchB + WIN;
  return true;
}
static MuseChan sOut[mg::MUSE_EEG_CH];
static int sGood = 0;
static bool sHeadOk = false;
static float sHeadRel[mg::EEG_BANDS] = {0};
static float sHeadAt = 0.f;

// Optical: the Muse's own photodiode channels, through the same chain the MAX30102 uses so the two
// cannot disagree about what a perfusion index is.
static mg::PpgChannel sPpgIr, sPpgRed;
static mg::BeatDetect sPpgBeat;
static volatile uint32_t sPpgIrRaw = 0, sPpgRedRaw = 0, sPpgAmbRaw = 0;
static bool sPpgPrimed = false;

static volatile uint32_t sPackets = 0;
static volatile float sBattery = 0.f, sTempC = 0.f;
static uint32_t sEegSamples = 0, sPpgSamples = 0, sRateAt = 0;
static float sEegHz = 0.f, sPpgHz = 0.f;

// ---- notifications ----------------------------------------------------------------------------
// These run on the NimBLE host task. They unpack and store; everything expensive happens in the
// driver's own task, because a 512-point FFT inside a radio callback stalls the link.
static void onEeg(int ch, const uint8_t* data, size_t len) {
  mg::MuseEegPacket p;
  if (!mg::museEegParse(data, (int)len, p)) return;
  Chan& c = sCh[ch];
  if (!c.ring) return;
  c.drops += (uint32_t)mg::museGap(c.lastIdx, p.index, c.haveIdx);
  c.lastIdx = p.index;
  c.haveIdx = true;
  for (int i = 0; i < mg::MUSE_EEG_PER_PKT; i++) {
    if (mg::museEegRailed(p.raw[i])) c.railed++;
    c.total++;
    c.ring[c.w % WIN] = p.uv[i];
    c.w = c.w + 1;
  }
  sEegSamples += mg::MUSE_EEG_PER_PKT;
  sPackets++;
}

static void onPpg(int ch, const uint8_t* data, size_t len) {
  mg::MusePpgPacket p;
  if (!mg::musePpgParse(data, (int)len, p)) return;
  for (int i = 0; i < mg::MUSE_PPG_PER_PKT; i++) {
    if (ch == 1) {
      sPpgIrRaw = p.v[i];
      sPpgIr.push((float)p.v[i]);
      sPpgBeat.push(sPpgIr.ac());
    } else if (ch == 2) {
      sPpgRedRaw = p.v[i];
      sPpgRed.push((float)p.v[i]);
    } else {
      sPpgAmbRaw = p.v[i];
    }
  }
  if (ch == 1) sPpgSamples += mg::MUSE_PPG_PER_PKT;
}

static void onTelemetry(const uint8_t* data, size_t len) {
  mg::MuseTelemetry t;
  if (!mg::museTelemetryParse(data, (int)len, t)) return;
  sBattery = t.batteryPct;
  sTempC = (float)t.tempC;
}

// NimBLE hands the characteristic back, so one callback can serve all of them by identity.
static NimBLERemoteCharacteristic* sEegChr[mg::MUSE_EEG_CH] = {nullptr};
static NimBLERemoteCharacteristic* sPpgChr[mg::MUSE_PPG_CH] = {nullptr};
static NimBLERemoteCharacteristic* sTelChr = nullptr;

static void onNotify(NimBLERemoteCharacteristic* chr, uint8_t* data, size_t len, bool) {
  for (int i = 0; i < mg::MUSE_EEG_CH; i++) if (chr == sEegChr[i]) { onEeg(i, data, len); return; }
  for (int i = 0; i < mg::MUSE_PPG_CH; i++) if (chr == sPpgChr[i]) { onPpg(i, data, len); return; }
  if (chr == sTelChr) onTelemetry(data, len);
}

// ---- connecting ---------------------------------------------------------------------------------
static bool museWanted() { return sCfg.on; }
static bool museIsConnected() { return sConnected; }

static bool museMatch(NimBLEAdvertisedDevice* dev) {
  // The Muse advertises its own service UUID. The name filter is for a room with two of them.
  if (!dev->isAdvertisingService(NimBLEUUID(mg::MUSE_SERVICE))) {
    const std::string n = dev->getName();
    if (n.find("Muse") == std::string::npos) return false;
  }
  if (sCfg.name[0]) {
    const std::string n = dev->getName();
    if (n.find(sCfg.name) == std::string::npos) return false;
  }
  return true;
}

class MuseClientCb : public NimBLEClientCallbacks {
  void onDisconnect(NimBLEClient*) override { sConnected = false; }
};
static MuseClientCb sClientCb;

static bool writeCmd(const char* text) {
  if (!sControl) return false;
  uint8_t buf[16];
  const int n = mg::museCmd(text, buf, sizeof buf);
  return n > 0 && sControl->writeValue(buf, (size_t)n, true);
}

static bool museAttach(NimBLEAdvertisedDevice* dev) {
  if (!sClient) {
    sClient = NimBLEDevice::createClient();
    sClient->setClientCallbacks(&sClientCb, false);
    sClient->setConnectionParams(12, 12, 0, 400);
    sClient->setConnectTimeout(10);
  }
  if (!sClient->connect(dev)) return false;
  NimBLERemoteService* svc = sClient->getService(NimBLEUUID(mg::MUSE_SERVICE));
  if (!svc) { sClient->disconnect(); return false; }
  sControl = svc->getCharacteristic(NimBLEUUID(mg::MUSE_CONTROL));
  if (!sControl) { sClient->disconnect(); return false; }

  int subscribed = 0;
  for (int i = 0; i < mg::MUSE_EEG_CH; i++) {
    sEegChr[i] = svc->getCharacteristic(NimBLEUUID(mg::museEegUuid(i)));
    if (sEegChr[i] && sEegChr[i]->canNotify() && sEegChr[i]->subscribe(true, onNotify)) subscribed++;
    else sEegChr[i] = nullptr;
  }
  if (sCfg.ppg) {
    for (int i = 0; i < mg::MUSE_PPG_CH; i++) {
      sPpgChr[i] = svc->getCharacteristic(NimBLEUUID(mg::musePpgUuid(i)));
      if (!(sPpgChr[i] && sPpgChr[i]->canNotify() && sPpgChr[i]->subscribe(true, onNotify)))
        sPpgChr[i] = nullptr;
    }
  }
  sTelChr = svc->getCharacteristic(NimBLEUUID(mg::MUSE_TELEMETRY));
  if (sTelChr && sTelChr->canNotify()) sTelChr->subscribe(true, onNotify);

  if (!subscribed) { sClient->disconnect(); return false; }

  // The preset decides which characteristics produce data AT ALL. Sending 'd' without choosing one
  // gives a connection that is up, subscribed, and silent - which reads as a dead headband.
  char preset[8];
  snprintf(preset, sizeof preset, "p%s", sCfg.preset[0] ? sCfg.preset : "21");
  writeCmd(preset);
  delay(50);
  writeCmd("s");                 // status, so the control characteristic answers at least once
  delay(50);
  writeCmd("d");                 // start streaming

  snprintf(sPeer, sizeof sPeer, "%s", dev->getName().c_str());
  if (!sPeer[0]) snprintf(sPeer, sizeof sPeer, "%s", dev->getAddress().toString().c_str());
  sConnected = true;
  Serial.printf("muse: connected to %s, %d EEG channels\n", sPeer, subscribed);
  return true;
}

static const BleClientSpec kSpec = {"muse", museWanted, museMatch, museAttach, museIsConnected};

// ---- analysis -------------------------------------------------------------------------------------
static void analyse() {
  if (!sScratchA) return;
  sGood = 0;
  float relSum[mg::EEG_BANDS] = {0};
  float atSum = 0;
  int used = 0;
  for (int i = 0; i < mg::MUSE_EEG_CH; i++) {
    Chan& c = sCh[i];
    MuseChan& o = sOut[i];
    o.drops = c.drops;
    const uint32_t w = c.w;
    if (w < (uint32_t)WIN) { o.quality = mg::EEG_FLAT; o.rmsUv = 0.f; continue; }
    for (int k = 0; k < WIN; k++) sScratchA[k] = c.ring[(w - WIN + k) % WIN];
    o.railedFrac = c.total ? (float)c.railed / (float)c.total : 0.f;
    const mg::EegBands b = mg::eegAnalyse(sScratchA, WIN, mg::MUSE_EEG_HZ, sScratchB, sScratchC);
    o.rmsUv = b.rmsUv;
    o.peakHz = b.peakHz;
    o.alphaTheta = b.alphaTheta;
    o.betaAlpha = b.betaAlpha;
    for (int k = 0; k < mg::EEG_BANDS; k++) { o.bandUv2[k] = b.uv2[k]; o.bandRel[k] = b.rel[k]; }
    o.quality = mg::eegQuality(o.railedFrac, o.rmsUv);
    // The head average uses only the channels that were worth using. Averaging a railed electrode
    // in is how a headband that is half off still reports a confident alpha fraction.
    if (o.quality == mg::EEG_GOOD) {
      sGood++;
      used++;
      for (int k = 0; k < mg::EEG_BANDS; k++) relSum[k] += b.rel[k];
      atSum += b.alphaTheta;
    }
  }
  sHeadOk = used > 0;
  if (used) {
    for (int k = 0; k < mg::EEG_BANDS; k++) sHeadRel[k] = relSum[k] / (float)used;
    sHeadAt = atSum / (float)used;
  } else {
    for (int k = 0; k < mg::EEG_BANDS; k++) sHeadRel[k] = 0.f;
    sHeadAt = 0.f;
  }
}

static void publish() {
  MuseSnap s = {};
  s.on = sCfg.on;
  s.connected = sConnected;
  snprintf(s.peer, sizeof s.peer, "%s", sConnected ? sPeer : "");
  s.rssi = sConnected && sClient ? sClient->getRssi() : 0;
  s.battery = sBattery;
  s.tempC = sTempC;
  s.eegHz = sEegHz;
  s.ppgHz = sPpgHz;
  s.packets = sPackets;
  s.goodChans = sGood;
  for (int i = 0; i < mg::MUSE_EEG_CH; i++) s.ch[i] = sOut[i];
  s.headOk = sHeadOk;
  for (int k = 0; k < mg::EEG_BANDS; k++) s.headRel[k] = sHeadRel[k];
  s.headAlphaTheta = sHeadAt;
  s.ppgOn = sCfg.ppg && sPpgChr[1] != nullptr;
  s.ppgIr = sPpgIrRaw;
  s.ppgRed = sPpgRedRaw;
  s.ppgAmb = sPpgAmbRaw;
  s.ppgPerfusionPct = mg::ppgPerfusionPct(sPpgIr);
  s.ppgBeatOk = sPpgBeat.confident();
  s.ppgBpm = s.ppgBeatOk ? sPpgBeat.bpm() : 0.f;
  portENTER_CRITICAL(&sMux);
  const uint32_t seq = sSnap.seq + 1;
  sSnap = s;
  sSnap.seq = seq;
  portEXIT_CRITICAL(&sMux);
}

static void museTask(void*) {
  uint32_t anAt = 0, pubAt = 0, kaAt = 0;
  for (;;) {
    if (sDirty) {
      sDirty = false;
      const bool wasOn = sCfg.on;
      sCfg = sPend;
      if (!sCfg.on && wasOn && sClient && sConnected) {
        writeCmd("h");
        sClient->disconnect();
      }
      if (!sPpgPrimed) {
        sPpgIr.configure(mg::MUSE_PPG_HZ);
        sPpgRed.configure(mg::MUSE_PPG_HZ);
        sPpgBeat.configure(mg::MUSE_PPG_HZ);
        sPpgPrimed = true;
      }
    }
    if (sClear) {
      sClear = false;
      for (int i = 0; i < mg::MUSE_EEG_CH; i++) {
        sCh[i].railed = sCh[i].total = sCh[i].drops = 0;
        sCh[i].haveIdx = false;
      }
      sPackets = 0;
      sPpgIr.reset();
      sPpgRed.reset();
      sPpgBeat.reset();
    }

    const uint32_t now = millis();
    if ((uint32_t)(now - sRateAt) >= 1000) {
      const float dt = (float)(uint32_t)(now - sRateAt) / 1000.f;
      sEegHz = dt > 0.f ? (float)sEegSamples / dt : 0.f;
      sPpgHz = dt > 0.f ? (float)sPpgSamples / dt : 0.f;
      sEegSamples = sPpgSamples = 0;
      sRateAt = now;
    }
    // The headband drops a link that goes quiet, so the connection is held open even when nothing
    // is being read from it.
    if (sConnected && (uint32_t)(now - kaAt) >= 5000) { kaAt = now; writeCmd("k"); }
    if ((uint32_t)(now - anAt) >= 500) { anAt = now; if (sConnected) analyse(); }
    if ((uint32_t)(now - pubAt) >= 250) { pubAt = now; publish(); }
    vTaskDelay(pdMS_TO_TICKS(50));
  }
}

// ---- public -------------------------------------------------------------------------------------
bool museBegin(const MuseCfg& cfg) {
  sPend = cfg;
  sDirty = true;
  // No headband configured, no task, no buffers, and no Bluetooth host brought up on its account.
  if (!sTask && cfg.on) {
    if (!museAlloc()) return false;
    bleRegister(&kSpec);
    bleStart();
    xTaskCreatePinnedToCore(museTask, "muse", 8192, nullptr, 2, &sTask, 1);
  }
  return true;
}

void museSetCfg(const MuseCfg& cfg) {
  sPend = cfg;
  sDirty = true;
}

void museCopy(MuseSnap& out) {
  portENTER_CRITICAL(&sMux);
  out = sSnap;
  portEXIT_CRITICAL(&sMux);
}

void museClear() { sClear = true; }

int museWave(int ch, float* out, int maxN, float* fsOut) {
  if (fsOut) *fsOut = mg::MUSE_EEG_HZ;
  if (ch < 0 || ch >= mg::MUSE_EEG_CH) return 0;
  const Chan& c = sCh[ch];
  if (!c.ring) return 0;
  const uint32_t w = c.w;
  int n = (int)(w < (uint32_t)WIN ? w : (uint32_t)WIN);
  if (n > maxN) n = maxN;
  for (int i = 0; i < n; i++) out[i] = c.ring[(w - n + i) % WIN];
  return n;
}
