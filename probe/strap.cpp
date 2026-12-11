#include "strap.h"

#include <Arduino.h>
#include <NimBLEDevice.h>
#include <math.h>
#include <string.h>

#include "hrm.h"
#include "hrv.h"

// NimBLE rather than Bluedroid: this board is already running Wi-Fi, a soft AP, ESP-NOW, a
// continuous DMA ADC and two sensor tasks, and the Bluedroid stack wants about 100 kB more RAM
// than NimBLE for the same job. BLE stays off until a strap is actually configured.
static StrapCfg sCfg = {false, ""};
static StrapCfg sPend;
static volatile bool sDirty = false;
static volatile bool sClear = false;
static portMUX_TYPE sMux = portMUX_INITIALIZER_UNLOCKED;
static StrapSnap sSnap = {};
static TaskHandle_t sTask = nullptr;

static mg::RrSeries sRr;
static uint32_t sBeats = 0, sDropped = 0;
static bool sRadioUp = false;

static NimBLEAdvertisedDevice* sFound = nullptr;
static volatile bool sHaveFound = false;
static NimBLEClient* sClient = nullptr;
static volatile bool sConnected = false;
static char sPeer[32] = {0};
static volatile int sRssi = 0;
static volatile uint8_t sBattery = 0;
static volatile uint16_t sBpm = 0;
static volatile bool sContactKnown = false, sContact = false;

// Statistics are recomputed on a timer, not per notification: the Lomb-Scargle periodogram over a
// few hundred intervals is far too much work to do inside a radio callback.
static float sWork[mg::HRV_RR_MAX];
static float sClean[mg::HRV_RR_MAX];
static mg::HrvSpectrum sSpec = {};
static float sSdnn = 0, sRmssd = 0, sPnn50 = 0, sDfa1 = 0, sDfa2 = 0, sMeanRr = 0;
static int sCleanN = 0;

// ---- notification ---------------------------------------------------------------------------------
static void onHrm(NimBLERemoteCharacteristic*, uint8_t* data, size_t len, bool) {
  mg::HrmPacket p;
  if (!mg::hrmParse(data, (int)len, p)) return;      // a short packet is not a packet of zeros
  sBpm = p.bpm;
  sContactKnown = p.contactKnown;
  sContact = p.contact == mg::HRM_CONTACT_OK;
  for (int i = 0; i < p.rrN; i++) {
    sRr.push(p.rrMs[i]);
    sBeats++;
  }
}

// ---- scanning and connecting -----------------------------------------------------------------------
class ScanCb : public NimBLEAdvertisedDeviceCallbacks {
  void onResult(NimBLEAdvertisedDevice* dev) override {
    if (sHaveFound) return;
    if (!dev->isAdvertisingService(NimBLEUUID(mg::BLE_UUID_HRS))) return;
    // A name filter is how a specific strap is chosen when several are in the room. Empty means
    // the first heart-rate device that answers - which is right when there is only one.
    if (sCfg.name[0]) {
      const std::string n = dev->getName();
      if (n.find(sCfg.name) == std::string::npos) return;
    }
    sFound = new NimBLEAdvertisedDevice(*dev);
    sHaveFound = true;
    NimBLEDevice::getScan()->stop();
  }
};
static ScanCb sScanCb;

class ClientCb : public NimBLEClientCallbacks {
  void onDisconnect(NimBLEClient*) override { sConnected = false; }
};
static ClientCb sClientCb;

static void readBattery(NimBLEClient* c) {
  NimBLERemoteService* bas = c->getService(NimBLEUUID(mg::BLE_UUID_BAS));
  if (!bas) return;
  NimBLERemoteCharacteristic* lvl = bas->getCharacteristic(NimBLEUUID(mg::BLE_UUID_BAT_LVL));
  if (!lvl || !lvl->canRead()) return;
  const std::string v = lvl->readValue();
  if (v.size() == 1) sBattery = (uint8_t)v[0];
}

static bool connectTo(NimBLEAdvertisedDevice* dev) {
  if (!sClient) {
    sClient = NimBLEDevice::createClient();
    sClient->setClientCallbacks(&sClientCb, false);
    sClient->setConnectionParams(12, 12, 0, 400);
    sClient->setConnectTimeout(8);
  }
  if (!sClient->connect(dev)) return false;
  NimBLERemoteService* hrs = sClient->getService(NimBLEUUID(mg::BLE_UUID_HRS));
  if (!hrs) { sClient->disconnect(); return false; }
  NimBLERemoteCharacteristic* hrm = hrs->getCharacteristic(NimBLEUUID(mg::BLE_UUID_HRM));
  if (!hrm || !hrm->canNotify() || !hrm->subscribe(true, onHrm)) {
    sClient->disconnect();
    return false;
  }
  snprintf(sPeer, sizeof sPeer, "%s", dev->getName().c_str());
  if (!sPeer[0]) snprintf(sPeer, sizeof sPeer, "%s", dev->getAddress().toString().c_str());
  sRssi = dev->getRSSI();
  readBattery(sClient);
  sConnected = true;
  Serial.printf("strap: connected to %s\n", sPeer);
  return true;
}

// ---- statistics -------------------------------------------------------------------------------------
static void recompute() {
  const int n = sRr.copy(sWork, mg::HRV_RR_MAX);
  if (n < 5) {
    sCleanN = 0;
    sSdnn = sRmssd = sPnn50 = sDfa1 = sDfa2 = sMeanRr = 0;
    sSpec = mg::HrvSpectrum{};
    return;
  }
  // Clean first, always. One missed beat roughly doubles RMSSD, and every number below is computed
  // from the same cleaned series so they cannot disagree about which beats were real.
  int dropped = 0;
  sCleanN = mg::hrvClean(sWork, n, sClean, &dropped);
  sDropped = (uint32_t)dropped;
  sMeanRr = mg::hrvMean(sClean, sCleanN);
  sSdnn = mg::hrvSdnn(sClean, sCleanN);
  sRmssd = mg::hrvRmssd(sClean, sCleanN);
  sPnn50 = mg::hrvPnn50(sClean, sCleanN);
  sDfa1 = mg::hrvDfa(sClean, sCleanN, 4, 16);
  sDfa2 = mg::hrvDfa(sClean, sCleanN, 16, 64);
  sSpec = mg::hrvSpectrum(sClean, sCleanN);
}

static void publish(bool scanning) {
  StrapSnap s = {};
  s.on = sCfg.on;
  s.scanning = scanning;
  s.connected = sConnected;
  snprintf(s.peer, sizeof s.peer, "%s", sConnected ? sPeer : "");
  s.rssi = sConnected && sClient ? sClient->getRssi() : 0;
  s.battery = sBattery;
  s.bpm = sBpm;
  s.contactKnown = sContactKnown;
  s.contact = sContact;
  s.beats = sBeats;
  s.dropped = sDropped;
  s.meanRrMs = sMeanRr;
  s.lastRrMs = sRr.n ? sRr.at(sRr.n - 1) : 0.f;
  s.sdnnMs = sSdnn;
  s.rmssdMs = sRmssd;
  s.pnn50 = sPnn50;
  s.dfa1 = sDfa1;
  s.dfa2 = sDfa2;
  s.specOk = sSpec.ok;
  s.vlf = sSpec.vlf;
  s.lf = sSpec.lf;
  s.hf = sSpec.hf;
  s.total = sSpec.total;
  s.lfhf = sSpec.lfhf;
  s.lfNu = sSpec.lfNu;
  s.hfNu = sSpec.hfNu;
  s.peakLfHz = sSpec.peakLfHz;
  s.peakHfHz = sSpec.peakHfHz;
  s.rrCount = sCleanN;
  portENTER_CRITICAL(&sMux);
  const uint32_t seq = sSnap.seq + 1;
  sSnap = s;
  sSnap.seq = seq;
  portEXIT_CRITICAL(&sMux);
}

static void strapTask(void*) {
  uint32_t statAt = 0, pubAt = 0, scanAt = 0;
  bool scanning = false;
  for (;;) {
    if (sDirty) {
      sDirty = false;
      const bool wasOn = sCfg.on;
      sCfg = sPend;
      // Switching it off disconnects and stops scanning, but the NimBLE host stays initialised -
      // the stack does not give its memory back cleanly, and tearing it down and up again is a
      // better way to find stack bugs than to save RAM. Off means off the air, not unloaded.
      if (!sCfg.on && wasOn && sClient && sConnected) sClient->disconnect();
      if (sCfg.on && !sRadioUp) {
        // Starting the radio is deferred until a strap is actually wanted: it costs RAM that the
        // measurement side would rather have, and most of the time there is no strap.
        NimBLEDevice::init("magneto-probe");
        NimBLEDevice::setPower(ESP_PWR_LVL_P9);
        NimBLEScan* scan = NimBLEDevice::getScan();
        scan->setAdvertisedDeviceCallbacks(&sScanCb, false);
        scan->setActiveScan(true);
        scan->setInterval(100);
        scan->setWindow(80);
        sRadioUp = true;
        Serial.println("strap: bluetooth up, looking for a heart-rate device");
      }
    }
    if (sClear) {
      sClear = false;
      sRr.reset();
      sBeats = 0;
      sDropped = 0;
      recompute();
    }

    if (sCfg.on && sRadioUp) {
      if (sHaveFound && sFound) {
        sHaveFound = false;
        scanning = false;
        if (!connectTo(sFound)) Serial.println("strap: could not attach to the heart-rate service");
        delete sFound;
        sFound = nullptr;
      } else if (!sConnected && (uint32_t)(millis() - scanAt) > 4000) {
        scanAt = millis();
        scanning = true;
        NimBLEDevice::getScan()->start(3, nullptr, false);
      }
    }

    const uint32_t now = millis();
    // Once a second: the statistics move on the timescale of beats, and the periodogram is far too
    // much work to do inside a notification callback.
    if ((uint32_t)(now - statAt) >= 1000) { statAt = now; recompute(); }
    if ((uint32_t)(now - pubAt) >= 250) { pubAt = now; publish(scanning && !sConnected); }
    vTaskDelay(pdMS_TO_TICKS(50));
  }
}

// ---- public -------------------------------------------------------------------------------------
bool strapBegin(const StrapCfg& cfg) {
  sPend = cfg;
  sDirty = true;
  if (!sTask) xTaskCreatePinnedToCore(strapTask, "strap", 6144, nullptr, 2, &sTask, 1);
  return true;
}

void strapSetCfg(const StrapCfg& cfg) {
  sPend = cfg;
  sDirty = true;
}

void strapCopy(StrapSnap& out) {
  portENTER_CRITICAL(&sMux);
  out = sSnap;
  portEXIT_CRITICAL(&sMux);
}

void strapClear() { sClear = true; }

int strapRr(float* out, int maxN) {
  const int n = sRr.n < maxN ? sRr.n : maxN;
  for (int i = 0; i < n; i++) out[i] = sRr.at(sRr.n - n + i);
  return n;
}
