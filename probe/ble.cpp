#include "ble.h"

#include <Arduino.h>

static const int BLE_MAX_CLIENTS = 4;
static const BleClientSpec* sSpecs[BLE_MAX_CLIENTS];
static int sN = 0;
static TaskHandle_t sTask = nullptr;
static volatile bool sUp = false;
static volatile bool sScanning = false;

// The scan callback runs on the NimBLE host task, so it does no work beyond deciding whose device
// this is and parking it. Connecting from inside a scan callback is a reliable way to deadlock.
static NimBLEAdvertisedDevice* sFound = nullptr;
static int sFoundFor = -1;
static volatile bool sHaveFound = false;

class HubScanCb : public NimBLEAdvertisedDeviceCallbacks {
  void onResult(NimBLEAdvertisedDevice* dev) override {
    if (sHaveFound) return;
    for (int i = 0; i < sN; i++) {
      const BleClientSpec* s = sSpecs[i];
      if (!s->wanted() || s->connected()) continue;
      if (!s->match(dev)) continue;
      sFound = new NimBLEAdvertisedDevice(*dev);
      sFoundFor = i;
      sHaveFound = true;
      NimBLEDevice::getScan()->stop();
      return;
    }
  }
};
static HubScanCb sScanCb;

static bool anyWanted() {
  for (int i = 0; i < sN; i++) if (sSpecs[i]->wanted()) return true;
  return false;
}
static bool anyMissing() {
  for (int i = 0; i < sN; i++) if (sSpecs[i]->wanted() && !sSpecs[i]->connected()) return true;
  return false;
}

static void bringUp() {
  if (sUp) return;
  NimBLEDevice::init("magneto-probe");
  NimBLEDevice::setPower(ESP_PWR_LVL_P9);
  // Two simultaneous links: a strap and a headband. The default is three, but saying it out loud
  // is cheaper than discovering the limit as a connection that silently refuses.
  NimBLEDevice::setMTU(247);
  NimBLEScan* scan = NimBLEDevice::getScan();
  scan->setAdvertisedDeviceCallbacks(&sScanCb, false);
  scan->setActiveScan(true);           // active: the name is in the scan response, not the advert
  scan->setInterval(100);
  scan->setWindow(80);
  sUp = true;
  Serial.println("ble: host up");
}

static void hubTask(void*) {
  uint32_t scanAt = 0;
  for (;;) {
    if (anyWanted()) bringUp();

    if (sUp && sHaveFound && sFound) {
      const int who = sFoundFor;
      NimBLEAdvertisedDevice* dev = sFound;
      sFound = nullptr;
      sHaveFound = false;
      sScanning = false;
      if (who >= 0 && who < sN) {
        const BleClientSpec* s = sSpecs[who];
        if (!s->attach(dev)) Serial.printf("ble: %s did not attach\n", s->label);
      }
      delete dev;
    } else if (sUp && anyMissing() && (uint32_t)(millis() - scanAt) > 4000) {
      scanAt = millis();
      sScanning = true;
      NimBLEDevice::getScan()->start(3, nullptr, false);
    } else if (!anyMissing()) {
      sScanning = false;
    }
    vTaskDelay(pdMS_TO_TICKS(100));
  }
}

void bleRegister(const BleClientSpec* spec) {
  if (sN < BLE_MAX_CLIENTS) sSpecs[sN++] = spec;
}

void bleStart() {
  if (!sTask) xTaskCreatePinnedToCore(hubTask, "blehub", 5120, nullptr, 2, &sTask, 1);
}

bool bleUp() { return sUp; }
bool bleScanning() { return sScanning; }
