#include "linkradio.h"

#include <Arduino.h>
#include <Preferences.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <string.h>

static const uint8_t kBroadcast[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

static portMUX_TYPE lMux = portMUX_INITIALIZER_UNLOCKED;
static LinkRole lRole = LINK_ROLE_CONTROL;
static bool lUp = false;
static uint8_t lPeer[6] = {0};
static bool lPaired = false;
static Preferences lPrefs;

static mg::LinkTelem lTelem;
static mg::LinkBio lBio;
static bool lBioNew = false;
static mg::LinkState lState;
static volatile bool lTelemNew = false, lStateNew = false;
static mg::LinkWatch lWatch;
static volatile uint32_t lTxOk = 0, lTxFail = 0;

static bool peerAdd(const uint8_t mac[6]) {
  if (esp_now_is_peer_exist(mac)) return true;
  esp_now_peer_info_t p = {};
  memcpy(p.peer_addr, mac, 6);
  p.channel = 0;            // 0 = whatever channel Wi-Fi is on; the two boards must already agree
  p.encrypt = false;
  p.ifidx = WiFi.getMode() & WIFI_MODE_AP ? WIFI_IF_AP : WIFI_IF_STA;
  return esp_now_add_peer(&p) == ESP_OK;
}

// Pairing is first-come and then sticky: the first well-formed frame claims the slot and the
// address is remembered, so a second probe switched on nearby cannot quietly take over a running
// treatment's safety source.
static void claim(const uint8_t mac[6]) {
  memcpy(lPeer, mac, 6);
  lPaired = true;
  peerAdd(lPeer);
  lPrefs.putBytes("peer", lPeer, 6);
  Serial.printf("link: paired with %02x:%02x:%02x:%02x:%02x:%02x\n",
                mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

static void onRecv(const uint8_t* mac, const uint8_t* data, int len) {
  if (!mac || !data) return;
  if (lPaired && memcmp(mac, lPeer, 6) != 0) return;      // not our peer: ignore entirely

  const uint32_t now = millis();
  if (lRole == LINK_ROLE_CONTROL) {
    // The bio summary rides the same link at its own rate. It is NOT part of the freshness watch:
    // a probe with no bio sensors sends none, and the safety path must not read that as silence.
    if (mg::linkOk<mg::LinkBio>(data, len, mg::LINK_BIO)) {
      const mg::LinkBio* b = (const mg::LinkBio*)data;
      portENTER_CRITICAL_ISR(&lMux);
      memcpy(&lBio, b, sizeof lBio);
      lBioNew = true;
      portEXIT_CRITICAL_ISR(&lMux);
      return;
    }
    if (!mg::linkOk<mg::LinkTelem>(data, len, mg::LINK_TELEM)) return;
    const mg::LinkTelem* f = (const mg::LinkTelem*)data;
    portENTER_CRITICAL_ISR(&lMux);
    const bool fresh = lWatch.onFrame(now, f->h.seq, f->upMs);
    if (fresh) { memcpy(&lTelem, f, sizeof lTelem); lTelemNew = true; }
    portEXIT_CRITICAL_ISR(&lMux);
    if (fresh && !lPaired) claim(mac);
  } else {
    if (!mg::linkOk<mg::LinkState>(data, len, mg::LINK_STATE)) return;
    const mg::LinkState* f = (const mg::LinkState*)data;
    portENTER_CRITICAL_ISR(&lMux);
    const bool fresh = lWatch.onFrame(now, f->h.seq, now);
    if (fresh) { memcpy(&lState, f, sizeof lState); lStateNew = true; }
    portEXIT_CRITICAL_ISR(&lMux);
    if (fresh && !lPaired) claim(mac);
  }
}

static void onSent(const uint8_t*, esp_now_send_status_t st) {
  if (st == ESP_NOW_SEND_SUCCESS) lTxOk++;
  else lTxFail++;
}

bool linkBegin(LinkRole role) {
  lRole = role;
  if (lUp) { esp_now_deinit(); lUp = false; }
  lPrefs.begin("mag-link", false);
  size_t n = lPrefs.getBytesLength("peer");
  if (n == 6) {
    lPrefs.getBytes("peer", lPeer, 6);
    lPaired = memcmp(lPeer, "\0\0\0\0\0\0", 6) != 0;
  }
  if (esp_now_init() != ESP_OK) { Serial.println("link: esp-now did not start"); return false; }
  esp_now_register_recv_cb(onRecv);
  esp_now_register_send_cb(onSent);
  peerAdd(kBroadcast);                 // so an unpaired device can still be heard
  if (lPaired) peerAdd(lPeer);
  lUp = true;
  Serial.printf("link: esp-now up on channel %d%s\n", linkChannel(),
                lPaired ? "" : ", listening for a peer");
  return true;
}

void linkEnd() {
  if (!lUp) return;
  esp_now_deinit();
  lUp = false;
}

bool linkRunning() { return lUp; }
const uint8_t* linkPeer() { return lPeer; }
bool linkPaired() { return lPaired; }

void linkForget() {
  if (lPaired && lUp) esp_now_del_peer(lPeer);
  memset(lPeer, 0, 6);
  lPaired = false;
  lPrefs.remove("peer");
  portENTER_CRITICAL(&lMux);
  lWatch.reset();
  portEXIT_CRITICAL(&lMux);
}

int linkChannel() {
  uint8_t ch = 0;
  wifi_second_chan_t sec;
  if (esp_wifi_get_channel(&ch, &sec) != ESP_OK) return 0;
  return ch;
}

template <typename T>
static bool sendFrame(const T& f) {
  if (!lUp) return false;
  const uint8_t* to = lPaired ? lPeer : kBroadcast;   // broadcast until a peer answers
  return esp_now_send(to, (const uint8_t*)&f, sizeof f) == ESP_OK;
}

bool linkSendTelem(const mg::LinkTelem& f) { return sendFrame(f); }
bool linkSendState(const mg::LinkState& f) { return sendFrame(f); }
bool linkSendBio(const mg::LinkBio& f) { return sendFrame(f); }

bool linkTakeTelem(mg::LinkTelem& out) {
  bool got = false;
  portENTER_CRITICAL(&lMux);
  if (lTelemNew) { memcpy(&out, &lTelem, sizeof out); lTelemNew = false; got = true; }
  portEXIT_CRITICAL(&lMux);
  return got;
}

bool linkTakeBio(mg::LinkBio& out) {
  bool got = false;
  portENTER_CRITICAL(&lMux);
  if (lBioNew) { memcpy(&out, &lBio, sizeof out); lBioNew = false; got = true; }
  portEXIT_CRITICAL(&lMux);
  return got;
}

bool linkTakeState(mg::LinkState& out) {
  bool got = false;
  portENTER_CRITICAL(&lMux);
  if (lStateNew) { memcpy(&out, &lState, sizeof out); lStateNew = false; got = true; }
  portEXIT_CRITICAL(&lMux);
  return got;
}

void linkWatchStep(uint32_t nowMs, uint32_t timeoutMs) {
  portENTER_CRITICAL(&lMux);
  lWatch.step(nowMs, timeoutMs);
  portEXIT_CRITICAL(&lMux);
}

const mg::LinkWatch& linkWatch() { return lWatch; }
uint32_t linkTxOk() { return lTxOk; }
uint32_t linkTxFail() { return lTxFail; }
