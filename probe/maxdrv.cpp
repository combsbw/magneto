#include "maxdrv.h"

#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <string.h>

#include "beat.h"
#include "max3010x.h"
#include "ppg.h"
#include "pttlink.h"

// Its own I2C peripheral rather than sharing the magnetometer's. The ESP32-S3 has two, the two
// parts are on separate breakouts anyway, and two FreeRTOS tasks on one TwoWire would need a lock
// around every transaction to be safe - which is a lot of care to take for no benefit here.
static TwoWire sBus(1);
static const int RING_N = 1024;

static MaxCfg sCfg = {false, -1, -1, 100.f, 3, 1, 2, true, 6.4f};
static MaxCfg sPend;
static volatile bool sDirty = false;
static volatile bool sHold = false;
static volatile bool sClear = false;
static portMUX_TYPE sMux = portMUX_INITIALIZER_UNLOCKED;
static MaxSnap sSnap = {};
static TaskHandle_t sTask = nullptr;

static mg::PpgChannel sRed, sIr;
static mg::BeatDetect sBeat;
// On the heap, and only once an oximeter is configured - see the note in adsdrv.cpp.
static float* sRing = nullptr;
static volatile uint32_t sRingW = 0;

static bool maxAlloc() {
  if (sRing) return true;
  sRing = (float*)heap_caps_malloc(RING_N * sizeof(float), MALLOC_CAP_SPIRAM);
  if (!sRing) sRing = (float*)malloc(RING_N * sizeof(float));
  if (sRing) memset(sRing, 0, RING_N * sizeof(float));
  return sRing != nullptr;
}

static float sSps = 0.f;
static uint8_t sPw = 3, sLed = 32;
static uint32_t sBeats = 0;
static bool sRailed = false;
static uint32_t sRailAt = 0;
static float sDieC = NAN;

// ---- I2C ----------------------------------------------------------------------------------------
static bool wr(uint8_t reg, uint8_t val) {
  sBus.beginTransmission(mg::MAX3010X_ADDR);
  sBus.write(reg);
  sBus.write(val);
  return sBus.endTransmission() == 0;
}

static bool rd(uint8_t reg, uint8_t* out, size_t n) {
  sBus.beginTransmission(mg::MAX3010X_ADDR);
  sBus.write(reg);
  if (sBus.endTransmission(false) != 0) return false;
  const size_t got = sBus.requestFrom((int)mg::MAX3010X_ADDR, (int)n);
  if (got != n) return false;
  for (size_t i = 0; i < n; i++) out[i] = (uint8_t)sBus.read();
  return true;
}

static bool rd1(uint8_t reg, uint8_t* out) { return rd(reg, out, 1); }

// ---- setup --------------------------------------------------------------------------------------
static bool setup30102() {
  uint8_t id = 0;
  if (!rd1(mg::MAXR_PART_ID, &id) || id != mg::MAX3010X_PART_ID) {
    Serial.printf("max3010x: no MAX30102 at 0x%02X on SDA %d / SCL %d (id read 0x%02X)\n",
                  mg::MAX3010X_ADDR, sCfg.sda, sCfg.scl, id);
    return false;
  }
  wr(mg::MAXR_MODE_CFG, mg::maxModeCfg(0, false, true));     // RESET, self-clearing
  delay(10);
  // The write and read pointers must be cleared on entering SpO2 mode or the first samples read
  // are whatever was left in the FIFO from before.
  wr(mg::MAXR_FIFO_WR, 0);
  wr(mg::MAXR_OVF_CNT, 0);
  wr(mg::MAXR_FIFO_RD, 0);
  wr(mg::MAXR_FIFO_CFG, mg::maxFifoCfg(sCfg.avgIdx, true, 15));
  sPw = sCfg.pwIdx & 3;
  // Ask for a rate the chosen pulse width can actually carry. The part would otherwise program
  // the fastest legal one silently, leaving every filter in this file tuned to a rate that is not
  // the rate - a wrong time base that looks like a working sensor.
  const uint8_t sr = mg::maxRateIdxFitting(sCfg.sps, sPw);
  sSps = mg::maxSampleRate(sr) / (float)mg::maxSmpAve(sCfg.avgIdx);
  wr(mg::MAXR_SPO2_CFG, mg::maxSpo2Cfg(sCfg.rangeIdx, sr, sPw));
  sLed = mg::maxLedCode(sCfg.ledMa);
  wr(mg::MAXR_LED1_PA, sLed);      // LED1 is red
  wr(mg::MAXR_LED2_PA, sLed);      // LED2 is infrared
  wr(mg::MAXR_MODE_CFG, mg::maxModeCfg(mg::MAX_MODE_SPO2, false, false));

  uint8_t back = 0;
  if (!rd1(mg::MAXR_SPO2_CFG, &back) || back != mg::maxSpo2Cfg(sCfg.rangeIdx, sr, sPw)) return false;

  sRed.configure(sSps);
  sIr.configure(sSps);
  sBeat.configure(sSps);
  sBeats = 0;
  Serial.printf("max3010x: up, %.0f S/s effective, %d-bit, LEDs %.1f mA\n",
                sSps, mg::maxAdcBits(sPw), mg::maxLedMa(sLed));
  return true;
}

static void readDie() {
  wr(mg::MAXR_TEMP_CFG, 1);
  delay(30);
  uint8_t t[2] = {0, 0};
  if (rd(mg::MAXR_TEMP_INT, t, 1) && rd(mg::MAXR_TEMP_FRAC, t + 1, 1))
    sDieC = mg::maxDieTempC((int8_t)t[0], t[1]);
}

// ---- the loop -------------------------------------------------------------------------------------
static int drainFifo() {
  uint8_t wrp = 0, rdp = 0;
  if (!rd1(mg::MAXR_FIFO_WR, &wrp) || !rd1(mg::MAXR_FIFO_RD, &rdp)) return -1;
  int n = (int)wrp - (int)rdp;
  if (n < 0) n += 32;                      // the FIFO is circular: the pointers wrap at 32
  if (n == 0) return 0;
  if (n > 16) n = 16;                      // bounded per pass so one slow read cannot stall the task

  uint8_t buf[16 * 6];
  if (!rd(mg::MAXR_FIFO_DATA, buf, (size_t)n * 6)) return -1;
  // These samples sat in the FIFO. Timestamping them all as "now" would put a batch of them at
  // the same instant and smear the pulse foot by the whole drain interval, so each is back-dated
  // by its position - the newest is now, the one before it one sample period earlier.
  const int64_t nowUs = esp_timer_get_time();
  const int64_t stepUs = sSps > 0.f ? (int64_t)(1e6f / sSps) : 0;
  for (int i = 0; i < n; i++) {
    const uint8_t* p = buf + i * 6;
    const uint32_t red = mg::maxFifoSample(p[0], p[1], p[2]);   // LED1 first, then LED2
    const uint32_t ir = mg::maxFifoSample(p[3], p[4], p[5]);
    if (mg::maxRailed(red) || mg::maxRailed(ir)) { sRailed = true; sRailAt = millis(); }
    sRed.push((float)red);
    sIr.push((float)ir);
    const bool beat = sBeat.push(sIr.ac());
    if (beat) sBeats++;
    pttOnPpg(sIr.ac(), nowUs - (int64_t)(n - 1 - i) * stepUs, beat);
    if (sRing) {
      sRing[sRingW % RING_N] = sIr.ac();
      sRingW = sRingW + 1;
    }
    portENTER_CRITICAL(&sMux);
    sSnap.red = red;
    sSnap.ir = ir;
    portEXIT_CRITICAL(&sMux);
  }
  return n;
}

static void publish(bool present, bool ok) {
  const float pi = mg::ppgPerfusionPct(sIr);
  const float r = mg::ppgRatioOfRatios(sRed, sIr);
  const bool railed = sRailed && (uint32_t)(millis() - sRailAt) < 1000;
  const uint8_t why = mg::ppgValidity(sIr.dc(), pi, sBeat.confident(), railed);

  MaxSnap s = {};
  portENTER_CRITICAL(&sMux);
  s.red = sSnap.red;
  s.ir = sSnap.ir;
  portEXIT_CRITICAL(&sMux);
  s.present = present;
  s.ok = ok;
  s.sps = sSps;
  s.bits = (uint8_t)mg::maxAdcBits(sPw);
  s.ledMa = mg::maxLedMa(sLed);
  s.redDc = sRed.dc();
  s.irDc = sIr.dc();
  s.redPp = sRed.acPp();
  s.irPp = sIr.acPp();
  s.ac = sIr.ac();
  s.perfusionPct = pi;
  s.r = r;
  // A saturation is only published when every precondition holds. Showing a number that happens
  // to be 97 while a finger is off the sensor is worse than showing nothing.
  s.spo2 = (why == mg::PPG_OK) ? mg::ppgSpo2FromR(r) : 0.f;
  s.why = why;
  s.railed = railed;
  s.beatOk = sBeat.confident();
  s.bpm = s.beatOk ? sBeat.bpm() : 0.f;
  s.sdnnMs = s.beatOk ? sBeat.sdnnMs() : 0.f;
  s.rmssdMs = s.beatOk ? sBeat.rmssdMs() : 0.f;
  s.pnn50 = s.beatOk ? sBeat.pnn50() : 0.f;
  s.meanRrMs = s.beatOk ? sBeat.meanRrMs() : 0.f;
  s.beats = sBeats;
  s.dieC = sDieC;
  portENTER_CRITICAL(&sMux);
  const uint32_t seq = sSnap.seq + 1;
  sSnap = s;
  sSnap.seq = seq;
  portEXIT_CRITICAL(&sMux);
}

static void maxTask(void*) {
  bool present = false;
  uint32_t lastData = 0, pubAt = 0, ledAt = 0, dieAt = 0, retryAt = 0;
  for (;;) {
    if (sDirty) {
      sDirty = false;
      sCfg = sPend;
      sBus.end();
      present = false;
      if (sCfg.on && sCfg.sda >= 0 && sCfg.scl >= 0) {
        sBus.begin(sCfg.sda, sCfg.scl, 400000);
        present = setup30102();
      }
      lastData = millis();
    }
    if (!sCfg.on || sHold) {
      publish(present, false);
      vTaskDelay(pdMS_TO_TICKS(200));
      continue;
    }
    if (sClear) {
      sClear = false;
      sRed.reset();
      sIr.reset();
      sBeat.reset();
      sBeats = 0;
      sRailed = false;
    }
    if (!present) {
      // Retry slowly rather than hammering a bus with nothing on it.
      if ((uint32_t)(millis() - retryAt) > 3000) {
        retryAt = millis();
        if (sCfg.sda >= 0 && sCfg.scl >= 0) present = setup30102();
      }
      publish(false, false);
      vTaskDelay(pdMS_TO_TICKS(200));
      continue;
    }

    const int got = drainFifo();
    if (got < 0) {
      present = false;                     // the part stopped answering: say so, do not coast
      retryAt = millis();
    } else if (got > 0) {
      lastData = millis();
    }

    const uint32_t now = millis();
    if (sCfg.autoLed && (uint32_t)(now - ledAt) >= 500) {
      ledAt = now;
      const uint8_t next = mg::maxAutoLed(sLed, (uint32_t)sIr.dc());
      if (next != sLed) {
        sLed = next;
        wr(mg::MAXR_LED1_PA, sLed);
        wr(mg::MAXR_LED2_PA, sLed);
      }
    }
    if ((uint32_t)(now - dieAt) >= 10000) { dieAt = now; readDie(); }
    if ((uint32_t)(now - pubAt) >= 50) {
      pubAt = now;
      publish(present, (uint32_t)(now - lastData) < 1000);
    }
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

// ---- public -------------------------------------------------------------------------------------
bool maxBegin(const MaxCfg& cfg) {
  sPend = cfg;
  sDirty = true;
  if (!sTask && cfg.on) {
    maxAlloc();
    xTaskCreatePinnedToCore(maxTask, "max3010x", 5120, nullptr, 3, &sTask, 1);
  }
  return true;
}

void maxSetCfg(const MaxCfg& cfg) {
  sPend = cfg;
  sDirty = true;
}

void maxCopy(MaxSnap& out) {
  portENTER_CRITICAL(&sMux);
  out = sSnap;
  portEXIT_CRITICAL(&sMux);
}

void maxClearStats() { sClear = true; }
void maxHold(bool hold) { sHold = hold; }

int maxWave(float* out, int maxN, float* fsOut) {
  if (fsOut) *fsOut = sSps;
  if (!sRing) return 0;
  const uint32_t w = sRingW;
  int n = (int)(w < (uint32_t)RING_N ? w : (uint32_t)RING_N);
  if (n > maxN) n = maxN;
  for (int i = 0; i < n; i++) out[i] = sRing[(w - n + i) % RING_N];
  return n;
}
