#include "adsdrv.h"

#include <Arduino.h>
#include <SPI.h>
#include <math.h>
#include <string.h>

#include "beat.h"
#include "filt.h"
#include "pttlink.h"

// SPI mode 1 for both parts (CPOL = 0, CPHA = 1). 2 MHz is well inside what either will take and
// leaves the signal integrity of a hand-wired header alone.
static const uint32_t kSpiHz = 2000000;
static const int RING_N = 2048;

static SPIClass* sSpi = nullptr;
static AdsCfg sCfg = {mg::ADS_NONE, -1, -1, -1, -1, -1, mg::BIO_ECG, 0.f, 0.f, 2.048f, true, true, 60, 0};
static volatile bool sDirty = false;
static AdsCfg sPend;
static portMUX_TYPE sMux = portMUX_INITIALIZER_UNLOCKED;
static AdsSnap sSnap = {};
static TaskHandle_t sTask = nullptr;
static volatile bool sHold = false;
static volatile bool sClear = false;

// On the heap, and only once a converter is actually configured. As a static array this was 8 kB
// of internal RAM held permanently for hardware that is usually not fitted - and on a board
// running Wi-Fi, an AP, a web server and a continuous DMA ADC, that is the difference between the
// server having buffers to answer with and not. PSRAM first when the board has it.
static float* sRing = nullptr;
static volatile uint32_t sRingW = 0;

static bool adsAlloc() {
  if (sRing) return true;
  sRing = (float*)heap_caps_malloc(RING_N * sizeof(float), MALLOC_CAP_SPIRAM);
  if (!sRing) sRing = (float*)malloc(RING_N * sizeof(float));
  if (sRing) memset(sRing, 0, RING_N * sizeof(float));
  return sRing != nullptr;
}

static mg::BandPass sBand;
static mg::BandState sBandSt;
static mg::Biquad sNotch = {1.f, 0.f, 0.f, 0.f, 0.f};
static mg::BiquadState sNotchSt;
static mg::BeatDetect sBeat;

static float sGain = 1.f, sVref = 2.048f, sSps = 0.f, sMeas = 0.f;
static uint32_t sBeats = 0;
static float sPkHi = -1e30f, sPkLo = 1e30f;
static double sSq = 0;
static uint32_t sStatN = 0;
static bool sSatRun = false;
static uint32_t sSatAt = 0;

static inline void csLow() { if (sCfg.cs >= 0) digitalWrite(sCfg.cs, LOW); }
static inline void csHigh() { if (sCfg.cs >= 0) digitalWrite(sCfg.cs, HIGH); }

static void xfer(const uint8_t* tx, uint8_t* rx, size_t n) {
  if (!sSpi) return;
  sSpi->beginTransaction(SPISettings(kSpiHz, MSBFIRST, SPI_MODE1));
  csLow();
  for (size_t i = 0; i < n; i++) {
    const uint8_t b = sSpi->transfer(tx ? tx[i] : 0x00);
    if (rx) rx[i] = b;
  }
  csHigh();
  sSpi->endTransaction();
}

static void cmd1(uint8_t c) { xfer(&c, nullptr, 1); }

// ---- ADS1220 ------------------------------------------------------------------------------------
static bool ads1220Setup(float wantSps, float gain) {
  cmd1(mg::ADS1220_RESET);
  delayMicroseconds(500);
  const uint8_t gi = mg::ads1220GainIdx(gain);
  const uint8_t mode = wantSps > 1000.f ? mg::ADS1220_MODE_TURBO : mg::ADS1220_MODE_NORMAL;
  const uint8_t dr = mg::ads1220DrFor(mode, wantSps);
  sSps = mg::ads1220Rate(mode, dr);
  sGain = mg::ads1220GainFor(gi);
  // The 50/60 Hz FIR is only legal at 20 SPS normal (5 SPS duty-cycle); the datasheet says write
  // 00b at every other rate, and writing it anyway gets a filter nobody asked for.
  const bool firOk = (mode == mg::ADS1220_MODE_NORMAL && dr == 0);
  const uint8_t fir = firOk ? (sCfg.notchHz == 50 ? mg::ADS1220_FIR_50 : mg::ADS1220_FIR_60) : mg::ADS1220_FIR_OFF;
  uint8_t regs[4] = {
    mg::ads1220Reg0(mg::ads1220MuxDiff(sCfg.pair), gi, false),
    mg::ads1220Reg1(dr, mode, true, false, false),                 // continuous conversion
    mg::ads1220Reg2(sCfg.intRef ? mg::ADS1220_VREF_INT : mg::ADS1220_VREF_EXT0, fir, false, 0),
    mg::ads1220Reg3(0, 0, false),
  };
  uint8_t tx[5] = {mg::ads1220Wreg(0, 4), regs[0], regs[1], regs[2], regs[3]};
  xfer(tx, nullptr, 5);
  // Read them back: a part that is not there, or is wired wrong, returns zeros or 0xFF, and
  // "present" has to mean the chip answered rather than that a pin was assigned.
  uint8_t rtx[5] = {mg::ads1220Rreg(0, 4), 0, 0, 0, 0};
  uint8_t rrx[5] = {0};
  xfer(rtx, rrx, 5);
  if (memcmp(rrx + 1, regs, 4) != 0) return false;
  cmd1(mg::ADS1220_START);
  sVref = sCfg.intRef ? 2.048f : sCfg.vref;
  return true;
}

static bool ads1220Read(int32_t* code) {
  if (sCfg.drdy >= 0 && digitalRead(sCfg.drdy) != LOW) return false;
  uint8_t rx[3] = {0};
  xfer(nullptr, rx, 3);
  *code = mg::adsCode24(rx[0], rx[1], rx[2]);
  return true;
}

// ---- ADS1256 ------------------------------------------------------------------------------------
static void ads1256WriteReg(uint8_t reg, uint8_t val) {
  uint8_t tx[3] = {mg::ads1256Wreg(reg), 0x00, val};
  xfer(tx, nullptr, 3);
}
static uint8_t ads1256ReadReg(uint8_t reg) {
  uint8_t tx[3] = {mg::ads1256Rreg(reg), 0x00, 0x00};
  uint8_t rx[3] = {0};
  xfer(tx, rx, 3);
  return rx[2];
}

static bool ads1256Setup(float wantSps, float gain) {
  cmd1(mg::ADS1256_RESET);
  delay(5);
  cmd1(mg::ADS1256_SDATAC);
  const uint8_t gi = mg::ads1256GainIdx(gain);
  const mg::AdsRate r = mg::ads1256RateFor(wantSps);
  sGain = mg::ads1256GainFor(gi);
  sSps = r.sps;
  // The input buffer is on: a biopotential front end sits behind 10k series resistors and an
  // unbuffered input would load them.
  ads1256WriteReg(mg::ADS1256_R_STATUS, mg::ads1256Status(false, true, true));
  ads1256WriteReg(mg::ADS1256_R_MUX, mg::ads1256Mux(sCfg.pair ? 2 : 0, sCfg.pair ? 3 : 1));
  ads1256WriteReg(mg::ADS1256_R_ADCON, mg::ads1256Adcon(0, 0, gi));
  ads1256WriteReg(mg::ADS1256_R_DRATE, r.code);
  if (ads1256ReadReg(mg::ADS1256_R_DRATE) != r.code) return false;
  cmd1(mg::ADS1256_SELFCAL);
  delay(10);
  cmd1(mg::ADS1256_SYNC);
  cmd1(mg::ADS1256_WAKEUP);
  cmd1(mg::ADS1256_RDATAC);
  sVref = sCfg.vref > 0.f ? sCfg.vref : 2.5f;
  return true;
}

static bool ads1256Read(int32_t* code) {
  if (sCfg.drdy >= 0 && digitalRead(sCfg.drdy) != LOW) return false;
  uint8_t rx[3] = {0};
  xfer(nullptr, rx, 3);     // already in RDATAC: DRDY falling means three bytes are waiting
  *code = mg::adsCode24(rx[0], rx[1], rx[2]);
  return true;
}

// ---- common -------------------------------------------------------------------------------------
static void rebuildFilters() {
  const mg::BioPreset p = mg::bioPreset(sCfg.kind);
  sBand = mg::bandCoeffs(p.hpHz, p.lpHz, sSps > 0.f ? sSps : 1.f);
  sBandSt = mg::BandState{};
  sNotch = sCfg.notch ? mg::notchCoeffs((float)sCfg.notchHz, sSps > 0.f ? sSps : 1.f, 12.f)
                      : mg::Biquad{1.f, 0.f, 0.f, 0.f, 0.f};
  sNotchSt = mg::BiquadState{};
  sBeat.configure(sSps);
  sPkHi = -1e30f;
  sPkLo = 1e30f;
  sSq = 0;
  sStatN = 0;
  sBeats = 0;
}

static bool startChip() {
  if (!sSpi || sCfg.chip == mg::ADS_NONE) return false;
  const mg::BioPreset p = mg::bioPreset(sCfg.kind);
  const float wantSps = sCfg.sps > 0.f ? sCfg.sps : p.sps;
  const float wantGain = sCfg.gain > 0.f ? sCfg.gain : p.gain;
  const bool ok = sCfg.chip == mg::ADS_1256 ? ads1256Setup(wantSps, wantGain)
                                            : ads1220Setup(wantSps, wantGain);
  rebuildFilters();
  return ok;
}

static void openBus() {
  if (sSpi) { sSpi->end(); delete sSpi; sSpi = nullptr; }
  if (sCfg.chip == mg::ADS_NONE || sCfg.sck < 0 || sCfg.miso < 0 || sCfg.mosi < 0) return;
  if (sCfg.cs >= 0) { pinMode(sCfg.cs, OUTPUT); digitalWrite(sCfg.cs, HIGH); }
  if (sCfg.drdy >= 0) pinMode(sCfg.drdy, INPUT_PULLUP);
  sSpi = new SPIClass(HSPI);
  sSpi->begin(sCfg.sck, sCfg.miso, sCfg.mosi, -1);   // CS driven by hand: the parts need it held
}

static void publish(bool present, bool ok, float uv, float rawUv) {
  AdsSnap s = {};
  s.present = present;
  s.ok = ok;
  s.chip = sCfg.chip;
  s.kind = sCfg.kind;
  s.sps = sSps;
  s.measSps = sMeas;
  s.gain = sGain;
  s.vref = sVref;
  s.lsbUv = 1e6f * mg::adsLsbVolts(sCfg.chip, sVref, sGain);
  s.uv = uv;
  s.rawUv = rawUv;
  s.ppUv = (sPkHi > sPkLo) ? (sPkHi - sPkLo) : 0.f;
  s.rmsUv = sStatN ? (float)sqrt(sSq / sStatN) : 0.f;
  s.noiseUv = sCfg.chip == mg::ADS_1220 ? mg::ads1220NoiseUv(sSps, sGain) : 0.f;
  s.sat = sSatRun && (uint32_t)(millis() - sSatAt) < 1000;
  s.beats = sBeats;
  s.beatOk = sBeat.confident();
  s.bpm = s.beatOk ? sBeat.bpm() : 0.f;
  s.sdnnMs = s.beatOk ? sBeat.sdnnMs() : 0.f;
  s.rmssdMs = s.beatOk ? sBeat.rmssdMs() : 0.f;
  s.pnn50 = s.beatOk ? sBeat.pnn50() : 0.f;
  s.meanRrMs = s.beatOk ? sBeat.meanRrMs() : 0.f;
  const mg::BioPreset p = mg::bioPreset(sCfg.kind);
  s.hpHz = p.hpHz;
  s.lpHz = p.lpHz;
  portENTER_CRITICAL(&sMux);
  const uint32_t seq = sSnap.seq + 1;
  sSnap = s;
  sSnap.seq = seq;
  portEXIT_CRITICAL(&sMux);
}

static void adsTask(void*) {
  bool present = false;
  uint32_t lastSample = 0, rateT0 = 0, rateN = 0, pubAt = 0;
  float measured = 0.f;
  float uv = 0.f, rawUv = 0.f;
  for (;;) {
    if (sDirty) {
      sDirty = false;
      sCfg = sPend;
      openBus();
      present = startChip();
      lastSample = millis();
    }
    if (sHold || !present) {
      publish(present, false, 0.f, 0.f);
      vTaskDelay(pdMS_TO_TICKS(100));
      continue;
    }
    if (sClear) {
      sClear = false;
      sPkHi = -1e30f;
      sPkLo = 1e30f;
      sSq = 0;
      sStatN = 0;
      sBeats = 0;
      sBeat.reset();
    }

    int32_t code = 0;
    const bool got = sCfg.chip == mg::ADS_1256 ? ads1256Read(&code) : ads1220Read(&code);
    if (got) {
      lastSample = millis();
      rateN++;
      if (mg::adsSaturated(code)) { sSatRun = true; sSatAt = millis(); }
      rawUv = 1e6f * mg::adsVolts(sCfg.chip, code, sVref, sGain);
      float x = rawUv;
      if (mg::bandActive(sBand)) x = mg::bandStep(sBand, sBandSt, x);
      if (sCfg.notch) x = mg::biquadStep(sNotch, sNotchSt, x);
      uv = x;
      if (sRing) {
        sRing[sRingW % RING_N] = x;
        sRingW = sRingW + 1;
      }
      if (x > sPkHi) sPkHi = x;
      if (x < sPkLo) sPkLo = x;
      sSq += (double)x * (double)x;
      sStatN++;
      if (sBeat.push(x)) {
        sBeats++;
        // The other half of pulse arrival time. Only the cardiac preset produces R waves; an EMG
        // burst detected as a "beat" would pair with a pulse and give a number out of nothing.
        if (sCfg.kind == mg::BIO_ECG) pttOnEcgBeat(esp_timer_get_time());
      }
    } else {
      // Nothing from DRDY for a while is the chip gone, not the chip quiet.
      if ((uint32_t)(millis() - lastSample) > 2000) {
        present = startChip();
        lastSample = millis();
      }
      vTaskDelay(1);
    }

    const uint32_t now = millis();
    const uint32_t span = (uint32_t)(now - rateT0);
    if (span >= 1000) {
      // The converter's rate is set by its own oscillator, so this is not a calibration - it is a
      // check that the loop is actually keeping up with it. Reading fewer samples than the chip
      // produces loses them silently, and the page is told rather than left to wonder.
      measured = (float)rateN * 1000.f / (float)(span ? span : 1);
      rateN = 0;
      rateT0 = now;
    }
    if ((uint32_t)(now - pubAt) >= 50) {
      pubAt = now;
      sMeas = measured;
      publish(present, (uint32_t)(now - lastSample) < 1000, uv, rawUv);
    }
  }
}

// ---- public -------------------------------------------------------------------------------------
bool adsBegin(const AdsCfg& cfg) {
  sPend = cfg;
  sDirty = true;
  // No converter, no task. A 6 kB stack is 6 kB whether or not anything is on the other end of it.
  if (!sTask && cfg.chip != mg::ADS_NONE) {
    adsAlloc();
    xTaskCreatePinnedToCore(adsTask, "ads", 6144, nullptr, 4, &sTask, 1);
  }
  return true;
}

void adsSetCfg(const AdsCfg& cfg) {
  sPend = cfg;
  sDirty = true;
}

void adsCopy(AdsSnap& out) {
  portENTER_CRITICAL(&sMux);
  out = sSnap;
  portEXIT_CRITICAL(&sMux);
}

void adsClearStats() { sClear = true; }
void adsHold(bool hold) { sHold = hold; }

int adsWave(float* out, int maxN, float* fsOut) {
  if (fsOut) *fsOut = sSps;
  if (!sRing) return 0;
  const uint32_t w = sRingW;
  int n = (int)(w < (uint32_t)RING_N ? w : (uint32_t)RING_N);
  if (n > maxN) n = maxN;
  for (int i = 0; i < n; i++) out[i] = sRing[(w - n + i) % RING_N];
  return n;
}
