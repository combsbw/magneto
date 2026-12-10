#include "qmc.h"

#include <Arduino.h>
#include <Preferences.h>
#include <Wire.h>
#include <math.h>

static const uint8_t ADDR = 0x2C;
static const uint8_t R_CHIPID = 0x00, R_DATA = 0x01, R_STATUS = 0x09, R_CTL1 = 0x0A, R_CTL2 = 0x0B;
static const uint8_t CHIPID = 0x80;
static const uint8_t ST_DRDY = 0x01, ST_OVFL = 0x02;

static portMUX_TYPE qMux = portMUX_INITIALIZER_UNLOCKED;
static QmcSnap qSnap = {};
static QmcCfg qCfg = {false, 5, 6, QMC_CONTINUOUS, QMC_ODR_200, 0, 0, QMC_RNG_8G, 0};
static volatile bool qCfgDirty = false;
static QmcCfg qPend;
static Preferences qPrefs;

static float qZero[3] = {0, 0, 0};
static bool qZeroed = false;
static volatile uint8_t qReq = 0;      // 1 zero, 2 clear zero, 4 clear max
static TaskHandle_t qTask = nullptr;
static bool qPresent = false;

float qmcLsbPerGauss(uint8_t rng) {
  switch (rng & 3) {
    case QMC_RNG_30G: return 1000.f;
    case QMC_RNG_12G: return 2500.f;
    case QMC_RNG_8G:  return 3750.f;
    default:          return 15000.f;   // 2 G
  }
}

static bool wr(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

static bool rd(uint8_t reg, uint8_t* buf, size_t n) {
  Wire.beginTransmission(ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;      // repeated start, as the datasheet asks
  if (Wire.requestFrom((int)ADDR, (int)n) != (int)n) return false;
  for (size_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

// Mode changes have to pass through Suspend, so this always does: suspend, set range and
// set/reset, then the working mode. Cheap, and it removes a whole class of "it only works after a
// power cycle" behaviour.
static bool applyCfg(const QmcCfg& c) {
  const uint8_t ctl2 = (uint8_t)(((c.rng & 3) << 2) | (c.setReset & 3));
  if (!wr(R_CTL1, QMC_SUSPEND)) return false;
  delay(2);
  if (!wr(R_CTL2, ctl2)) return false;
  const uint8_t ctl1 = (uint8_t)(((c.osr2 & 3) << 6) | ((c.osr1 & 3) << 4) |
                                 ((c.odr & 3) << 2) | (c.mode & 3));
  if (!wr(R_CTL1, ctl1)) return false;
  delay(2);
  return true;
}

static void publish(float x, float y, float z, bool ovfl, float rate) {
  portENTER_CRITICAL(&qMux);
  const uint32_t seq = qSnap.seq + 1;
  qSnap.present = qPresent;
  qSnap.ok = true;
  qSnap.x = x; qSnap.y = y; qSnap.z = z;
  qSnap.mag = sqrtf(x * x + y * y + z * z);
  if (qSnap.mag > qSnap.magMax) qSnap.magMax = qSnap.mag;
  qSnap.overflow = ovfl;
  qSnap.rate = rate;
  qSnap.zeroed = qZeroed;
  qSnap.zx = qZero[0]; qSnap.zy = qZero[1]; qSnap.zz = qZero[2];
  qSnap.seq = seq;
  portEXIT_CRITICAL(&qMux);
}

static void qmcTask(void*) {
  uint32_t n = 0, rateAt = millis();
  float rate = 0;
  float lastRaw[3] = {0, 0, 0};
  for (;;) {
    if (qCfgDirty) {
      qCfgDirty = false;
      qCfg = qPend;
      if (qCfg.on) { Wire.end(); Wire.begin(qCfg.sda, qCfg.scl, 400000); applyCfg(qCfg); }
    }
    if (!qCfg.on || !qPresent) { vTaskDelay(pdMS_TO_TICKS(200)); continue; }

    const uint8_t req = qReq;
    if (req) {
      qReq = 0;
      if (req & 1) { qZero[0] = lastRaw[0]; qZero[1] = lastRaw[1]; qZero[2] = lastRaw[2]; qZeroed = true;
                     qPrefs.putBytes("z", qZero, sizeof qZero); qPrefs.putBool("zOn", true); }
      if (req & 2) { qZero[0] = qZero[1] = qZero[2] = 0.f; qZeroed = false; qPrefs.putBool("zOn", false); }
      if (req & 4) { portENTER_CRITICAL(&qMux); qSnap.magMax = 0; portEXIT_CRITICAL(&qMux); }
    }

    uint8_t st = 0;
    if (!rd(R_STATUS, &st, 1)) { vTaskDelay(pdMS_TO_TICKS(5)); continue; }
    if (!(st & ST_DRDY)) { vTaskDelay(1); continue; }     // nothing new; do not re-read stale data

    uint8_t b[6];
    if (!rd(R_DATA, b, 6)) { vTaskDelay(pdMS_TO_TICKS(5)); continue; }
    const int16_t rx = (int16_t)(b[0] | (b[1] << 8));
    const int16_t ry = (int16_t)(b[2] | (b[3] << 8));
    const int16_t rz = (int16_t)(b[4] | (b[5] << 8));

    // counts -> gauss -> microtesla (1 G = 100 uT)
    const float k = 100.f / qmcLsbPerGauss(qCfg.rng);
    lastRaw[0] = rx * k; lastRaw[1] = ry * k; lastRaw[2] = rz * k;

    n++;
    const uint32_t now = millis();
    if (now - rateAt >= 1000) { rate = n * 1000.f / (float)(now - rateAt); n = 0; rateAt = now; }

    publish(lastRaw[0] - qZero[0], lastRaw[1] - qZero[1], lastRaw[2] - qZero[2],
            (st & ST_OVFL) != 0, rate);
  }
}

bool qmcBegin(const QmcCfg& cfg) {
  qCfg = cfg;
  qPrefs.begin("mag-qmc", false);
  size_t zn = qPrefs.getBytesLength("z");
  if (zn == sizeof qZero) { qPrefs.getBytes("z", qZero, sizeof qZero); qZeroed = qPrefs.getBool("zOn", false); }

  if (!cfg.on) return false;
  Wire.begin(cfg.sda, cfg.scl, 400000);
  uint8_t id = 0;
  qPresent = rd(R_CHIPID, &id, 1) && id == CHIPID;
  if (!qPresent) {
    Serial.printf("qmc: no QMC5883P at 0x%02X on SDA %d / SCL %d (id read 0x%02X)\n",
                  ADDR, cfg.sda, cfg.scl, id);
  } else {
    applyCfg(cfg);
    Serial.printf("qmc: QMC5883P up, %s, range %dG\n",
                  cfg.mode == QMC_CONTINUOUS ? "continuous (~1500 Hz)" : "normal",
                  cfg.rng == QMC_RNG_30G ? 30 : cfg.rng == QMC_RNG_12G ? 12 : cfg.rng == QMC_RNG_8G ? 8 : 2);
  }
  portENTER_CRITICAL(&qMux);
  qSnap.present = qPresent;
  portEXIT_CRITICAL(&qMux);
  if (!qTask) xTaskCreatePinnedToCore(qmcTask, "qmc", 4096, nullptr, 3, &qTask, 1);
  return qPresent;
}

void qmcSetCfg(const QmcCfg& cfg) { qPend = cfg; qCfgDirty = true; }
void qmcZero() { qReq |= 1; }
void qmcZeroClear() { qReq |= 2; }
void qmcClearMax() { qReq |= 4; }

void qmcCopy(QmcSnap& out) {
  portENTER_CRITICAL(&qMux);
  out = qSnap;
  portEXIT_CRITICAL(&qMux);
}
