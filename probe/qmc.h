// qmc.h - QMC5883P three-axis magnetometer, read continuously on its own task.
//
// Why this sits beside the 49E sensors rather than replacing them: the 49E is a single-axis part
// that happily follows a coil pulse at kilohertz, but it only sees the component along its own
// axis and its zero drifts with its supply. The QMC5883P gives a calibrated three-axis vector in
// real units, so it is the right instrument for "how big is the field here, and which way does it
// point" - and the wrong one for "what shape is the edge", because it tops out at 1500 Hz.
//
// Register facts worth stating, because they are easy to get backwards (datasheet rev A):
//   * ODR<3:2> in 0x0A selects 10/50/100/200 Hz, and it only governs NORMAL mode. CONTINUOUS mode
//     free-runs at its own rate - the spec table gives 1500 Hz as the maximum - and ignores ODR.
//     Picking "continuous" and then wondering why ODR does nothing is the obvious trap.
//   * The mode bits must pass through Suspend when changing between Normal/Single/Continuous.
//   * Sensitivity follows the range exactly: 1000 / 2500 / 3750 / 15000 LSB per gauss for
//     30 / 12 / 8 / 2 G, i.e. the usable span is always +/-30000 LSB.
//   * OVFL (0x09 bit 1) latches when any axis leaves [-30000, 30000] and clears when 0x09 is read,
//     so the status byte has to be read every sample or an overflow is lost.
#pragma once
#include <stdint.h>

enum QmcMode : uint8_t { QMC_SUSPEND = 0, QMC_NORMAL = 1, QMC_SINGLE = 2, QMC_CONTINUOUS = 3 };
enum QmcOdr  : uint8_t { QMC_ODR_10 = 0, QMC_ODR_50 = 1, QMC_ODR_100 = 2, QMC_ODR_200 = 3 };
enum QmcRng  : uint8_t { QMC_RNG_30G = 0, QMC_RNG_12G = 1, QMC_RNG_8G = 2, QMC_RNG_2G = 3 };

struct QmcCfg {
  bool on;
  int8_t sda, scl;
  uint8_t mode;      // QmcMode
  uint8_t odr;       // QmcOdr - normal mode only
  uint8_t osr1;      // 0..3 -> oversample 8/4/2/1 (bandwidth)
  uint8_t osr2;      // 0..3 -> downsample 1/2/4/8
  uint8_t rng;       // QmcRng
  uint8_t setReset;  // 0 set+reset, 1 set only, 2/3 off
};

struct QmcSnap {
  bool present;            // the chip answered and its ID matched
  bool ok;                 // a fresh sample arrived recently
  float x, y, z;           // microtesla, zero-corrected
  float mag;               // |B|
  float magMax;            // since the last clear
  float rate;              // measured samples per second
  bool overflow;           // an axis left the usable span since the last look
  bool zeroed;
  float zx, zy, zz;        // stored offsets, microtesla
  uint32_t seq;
};

bool qmcBegin(const QmcCfg& cfg);     // safe to call again; reconfigures in place
void qmcSetCfg(const QmcCfg& cfg);
void qmcZero();                        // take the present field as the offset (hard iron + earth)
void qmcZeroClear();
void qmcClearMax();
void qmcCopy(QmcSnap& out);
float qmcLsbPerGauss(uint8_t rng);
