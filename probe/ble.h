// ble.h - one radio, two devices.
//
// The probe can carry a heart-rate strap and a Muse headband at the same time, and NimBLE has one
// scanner. Two drivers each calling start() on it is not two scans - it is one scan whose callback
// belongs to whoever registered last, so the other device is simply never found. That failure
// looks exactly like a device being out of range, which is why it is worth a file of its own.
//
// So: one task owns the scanner, asks each registered client whether an advert is theirs, and
// hands it over. Clients never touch NimBLEScan. The host stays uninitialised until something
// actually wants it, because it costs RAM the measurement side would rather have.
#pragma once
#include <NimBLEDevice.h>

struct BleClientSpec {
  const char* label;
  bool (*wanted)();                              // should we be looking for this right now
  bool (*match)(NimBLEAdvertisedDevice* dev);    // is this advert ours
  bool (*attach)(NimBLEAdvertisedDevice* dev);   // connect and subscribe; true when it took
  bool (*connected)();                           // still attached
};

void bleRegister(const BleClientSpec* spec);     // call before bleStart; the spec must outlive it
void bleStart();                                 // starts the hub task
bool bleUp();                                    // the host is initialised
bool bleScanning();
