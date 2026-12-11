// linkradio.h - ESP-NOW transport for the controller/probe link (wire format lives in link.h).
#pragma once
#include <stdint.h>
#include "link.h"

enum LinkRole : uint8_t { LINK_ROLE_CONTROL = 0, LINK_ROLE_PROBE = 1 };

// Starts ESP-NOW on whatever channel Wi-Fi is already using. Safe to call again; it re-arms.
bool linkBegin(LinkRole role);
void linkEnd();
bool linkRunning();

// The peer this device is locked to, or all-zero while it is still listening for one. Pairing is
// first-come: the first well-formed frame from a peer claims the slot, and the address is kept in
// NVS so a reboot does not re-open it. linkForget() re-opens pairing deliberately.
const uint8_t* linkPeer();
bool linkPaired();
void linkForget();

// Current Wi-Fi channel. Both boards have to be on the same one for ESP-NOW to reach, so the page
// shows it: a controller hosting its own access point and a probe on a router will not hear each
// other, and that is otherwise invisible.
int linkChannel();

// Send. Returns false when there is no peer yet or the radio refused the frame.
bool linkSendTelem(const mg::LinkTelem& f);
bool linkSendState(const mg::LinkState& f);
bool linkSendBio(const mg::LinkBio& f);

// Latest received frame, with the watch that says whether it can still be believed. Copies under a
// lock, so the caller never reads a half-written frame.
bool linkTakeTelem(mg::LinkTelem& out);     // controller side; true if one arrived since last call
bool linkTakeBio(mg::LinkBio& out);         // controller side; the once-a-second bio summary
bool linkTakeState(mg::LinkState& out);     // probe side
void linkWatchStep(uint32_t nowMs, uint32_t timeoutMs);
const mg::LinkWatch& linkWatch();
uint32_t linkTxOk();
uint32_t linkTxFail();
