// edge.h - the probe's stand-in for the controller's pulse timer.
//
// On the controller, coilEdge() reports what the drive ISR is doing: it owns the pulse, so it
// knows exactly when each one began. The probe owns nothing - it is looking at a field someone
// else is producing - so the edge has to be recovered from the measurement itself.
//
// That is not a downside. A timer reports the pulse that was *commanded*; the field reports the
// pulse that actually happened, including whatever the driver, the MOSFET and the coil did to it.
// For folding and triggering, the measured edge is the right reference.
//
// Detection is a Schmitt trigger on the field envelope: arm above a rising threshold, re-arm below
// a lower one, so noise around a single level cannot produce a burst of edges. Period and on-time
// are tracked across cycles and lightly smoothed; the pulse train counts as "running" only while
// edges keep arriving at roughly the rate the last few implied.
#pragma once
#include <stdint.h>

struct CoilEdge {
  int64_t riseUs;        // when the latest pulse started
  uint32_t onUs, perUs;  // measured on-time and period
  int64_t sinceUs;       // how long ago that rise was
  uint32_t cycles;       // rises seen since boot
};

// Feed every processed field sample. `b` is the field in the same units the stats use; `tUs` is
// that sample's timestamp. Thresholds are set from the running peak, so it follows the signal
// instead of needing a fixed level.
void edgeFeed(float b, int64_t tUs);

// Nothing has been detected for a few expected periods: the field has stopped pulsing.
void edgeIdle(int64_t nowUs);

bool coilEdge(CoilEdge* e);
bool coilRunning();
void edgeReset();
