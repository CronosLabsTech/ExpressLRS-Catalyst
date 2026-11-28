#pragma once
#if defined(TARGET_RX)

#include "device.h"
#include "common.h"

#if defined(PLATFORM_ESP32)
#include "DShotRMT.h"
#endif

extern device_t ServoOut_device;

// Notify this unit that new channel data has arrived
void servoNewChannelsAvailable();
// Copy the current output values to the config's failsafe values
void servoCurrentToFailsafeConfig();

#if defined(PLATFORM_ESP32_C3)
// Catalyst diagnostics: the last microseconds written to an output, and whether
// the drive mix produced channels 0/1 on the most recent pass.
uint16_t catalystDiagOutputUs(uint8_t ch);
// True while invert-drive is engaged (its assigned channel is past threshold).
bool catalystDiagInvertActive();
#endif

#endif
