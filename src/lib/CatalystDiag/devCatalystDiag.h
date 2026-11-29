#pragma once

#if defined(TARGET_RX) && defined(PLATFORM_ESP32_C3)

#include "device.h"

// Periodic Catalyst state/PWM log, modelled on the ATtiny MK1 diagnostics in
// Software/ATtiny1616/src/diagnostics.c: one "MK1.<module> ms=<t> k=v ..." line
// per module, so a capture from either board reads the same way.
//
// Compiled in whenever DEBUG_LOG is set, which the shipping CatalystFF target
// already does, so a customer can capture this without a special build. The
// output is a handful of short lines every 500ms.
extern device_t CatalystDiag_device;

// Startup banner. Emitted from setup() rather than from this device's start(),
// because start() runs at the end of devicesInit() and the AM32 passthrough
// session never gets that far - relay() owns the board from inside setup() and
// does not return. Called before the passthrough check so the banner heads
// every boot, passthrough or not.
void CatalystDiag_banner();

#endif
