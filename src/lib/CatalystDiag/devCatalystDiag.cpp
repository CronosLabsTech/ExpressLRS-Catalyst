#include "devCatalystDiag.h"

#if defined(TARGET_RX) && defined(PLATFORM_ESP32_C3)

#include "common.h"
#include "config.h"
#include "logging.h"
#include "options.h"
#include "OTA.h"
#include "devAnalogVbat.h"
#include "devServoOutput.h"

#include <stdio.h>
#include <string.h>

#include <esp_mac.h>

// The ATtiny MK1 build prints every 300ms. 500ms here: the same picture of a
// failsafe or a brownout, at a bit under half the UART traffic.
static constexpr int CATALYST_DIAG_INTERVAL_MS = 500;

static const char *connectionStateStr()
{
    switch (connectionState)
    {
    case connected:         return "connected";
    case tentative:         return "tentative";
    case disconnected:      return "disconnected";
    case wifiUpdate:        return "wifi";
    case serialUpdate:      return "serial";
    case radioFailed:       return "radioFailed";
    case hardwareUndefined: return "hwUndefined";
    default:                return "other";
    }
}

// Board serial, taken from the factory base MAC. Espressif allocates it out of
// their own OUI, so per-chip uniqueness is actually specified. All six bytes
// are printed: the leading three are the OUI and identical on every Espressif
// part, so shortening a MAC from the front would manufacture collisions rather
// than produce a serial.
//
// The C3 also carries a 128-bit OPTIONAL_UNIQUE_ID in eFuse BLOCK2, which is
// deliberately unused: Espressif publishes no specification for it - not its
// uniqueness, not its structure - and there is an open ESP-IDF issue asking
// why the field exists at all (espressif/esp-idf#8819). If it is ever adopted,
// fold all 128 bits through CRC32 or similar rather than slicing off the
// leading bytes, so any lot or wafer prefix cannot collapse the range.
#define CATALYST_SERIAL_BYTES 6

static const char *am32ModeStr()
{
    switch (config.GetCatalystAm32Mode())
    {
    case 0:  return "disabled";
    case 1:  return "duplicate";
    default: return "separate";
    }
}

void CatalystDiag_banner()
{
    uint8_t serial[CATALYST_SERIAL_BYTES] = {0};
    const char *source;

    if (esp_efuse_mac_get_default(serial) == ESP_OK)
    {
        source = "base-mac";
    }
    else
    {
        source = "unavailable";
    }

    DBGLN("");
    DBGLN("====================================");
    DBGLN("||      * CATALYST MK1 ELRS *     ||");
    DBGLN("||        Robot Combat ESC        ||");
    DBGLN("====================================");
    DBGLN("Product: %s", product_name);
    DBGLN("Device:  %s", device_name);
    // Commit only. options.cpp derives `version` from get_git_version(), which
    // is the branch name unless HEAD sits exactly on a tag - so until releases
    // are tagged it would print "catalyst-passthrough-echo-strip". Once tags
    // exist, `version` becomes the tag and is worth printing again.
    DBGLN("ELRS:    %s", commit);
    // Format with real snprintf, NOT in the DBGLN format string. debugPrintf()
    // in lib/LOGGING is a hand-rolled parser that understands only %s %d %u %x
    // %f - no width, no zero-pad, no uppercase %X. An unknown specifier emits
    // nothing AND consumes no argument, so a stray "%02X" silently shifts every
    // later argument along and the next %s dereferences an integer. That is a
    // boot-looping panic, not a cosmetic bug.
    char serialStr[20];
    snprintf(serialStr, sizeof(serialStr), "%02X%02X-%02X%02X-%02X%02X",
             serial[0], serial[1], serial[2], serial[3], serial[4], serial[5]);
    DBGLN("Serial:  %s (%s)", serialStr, source);
    DBGLN("Diag:    every %ums", (unsigned)CATALYST_DIAG_INTERVAL_MS);
    DBGLN("System Starting...");
    DBGLN("");
}

static int start()
{
    // The banner is NOT printed here. start() runs at the end of
    // devicesInit(), which an AM32 passthrough boot never reaches - it is
    // entered from setup() and relay() never returns - so the one boot that
    // most wants identifying output would be the one without it. setup() calls
    // CatalystDiag_banner() directly instead, ahead of the passthrough check.
    return CATALYST_DIAG_INTERVAL_MS;
}

static int timeout()
{
    const unsigned ms = (unsigned)millis();

    // One timestamp per frame rather than per line: the module lines are all
    // sampled in the same pass, so repeating ms on each was five copies of the
    // same number. This line also marks the frame boundary for anything parsing
    // the log.
    DBGLN("MK1 ms=%u", ms);

    // Air rate as real Hz, derived from the packet interval rather than from a
    // lookup table that would have to track expresslrs_RFrates_e by hand. The
    // raw enum is kept in brackets so an unrecognised rate is still identifiable.
    char rateStr[20];
    const int32_t interval = (ExpressLRS_currAirRate_Modparams != nullptr)
                                 ? ExpressLRS_currAirRate_Modparams->interval
                                 : 0;
    if (interval > 0)
    {
        const unsigned hz = (unsigned)((1000000 + interval / 2) / interval);
        snprintf(rateStr, sizeof(rateStr), "%uHz(%u)", hz, (unsigned)linkStats.rf_Mode);
    }
    else
    {
        snprintf(rateStr, sizeof(rateStr), "?(%u)", (unsigned)linkStats.rf_Mode);
    }

    // CRSF carries uplink RSSI as a positive magnitude in dBm.
    DBGLN("MK1.link state=%s rssi=-%u lq=%u snr=%d rate=%s",
          connectionStateStr(),
          (unsigned)linkStats.uplink_RSSI_1,
          (unsigned)linkStats.uplink_Link_quality,
          (int)linkStats.uplink_SNR,
          rateStr);

    // mode   - the configured Drive mode, matching the handset wording
    // inv_ch - channel assigned to invert-drive, or "disabled"
    // inv    - whether invert is engaged right now (that channel past 1600us)
    char invChStr[12];
    const uint8_t invCh = config.GetCatalystInvertCh();
    if (invCh == 0)
    {
        snprintf(invChStr, sizeof(invChStr), "disabled");
    }
    else
    {
        snprintf(invChStr, sizeof(invChStr), "ch%u", (unsigned)invCh);
    }

    DBGLN("MK1.drive mode=%s inv_ch=%s inv=%s am32_cfg=%s",
          config.GetCatalystMix() ? "mixed" : "tank",
          invChStr,
          catalystDiagInvertActive() ? "yes" : "no",
          am32ModeStr());

    // Outputs 0 and 1 are the drive ESCs; these are the values the mix and the
    // per-channel inverted flag actually produced.
    DBGLN("MK1.motors us_l=%u us_r=%u",
          (unsigned)catalystDiagOutputUs(0),
          (unsigned)catalystDiagOutputUs(1));

    char us[72];
    int n = 0;
    for (uint8_t ch = 0; ch < GPIO_PIN_PWM_OUTPUTS_COUNT; ++ch)
    {
        if (n < 0 || n >= (int)sizeof(us) - 8)
        {
            break;
        }
        n += snprintf(us + n, sizeof(us) - n, "%s%u",
                      ch ? "," : "", (unsigned)catalystDiagOutputUs(ch));
    }
    us[sizeof(us) - 1] = '\0';
    DBGLN("MK1.servo n=%u us=%s", (unsigned)GPIO_PIN_PWM_OUTPUTS_COUNT, us);

    DBGLN("MK1.vbat mv=%d", (int)Vbat_getMilliVolts());

    // Blank line between frames, matching the ATtiny's DIAG_FRAME_END_TOKEN.
    // Keeps frames visually separable in a long capture, and gives a parser an
    // unambiguous end-of-frame to pair with the "MK1 ms=" header.
    DBGCR;

    return CATALYST_DIAG_INTERVAL_MS;
}

device_t CatalystDiag_device = {
    .initialize = nullptr,
    .start = start,
    .event = nullptr,
    .timeout = timeout,
    .subscribe = EVENT_NONE
};

#endif
