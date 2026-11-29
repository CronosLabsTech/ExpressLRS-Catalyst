/**
 * AM32 serial passthrough for the Catalyst board.
 *
 * Lets an AM32 configurator attached to a PWM output pad talk to the ESC behind
 * it, with the ESP32 relaying between them. Logical port of
 * Software/ATtiny1616/src/serial_passthrough.c, using hardware UARTs rather than
 * bit-banging.
 *
 * This is checked ONCE at boot, before ELRS claims the PWM pins, because the
 * host pads are the same pins ELRS drives as servo outputs in normal operation -
 * there is no way to share them, so the decision has to be made up front.
 *
 * Pin roles come from the hardware JSON's pwm_outputs array so they stay in sync
 * with the target definition:
 *   [0] LEFT ESC signal   [2] CH3 host pad -> relays to LEFT
 *   [1] RIGHT ESC signal  [3] CH4 host pad -> relays to RIGHT
 *
 * TWO ESP32 QUIRKS THIS DEPENDS ON, both of which fail silently:
 *
 * 1. Serial.begin(baud, cfg, pin, pin) does NOT give a working single-wire pad.
 *    The core attaches RX then TX via separate uart_set_pin() calls and the
 *    second leaves the pad with no input route, so you transmit but never
 *    receive - not even your own echo. We route both signals by hand instead.
 *
 * 2. Never gpio_set_direction() to a mode lacking OUTPUT. gpio_ll_output_disable()
 *    rewrites GPIO_FUNC0_OUT_SEL_CFG_REG to SIG_GPIO_OUT_IDX, permanently
 *    unrouting UART TX rather than merely releasing the driver. The pad stays in
 *    INPUT_OUTPUT_OD for its whole life; open-drain plus a pullup is inherently
 *    bidirectional and needs no direction switching.
 */

#if defined(PLATFORM_ESP32_C3)

#include <Arduino.h>
#include <driver/gpio.h>
#include <esp_rom_gpio.h>
#include <soc/uart_periph.h>
#include <soc/io_mux_reg.h>
#include <soc/gpio_struct.h>

#include "targets.h"
#include "logging.h"
#include "config.h"
#include "esp32rgb.h"

// GPIO9 drives the shared AM32 /RST net. Not in the hardware JSON: it is the
// boot strap, already pulled high by the board, which is the correct inactive
// state for an active-low reset. Isolation diodes (anode at each ESC NRST,
// cathode on the shared node) stop an ESC asserting its own reset from dragging
// this net - without them a self-resetting ESC pulls our strap low and traps the
// ESP32 in ROM download mode at its next reset.
#define PIN_AM32_RST 9

static constexpr uint32_t PASSTHRU_BAUD = 19200;
static constexpr uint32_t BIT_TIME_US   = 1000000UL / PASSTHRU_BAUD;
// AM32 spaces its reply bytes in software, far wider than the 5 bit times the
// ATtiny used; too small a gap truncates the reply after its first byte.
static constexpr uint32_t PACKET_GAP_US = 30 * BIT_TIME_US;

static constexpr uint32_t TIMEOUT_HOST_US = 1000000;
static constexpr uint32_t TIMEOUT_ESC_US  = 200000;
static constexpr size_t   RX_BUFFER_SIZE  = 258;  // matches AM32 bootloader

// A bare pad reads low through its 100k pulldown; an attached configurator idles
// its UART high. Only a fraction of samples need be high, since the configurator
// may be mid-transmission when we look.
static constexpr uint16_t DETECT_SAMPLES         = 1000;
static constexpr uint16_t DETECT_HIGH_THRESHOLD  = 200;
static constexpr uint32_t DETECT_SAMPLE_DELAY_US = 10;

static constexpr uint32_t HOST_ABSENT_MS = 3000;

static uint8_t rxBuffer[RX_BUFFER_SIZE];

#if defined(DEBUG_LOG)
/**
 * Dump the routing state of one pad. Only meaningful before UART0 is rebound,
 * so this is for setup-time use only.
 *
 * mcu_sel is the IO_MUX function: 1 (PIN_FUNC_GPIO) means the GPIO matrix owns
 * the pad's output. Anything else means the pad is in a peripheral function and
 * silently ignores whatever the matrix routes to it - which is the trap, because
 * esp_rom_gpio_connect_out_signal() reports no error either way. On the C3 the
 * two ESC pads are both named after peripherals (GPIO20 is the U0RXD pad,
 * GPIO4 is MTMS) and func 0 on each is that peripheral, not GPIO.
 *
 * out_sel should read as the U0TXD signal index for a pad carrying our TX;
 * SIG_GPIO_OUT_IDX (128) means plain GPIO output, i.e. nothing routed.
 */
static void logPadState(const char *tag, int pin)
{
    const uint32_t mux = REG_READ(IO_MUX_GPIO0_REG + (pin * 4));
    char buf[112];
    snprintf(buf, sizeof(buf),
             "AM32 pad %s: gpio%d mcu_sel=%u out_sel=%u oe=%u od=%u (u0txd=%u)",
             tag, pin,
             (unsigned)((mux >> MCU_SEL_S) & MCU_SEL_V),
             (unsigned)GPIO.func_out_sel_cfg[pin].func_sel,
             (unsigned)((GPIO.enable.data >> pin) & 1u),
             (unsigned)GPIO.pin[pin].pad_driver,
             (unsigned)UART_PERIPH_SIGNAL(0, SOC_UART_TX_PIN_IDX));
    DBGLN("%s", buf);
}
#endif

struct Side {
    HardwareSerial *port;
    int pin;
};

static void am32HoldReset() {
    pinMode(PIN_AM32_RST, OUTPUT);
    digitalWrite(PIN_AM32_RST, LOW);
}

/**
 * Release the ESCs. Whatever the signal line is doing at this instant decides
 * their fate - AM32's checkForSignal() samples it within ~17ms of coming out of
 * reset. Held high (our idle state) means bootloader; low or toggling means it
 * jumps to the application. Setting the line first makes that deterministic
 * instead of a power-up race.
 */
static void am32ReleaseReset() {
    pinMode(PIN_AM32_RST, INPUT);  // board pullup brings it high
    delay(60);                     // ESC boot + its checkForSignal window
}

static bool configuratorPresent(int pin) {
    pinMode(pin, INPUT);  // no pullup - let the board's pulldown win
    uint16_t high = 0;
    for (uint16_t i = 0; i < DETECT_SAMPLES; i++) {
        if (digitalRead(pin) == HIGH) {
            high++;
        }
        delayMicroseconds(DETECT_SAMPLE_DELAY_US);
    }
    return high >= DETECT_HIGH_THRESHOLD;
}

static void bindSingleWire(HardwareSerial &port, int pin, int uartNum) {
    port.setRxBufferSize(RX_BUFFER_SIZE);
    port.begin(PASSTHRU_BAUD, SERIAL_8N1, pin, pin);

    // port.begin() took the pad to PIN_FUNC_GPIO on its way through
    // uart_set_pin(), which is what lets the matrix routing below reach it.
    gpio_set_direction((gpio_num_t)pin, GPIO_MODE_INPUT_OUTPUT_OD);
    gpio_set_pull_mode((gpio_num_t)pin, GPIO_PULLUP_ONLY);

    // Quirk 1: route both directions onto the pad ourselves.
    esp_rom_gpio_connect_out_signal(pin, UART_PERIPH_SIGNAL(uartNum, SOC_UART_TX_PIN_IDX), false, false);
    esp_rom_gpio_connect_in_signal(pin, UART_PERIPH_SIGNAL(uartNum, SOC_UART_RX_PIN_IDX), false);
}

#if defined(AM32_PASSTHRU_TRACE)
static uint8_t traceLastDrained  = 0;
static uint8_t traceLastExpected = 0;
#endif

/** Read a packet, framed by an inter-byte gap. Returns 0 on timeout. */
static size_t readPacket(HardwareSerial &port, uint8_t *buf, uint32_t firstTimeoutUs) {
    uint32_t start = micros();
    while (!port.available()) {
        if (micros() - start > firstTimeoutUs) {
            return 0;
        }
    }

    size_t len = 0;
    uint32_t lastByte = micros();
    while (len < RX_BUFFER_SIZE) {
        if (port.available()) {
            buf[len++] = (uint8_t)port.read();
            lastByte = micros();
        } else if (micros() - lastByte > PACKET_GAP_US) {
            break;
        }
    }
    return len;
}

/** Write a packet and swallow the echo it creates on our own RX. */
static void writePacket(HardwareSerial &port, const uint8_t *buf, size_t len) {
    // Clear stale bytes first, or the echo drain counts leftovers and every
    // subsequent frame reads offset by however many were pending.
    while (port.available()) {
        port.read();
    }

    port.write(buf, len);
    port.flush();

    // Drain the echo by MATCHING it, and wait for it rather than timing out.
    //
    // Gap-based framing cannot separate the echo from the reply here: at 19200
    // back-to-back bytes are one byte time (~520us) apart, while AM32 answers
    // ~319us after the request ends (Isaac measured both on the ATtiny
    // transport). The reply therefore begins sooner than a normal inter-byte
    // gap, so readPacket() will always fuse echo and reply into one packet.
    // The ATtiny does not hit this because it bit-forwards between two pins and
    // never hears itself; our pads are single-wire with TX and RX on the same
    // pin, so the echo is ours to remove and only this drain can do it.
    //
    // peek() before consuming, so a byte that is not our echo is left for the
    // reply. That makes a generous budget safe: if the echo is late we wait for
    // it, and if it never comes the first reply byte stops us immediately.
    size_t discarded = 0;
    uint32_t budget = (uint32_t)(len + 20) * 10 * BIT_TIME_US;
    uint32_t start = micros();
    while (discarded < len && micros() - start < budget) {
        if (port.available()) {
            if ((uint8_t)port.peek() != buf[discarded]) {
                break;  // reply has started - leave it
            }
            port.read();
            discarded++;
        }
    }
#if defined(AM32_PASSTHRU_TRACE)
    traceLastDrained = (uint8_t)discarded;
    traceLastExpected = (uint8_t)len;
#endif
}

#if defined(AM32_PASSTHRU_TRACE)
/*
 * Diagnostic capture. There is no free logging channel during passthrough:
 * UART0 is the ESC link, UART1 is the host link, and USB cannot be attached
 * because the host pads ARE the USB D+/D- pins. So record into RAM and dump
 * afterwards, by rebinding UART0's TX back to the debug pad once the
 * configurator has gone quiet. The dump ends the session - it is a one-shot.
 */
#define TRACE_MAX   40
#define TRACE_HEAD  12

struct TraceEntry {
    uint8_t fromHost;
    uint8_t len;
    uint8_t drained;   // echo bytes removed by the preceding writePacket()
    uint8_t expected;  // echo bytes that should have been removed
    uint8_t head[TRACE_HEAD];
};
static TraceEntry traceBuf[TRACE_MAX];
static uint8_t traceCount  = 0;
static bool    traceDumped = false;

static void traceRecord(bool fromHost, const uint8_t *buf, size_t len) {
    if (traceCount >= TRACE_MAX) return;
    TraceEntry &e = traceBuf[traceCount++];
    e.fromHost = fromHost ? 1 : 0;
    e.len = (uint8_t)(len > 255 ? 255 : len);
    e.drained  = traceLastDrained;
    e.expected = traceLastExpected;
    for (size_t i = 0; i < TRACE_HEAD; i++) {
        e.head[i] = (i < len) ? buf[i] : 0;
    }
}

static void traceDump() {
    Serial.flush();
    Serial.begin(460800, SERIAL_8N1, -1, CATALYST_LOG_UART_TX);
    delay(50);
    Serial.printf("\r\n=== AM32 passthrough trace: %u packets ===\r\n", traceCount);
    for (uint8_t i = 0; i < traceCount; i++) {
        TraceEntry &e = traceBuf[i];
        Serial.printf("%2u %s len=%3u drain=%u/%u :", i,
                      e.fromHost ? "HOST->ESC" : "ESC->HOST", e.len, e.drained, e.expected);
        uint8_t n = e.len < TRACE_HEAD ? e.len : TRACE_HEAD;
        for (uint8_t j = 0; j < n; j++) Serial.printf(" %02X", e.head[j]);
        Serial.print("\r\n");
    }
    Serial.print("=== end trace ===\r\n");
    Serial.flush();
}
#endif  // AM32_PASSTHRU_TRACE

// Status LED for the passthrough session.
//
// relay() below never returns to the main loop, so the device framework - and
// with it devRGB - never runs for the whole session. The LED therefore sits dark
// the entire time the ESCs are held in their bootloader, with nothing on the
// board indicating which mode it is in. Blink it red at 1Hz instead.
//
// Driven directly rather than through devRGB because passthrough is entered from
// setup() before devicesInit() has run, so the shared driver does not exist yet.
// Nothing else claims the RMT channel afterwards: this path never returns.
static ESP32LedDriverGRB *passthruLed = nullptr;

static void passthruLedBegin()
{
    if (GPIO_PIN_LED_WS2812 == UNDEF_PIN) {
        return;
    }
    passthruLed = new ESP32LedDriverGRB(1, GPIO_PIN_LED_WS2812);
    passthruLed->Begin();
    passthruLed->ClearTo(RgbColor(0), 0, 0);
    passthruLed->Show();
}

// 500ms on, 500ms off. Cheap enough to call on every pass of the relay loop;
// a WS2812 refresh for one pixel is a few tens of microseconds and touches only
// GPIO8, which is unrelated to the rematrixed UARTs.
static void passthruLedTick()
{
    static constexpr uint32_t BLINK_HALF_PERIOD_MS = 500;
    static constexpr uint8_t  BLINK_RED = 64;  // dim enough to live with up close

    if (passthruLed == nullptr) {
        return;
    }

    static uint32_t lastToggleMs = 0;
    static bool lit = false;

    const uint32_t now = millis();
    if (now - lastToggleMs < BLINK_HALF_PERIOD_MS) {
        return;
    }
    lastToggleMs = now;
    lit = !lit;
    passthruLed->SetPixelColor(0, lit ? RgbColor(BLINK_RED, 0, 0) : RgbColor(0, 0, 0));
    passthruLed->Show();
}

/**
 * Relay until the configurator goes away. Packet-at-a-time with a direction
 * swap - both sides are single-wire, so only one may drive at once. A plain
 * packet relay is sufficient: the ATtiny needed CMD_SET_BUFFER and
 * CMD_READ_FLASH_SIL handled specially because bit-banging made store-and-forward
 * slow enough to blow the host's timeout, but hardware UARTs turn around fast
 * enough that the configurator never notices.
 */
static void relay(const Side &host, const Side &esc) {
    const Side *in  = &host;
    const Side *out = &esc;
    // Last command forwarded to the ESC, so its echo can be recognised and
    // stripped off the head of the reply. Commands are short; 16 is ample.
    uint8_t lastSentToEsc[16];
    size_t  lastSentToEscLen = 0;
    uint32_t firstTimeout = TIMEOUT_HOST_US;
    uint32_t lastActivity = millis();

    while (true) {
        passthruLedTick();

        size_t len = readPacket(*in->port, rxBuffer, firstTimeout);

        if (len > 0) {
#if defined(AM32_PASSTHRU_TRACE)
            traceRecord(in == &host, rxBuffer, len);
#endif
            // Strip a command echo riding at the head of an ESC reply.
            //
            // Measured: the 6-byte "FF 00 .." address commands drain cleanly,
            // but the 4-byte "03 .." read commands always come back with those
            // four bytes in front of the payload, and the echo drain reports
            // 0/4 even when given a 12.5ms budget. Whether those bytes are our
            // own late echo or the ESC echoing the read command, the
            // configurator does not want them: it counts them as payload, so
            // every value it shows is four bytes late. That is what makes a
            // correct EEPROM read back as garbage.
            //
            // Gap framing cannot remove them - AM32 answers ~319us after the
            // request, sooner than the ~520us between back-to-back bytes at
            // 19200 - so the prefix is dropped explicitly here.
            if (in == &esc && lastSentToEscLen > 0 && len > lastSentToEscLen &&
                memcmp(rxBuffer, lastSentToEsc, lastSentToEscLen) == 0) {
                size_t strip = lastSentToEscLen;
                len -= strip;
                memmove(rxBuffer, rxBuffer + strip, len);
            }
            if (out == &esc) {
                lastSentToEscLen = (len <= sizeof(lastSentToEsc)) ? len : 0;
                if (lastSentToEscLen) memcpy(lastSentToEsc, rxBuffer, lastSentToEscLen);
            }

            writePacket(*out->port, rxBuffer, len);
            lastActivity = millis();

            const Side *tmp = in;
            in  = out;
            out = tmp;
            firstTimeout = (in == &host) ? TIMEOUT_HOST_US : TIMEOUT_ESC_US;
        } else {
            // Fall back to listening on the host side; resynchronises us if we
            // guessed the direction wrong. We never give up and return: there is
            // no way back to ELRS (the pins are committed), and re-running the
            // pad detection would call pinMode(), whose output-disable path
            // unroutes UART TX for good - which silently killed the link a few
            // seconds after entry.
#if defined(AM32_PASSTHRU_TRACE)
            // Configurator has gone quiet - dump what we captured. One-shot:
            // this rebinds UART0 away from the ESC, so the link ends here.
            if (traceCount > 0 && !traceDumped && millis() - lastActivity > 4000) {
                traceDumped = true;
                traceDump();
            }
#endif
            in  = &host;
            out = &esc;
            firstTimeout = TIMEOUT_HOST_US;
            (void)lastActivity;
        }
    }
}

/**
 * Called once at boot, after options_init() has loaded the pin map but before
 * anything claims the PWM pins. Returns false to continue normal ELRS startup.
 * If a configurator is found this does not return - passthrough owns the board
 * until power is removed, because the pins cannot be handed back to ELRS.
 */
bool am32Passthrough_checkAndRun()
{
    if (GPIO_PIN_PWM_OUTPUTS_COUNT < 4) {
        return false;  // not a Catalyst-shaped target
    }

    // Checked before the pads are sampled, so a blocked board never drives them.
    if (config.GetCatalystAm32Blocked()) {
        DBGLN("AM32 passthrough: disabled in config, skipping detection");
        return false;
    }

    // CH3's pad is also USB D+, which a connected host holds high - that reads
    // identically to a configurator idling its UART. So if a USB host is present,
    // never enter passthrough; it is either a developer or a production fixture,
    // and both want normal startup. (USB still goes away later when ELRS claims
    // these pins for PWM - this guard is about not misreading it, not saving it.)
    if (HWCDC::isPlugged()) {
        DBGLN("AM32 passthrough: USB host present, skipping detection");
        return false;
    }

    const int escLeft  = GPIO_PIN_PWM_OUTPUTS[0];
    const int escRight = GPIO_PIN_PWM_OUTPUTS[1];
    const int hostCh3  = GPIO_PIN_PWM_OUTPUTS[2];
    const int hostCh4  = GPIO_PIN_PWM_OUTPUTS[3];

    int hostPin;
    int escPin;

    if (configuratorPresent(hostCh3)) {
        hostPin = hostCh3;
        escPin  = escLeft;
        DBGLN("AM32 passthrough: configurator on CH3 -> LEFT ESC");
    } else if (configuratorPresent(hostCh4)) {
        hostPin = hostCh4;
        escPin  = escRight;
        DBGLN("AM32 passthrough: configurator on CH4 -> RIGHT ESC");
    } else {
        return false;  // normal ELRS startup
    }

    // setupConfigAndPocCheck() incremented the power-on counter on the way in and
    // scheduled the 2s clear as a deferred callback. relay() never returns to the
    // main loop, so that callback never runs - three passthrough sessions would
    // leave the counter at 3 and drop the next ordinary boot into binding mode.
    // Clear it here instead: entering passthrough is a deliberate boot, not a
    // half-finished one.
    if (config.GetPowerOnCounter() != 0) {
        config.SetPowerOnCounter(0);
        config.Commit();
    }

    // Park the ESCs before touching anything, so they cannot be running their
    // application while we set up to talk to their bootloader.
    am32HoldReset();

    // From here the board is committed to a passthrough session, so start the
    // 1Hz red blink that says so.
    passthruLedBegin();

    // Work out the duplicate mirror NOW. Everything that logs has to happen
    // before bindSingleWire(Serial, ...) below rematrixes UART0's TX onto the ESC
    // signal line; after that a DBGLN is transmitted into the ESC rather than out
    // the debug pad, which is exactly the desync the flush comment warns about.
    // Nothing may log between that rebind and relay().
    const bool am32Duplicate = config.GetCatalystAm32Duplicate();
    const int mirrorPin = (escPin == escLeft) ? escRight : escLeft;
    if (am32Duplicate)
    {
        DBGLN("AM32 passthrough: duplicate mode, mirroring writes to the other ESC");
    }
    else
    {
        DBGLN("AM32 passthrough: separate mode, only the selected ESC");
    }

    bindSingleWire(Serial1, hostPin, 1);

    // Duplicate mode: fan UART0's TX out onto the other ESC's signal pad too, so
    // one configurator session sets up both channels.
    //
    // The GPIO matrix allows a single peripheral output on several pads, and
    // bindSingleWire() already leaves the pads open-drain with pull-ups, so two
    // drivers on the bus cannot fight. Both ESCs are sitting in their bootloader
    // already - they share the reset line, so am32HoldReset()/Release() above
    // moved them together - which means they receive byte-identical commands from
    // the same starting state and should land on identical EEPROMs. The two
    // channels are meant to run the same EEPROM anyway: the images are per
    // customer, not per board.
    //
    // The mirrored ESC is written BLIND. A peripheral input can be sourced from
    // exactly one pad, so only the selected ESC's replies reach UART0's RX and
    // nothing here checks the other one. Same part, same firmware, same state, so
    // it should track - but if it matters, move the configurator to the other
    // channel afterwards and read its settings back.
    //
    // Set up BEFORE the UART0 rebind below, not after, for two reasons: it is the
    // last point at which anything here can log, and uart_set_pin() on the
    // selected pad does not touch this one's registers, so the routing survives.
    // (The mirror pad does pick up the tail of this log, but both ESCs are still
    // held in reset, so nothing is listening yet.)
    //
    // The mirror pad is the one pad in this file that never passes through
    // port.begin(), so nothing has taken its IO_MUX function to PIN_FUNC_GPIO -
    // it is still at whatever reset and the ROM left it, and on the C3 func 0 of
    // both candidates is a peripheral (U0RXD on GPIO20, MTMS on GPIO4) rather
    // than GPIO. A pad in a peripheral function ignores matrix output and
    // esp_rom_gpio_connect_out_signal() returns nothing to say so, so claim the
    // pad for GPIO first. Driving the level high before enabling the output keeps
    // the open-drain pad from briefly pulling the ESC's signal line low.
    if (am32Duplicate)
    {
#if defined(DEBUG_LOG)
        logPadState("mirror before", mirrorPin);
#endif
        esp_rom_gpio_pad_select_gpio(mirrorPin);
        gpio_set_level((gpio_num_t)mirrorPin, 1);
        gpio_set_direction((gpio_num_t)mirrorPin, GPIO_MODE_INPUT_OUTPUT_OD);
        gpio_set_pull_mode((gpio_num_t)mirrorPin, GPIO_PULLUP_ONLY);
        esp_rom_gpio_connect_out_signal(mirrorPin,
                                        UART_PERIPH_SIGNAL(0, SOC_UART_TX_PIN_IDX),
                                        false, false);
#if defined(DEBUG_LOG)
        logPadState("mirror after", mirrorPin);
#endif
    }

    // Flush before rebinding. DBGLN above writes to BackpackOrLogStrm, which on
    // this board IS Serial (UART0 on the GPIO21 debug pad). bindSingleWire() then
    // rematrixes UART0's TX onto the ESC signal line - so anything still sitting
    // in the TX FIFO is transmitted straight into the ESC, right as it is being
    // released into its bootloader. That desyncs the ESC's packet parser and every
    // later exchange reads offset by a constant, which looks exactly like
    // corrupted EEPROM in the configurator.
    Serial.flush();
    Serial1.flush();

    bindSingleWire(Serial, escPin, 0);

    // Anything the rebind shook loose is not protocol - drop it.
    while (Serial.available())  { Serial.read(); }
    while (Serial1.available()) { Serial1.read(); }

    // Both pads now idle high. Releasing reset with the ESC line high is what
    // lands it in the bootloader rather than the application.
    am32ReleaseReset();

    Side host = {&Serial1, hostPin};
    Side esc  = {&Serial, escPin};
    relay(host, esc);  // never returns

    return true;  // unreachable, keeps the compiler happy
}

#endif  // PLATFORM_ESP32_C3
