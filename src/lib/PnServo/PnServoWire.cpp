#include "targets.h"

#if defined(TARGET_RX) && (defined(PLATFORM_ESP8266) || defined(PLATFORM_ESP32))

#include "PnServoWire.h"
#include "EdgeUart.h"
#include "PnServoProtocol.h"
#include <Arduino.h>

// ---- platform layer: cycle counter, open-drain pin, interrupts off ----
#if defined(PLATFORM_ESP8266)
#define WIRE_MAX_PIN 15
static inline uint32_t IRAM_ATTR ccount()
{
    uint32_t now;
    __asm__ __volatile__("rsr %0, ccount" : "=a"(now));
    return now;
}
#define PIN_ENABLE_SET(m) (GPES = (m))
#define PIN_ENABLE_CLR(m) (GPEC = (m))
#define PIN_LATCH_LOW(m) (GPOC = (m))
#define PIN_READ(m) (GPI & (m))
#define IRQ_SAVE_OFF() const uint32_t irqSaved = xt_rsil(15)
#define IRQ_RESTORE() xt_wsr_ps(irqSaved)
#else // ESP32 family (C3 / S3 / classic): pins below 32 only
#include "soc/gpio_reg.h"
#include "hal/cpu_hal.h"
#if CONFIG_IDF_TARGET_ESP32C3
#include "soc/usb_serial_jtag_reg.h"
#endif
#define WIRE_MAX_PIN 31
static inline uint32_t IRAM_ATTR ccount() { return cpu_hal_get_cycle_count(); }
#define PIN_ENABLE_SET(m) REG_WRITE(GPIO_ENABLE_W1TS_REG, (m))
#define PIN_ENABLE_CLR(m) REG_WRITE(GPIO_ENABLE_W1TC_REG, (m))
#define PIN_LATCH_LOW(m) REG_WRITE(GPIO_OUT_W1TC_REG, (m))
#define PIN_READ(m) (REG_READ(GPIO_IN_REG) & (m))
static portMUX_TYPE wireMux = portMUX_INITIALIZER_UNLOCKED;
#define IRQ_SAVE_OFF() portENTER_CRITICAL(&wireMux)
#define IRQ_RESTORE() portEXIT_CRITICAL(&wireMux)
#endif

// TX: bit-banged with interrupts off one byte at a time (~1 ms at 9600).
// The line is driven OPEN-DRAIN, like the PN programmer: a 0 pulls it low, a 1
// only releases it and the servo's own pull-up makes the high. The servo does
// not answer a programmer that drives the highs (found with the RP2040 bench).
// RX: the GPIO interrupt only stores edge timestamps; bytes are decoded later,
// so receiving never holds interrupts off.

namespace PnServoWire
{
static int8_t wirePin = -1;
static uint32_t pinMask;
static uint32_t cyclesPerBit;

static const size_t MAX_EDGES = 720;   // full 59-byte reply (+ request) is ~280 edges; worst case 10/byte
static EdgeUart::Edge edges[MAX_EDGES];
static volatile size_t edgeCount;
static volatile uint32_t lastEdge;
static bool listening;

static uint32_t lowSinceMs;
static bool lineLow;
static const uint32_t MIN_LOW_MS = 20;  // the PN programmer idles low ~40 ms between requests

static uint8_t rxBuf[96];
static size_t rxLen;
static bool decoded;

static inline uint32_t IRAM_ATTR cycles() { return ccount(); }
// Output latch stays low; only the output enable is switched
static inline void IRAM_ATTR odLow() { PIN_ENABLE_SET(pinMask); }
static inline void IRAM_ATTR odRelease() { PIN_ENABLE_CLR(pinMask); }

// Runs from IRAM and calls nothing in flash (flash may be busy saving config)
static void IRAM_ATTR edgeIsr()
{
    const uint32_t now = ccount();
    const size_t n = edgeCount;
    if (n < MAX_EDGES)
    {
        edges[n] = (now & ~1u) | (PIN_READ(pinMask) ? 1u : 0u);
        edgeCount = n + 1;
    }
    lastEdge = now;
}

static void stopListening()
{
    if (listening)
        detachInterrupt(digitalPinToInterrupt(wirePin));
    listening = false;
}

// Idle state between requests: driven low, like the PN programmer
static void driveLow()
{
    pinMode(wirePin, OUTPUT);
    PIN_LATCH_LOW(pinMask);
    if (!lineLow)
        lowSinceMs = millis();
    lineLow = true;
}

void idle()
{
    if (wirePin < 0)
        return;
    stopListening();
    driveLow();
}

bool begin(int8_t pin)
{
    if (pin < 0 || pin > WIRE_MAX_PIN)
        return false;
    end();
    wirePin = pin;
    pinMask = 1UL << pin;
#if defined(PLATFORM_ESP32) && CONFIG_IDF_TARGET_ESP32C3
    // GPIO18/19 are the USB pins: switch the USB PHY and its D+ pull-up off,
    // or the pull-up would hold the line high and hide the servo's reply
    if (pin == 18 || pin == 19)
    {
        CLEAR_PERI_REG_MASK(USB_SERIAL_JTAG_CONF0_REG, USB_SERIAL_JTAG_DP_PULLUP);
        CLEAR_PERI_REG_MASK(USB_SERIAL_JTAG_CONF0_REG, USB_SERIAL_JTAG_USB_PAD_ENABLE);
    }
#endif
    cyclesPerBit = ESP.getCpuFreqMHz() * 1000000UL / PnServo::BAUD;
    lineLow = false;
    driveLow();
    clear();
    return true;
}

void end()
{
    if (wirePin < 0)
        return;
    stopListening();
    pinMode(wirePin, OUTPUT);
    PIN_LATCH_LOW(pinMask);
    wirePin = -1;
}

void send(const uint8_t *data, size_t len)
{
    if (wirePin < 0)
        return;
    stopListening();
    clear();
    // The servo looks for low -> 5 ms high before a request
    driveLow();
    const uint32_t lowFor = millis() - lowSinceMs;
    if (lowFor < MIN_LOW_MS)
        delay(MIN_LOW_MS - lowFor);
    lineLow = false;
    // Preamble: release (no internal pull-up/down), the servo pulls the line high
    pinMode(wirePin, INPUT);
    PIN_LATCH_LOW(pinMask);
    odRelease();
    delayMicroseconds(PnServo::PREAMBLE_US);

    const uint32_t bit = cyclesPerBit;
    for (size_t i = 0; i < len; i++)
    {
        uint8_t v = data[i];
        IRQ_SAVE_OFF();
        uint32_t t = cycles();
        odLow(); // start bit
        t += bit;
        while ((int32_t)(cycles() - t) < 0) {}
        for (uint8_t b = 0; b < 8; b++)
        {
            if (v & 1)
                odRelease();
            else
                odLow();
            v >>= 1;
            t += bit;
            while ((int32_t)(cycles() - t) < 0) {}
        }
        odRelease(); // stop bit
        t += bit;
        while ((int32_t)(cycles() - t) < 0) {}
        IRQ_RESTORE();
        // Second stop bit (interrupts on): the PN programmer sends 11 bit times per byte
        t += bit;
        while ((int32_t)(cycles() - t) < 0) {}
    }

    // Stay released (no internal pull-up): the servo's pull-up holds the line
    // high and the servo drives its reply
    pinMode(wirePin, INPUT);
    edgeCount = 0;
    lastEdge = cycles();
    attachInterrupt(digitalPinToInterrupt(wirePin), edgeIsr, CHANGE);
    listening = true;
}

size_t available()
{
    if (decoded)
        return rxLen;
    if (!listening || edgeCount == 0)
        return 0;
    // Complete once the line has been quiet for ~3 byte times
    if (cycles() - lastEdge < cyclesPerBit * 30 && edgeCount < MAX_EDGES)
        return 0;
    stopListening();
    rxLen = EdgeUart::decode(edges, edgeCount, cyclesPerBit, rxBuf, sizeof(rxBuf));
    decoded = true;
    driveLow(); // reply done: back to idle
    return rxLen;
}

const uint8_t *packet() { return rxBuf; }

void clear()
{
    rxLen = 0;
    decoded = false;
    edgeCount = 0;
}

} // namespace PnServoWire

#endif
