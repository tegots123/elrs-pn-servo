#include "targets.h"

#if defined(TARGET_RX) && defined(PLATFORM_ESP8266)

#include "PnServoWire.h"
#include "EdgeUart.h"
#include "PnServoProtocol.h"
#include <Arduino.h>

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

static inline uint32_t IRAM_ATTR cycles() { return ESP.getCycleCount(); }
// Output latch stays low; only the output enable is switched
static inline void IRAM_ATTR odLow() { GPES = pinMask; }
static inline void IRAM_ATTR odRelease() { GPEC = pinMask; }

// Runs from IRAM and calls nothing in flash (flash may be busy saving config)
static void IRAM_ATTR edgeIsr()
{
    uint32_t now;
    __asm__ __volatile__("rsr %0, ccount" : "=a"(now));
    const size_t n = edgeCount;
    if (n < MAX_EDGES)
    {
        edges[n] = (now & ~1u) | ((GPI & pinMask) ? 1u : 0u);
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
    GPOC = pinMask;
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
    if (pin < 0 || pin > 15)
        return false;
    end();
    wirePin = pin;
    pinMask = 1UL << pin;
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
    GPOC = pinMask;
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
    GPOC = pinMask;
    odRelease();
    delayMicroseconds(PnServo::PREAMBLE_US);

    const uint32_t bit = cyclesPerBit;
    for (size_t i = 0; i < len; i++)
    {
        uint8_t v = data[i];
        const uint32_t saved = xt_rsil(15);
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
        xt_wsr_ps(saved);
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
