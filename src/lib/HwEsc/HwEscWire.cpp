#include "targets.h"

#if defined(TARGET_RX) && defined(PLATFORM_ESP8266)

#include "HwEscWire.h"
#include <Arduino.h>

// The radio link needs its interrupts on time, so nothing here may hold
// interrupts off for long:
//  - GPIO3 (the UART0 RX pin, output 3 on the ER3C-i and EPW6): replies are
//    received by the UART hardware, no CPU time at all.
//  - other pins: a GPIO interrupt reads one byte (~90 us) and returns.
//  - TX is bit-banged with interrupts off for one byte at a time (~90 us at
//    115200), with interrupts on between bytes.

namespace HwEscWire
{
static int8_t wirePin = -1;
static uint32_t pinMask;
static uint32_t baudRate;
static volatile uint32_t cyclesPerBit;
static uint32_t isrLatencyCycles;
static bool uartRx;      // receive with UART0 (pin 3)
static bool listening;

static const size_t BUF_SIZE = 160;      // longest reply is 105 bytes (+ stray bytes)
static uint8_t rxBuf[BUF_SIZE];
static volatile size_t rxLen;
static volatile uint32_t lastByteCycle;

static inline uint32_t IRAM_ATTR cycles() { return ESP.getCycleCount(); }

static inline void IRAM_ATTR waitUntil(uint32_t target)
{
    while ((int32_t)(cycles() - target) < 0) {}
}

static inline bool IRAM_ATTR lineHigh() { return (GPI & pinMask) != 0; }

// Software RX (pins other than 3): one byte per interrupt, on its start bit.
static void IRAM_ATTR rxIsr()
{
    const uint32_t start = cycles() - isrLatencyCycles;
    const uint32_t bit = cyclesPerBit;
    waitUntil(start + bit / 2);
    if (!lineHigh())
    {
        uint8_t v = 0;
        for (uint8_t i = 0; i < 8; i++)
        {
            waitUntil(start + bit * (3 + 2 * i) / 2);
            if (lineHigh())
                v |= (1 << i);
        }
        waitUntil(start + bit * 19 / 2); // middle of the stop bit
        if (rxLen < BUF_SIZE)
            rxBuf[rxLen++] = v;
        lastByteCycle = cycles();
    }
    GPIEC = pinMask; // drop the edges of this byte
}

static void releaseLine()
{
    GPOS = pinMask;
    pinMode(wirePin, OUTPUT_OPEN_DRAIN);
    GPOS = pinMask;
}

static void uartRxMode()
{
    pinMode(wirePin, SPECIAL); // GPIO3 back to U0RXD
    while (Serial.available())
        Serial.read(); // drop anything picked up while we were sending
}

bool begin(int8_t pin, uint32_t baud)
{
    if (pin < 0 || pin > 15)
        return false; // GPIO16 has no open-drain/interrupt support
    end();
    wirePin = pin;
    pinMask = 1UL << pin;
    setBaud(baud);
    uartRx = (pin == 3);
    if (uartRx)
    {
        Serial.begin(baud, SERIAL_8N1, SERIAL_RX_ONLY);
        uartRxMode();
    }
    else
    {
        releaseLine();
    }
    clear();
    return true;
}

void end()
{
    if (wirePin < 0)
        return;
    listen(false);
    if (uartRx)
        Serial.end();
    pinMode(wirePin, INPUT);
    wirePin = -1;
    uartRx = false;
}

void setBaud(uint32_t baud)
{
    baudRate = baud;
    const uint32_t cpu = ESP.getCpuFreqMHz() * 1000000UL;
    cyclesPerBit = cpu / baud;
    isrLatencyCycles = ESP.getCpuFreqMHz() * 2; // ~2 us interrupt entry latency
}

void send(const uint8_t *data, size_t len)
{
    if (wirePin < 0)
        return;
    const bool wasListening = listening;
    listen(false);
    if (uartRx)
        releaseLine(); // pin 3 to GPIO for sending

    const uint32_t bit = cyclesPerBit;
    for (size_t i = 0; i < len; i++)
    {
        uint8_t v = data[i];
        const uint32_t saved = xt_rsil(15);
        uint32_t t = cycles();
        GPOC = pinMask; // start bit
        t += bit;
        waitUntil(t);
        for (uint8_t b = 0; b < 8; b++)
        {
            if (v & 1)
                GPOS = pinMask;
            else
                GPOC = pinMask;
            v >>= 1;
            t += bit;
            waitUntil(t);
        }
        GPOS = pinMask; // stop bit
        t += bit;
        waitUntil(t);
        xt_wsr_ps(saved);
    }

    clear();
    if (uartRx)
        uartRxMode();
    if (wasListening)
        listen(true);
}

void listen(bool enable)
{
    if (wirePin < 0 || enable == listening)
        return;
    if (!uartRx)
    {
        if (enable)
        {
            GPIEC = pinMask;
            attachInterrupt(digitalPinToInterrupt(wirePin), rxIsr, FALLING);
        }
        else
        {
            detachInterrupt(digitalPinToInterrupt(wirePin));
        }
    }
    listening = enable;
}

// A packet is complete once the line has been quiet for ~3 byte times.
size_t available()
{
    if (uartRx)
    {
        while (Serial.available() && rxLen < BUF_SIZE)
        {
            rxBuf[rxLen++] = Serial.read();
            lastByteCycle = cycles();
        }
    }
    if (!rxLen)
        return 0;
    const uint32_t quiet = cyclesPerBit * 30 + ESP.getCpuFreqMHz() * 300;
    if (cycles() - lastByteCycle < quiet)
        return 0;
    return rxLen;
}

const uint8_t *packet() { return rxBuf; }

void clear()
{
    rxLen = 0;
}

} // namespace HwEscWire

#endif
