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

#endif // ESP8266

// ---------------------------------------------------------------------------
// ESP32 family (ESP32-C3 on the BETAFPV P4 / P6): TX is bit-banged open-drain
// like on the ESP8266, RX uses the UART1 hardware routed to the same pin
// through the GPIO matrix, so receiving costs no CPU time on any output pin.
// UART1 must be free (no Serial1 protocol set on the receiver).
// ---------------------------------------------------------------------------
#if defined(TARGET_RX) && defined(PLATFORM_ESP32)

#include "HwEscWire.h"
#include <Arduino.h>
#include "driver/gpio.h"
#include "driver/uart.h"
#include "soc/gpio_reg.h"
#include "hal/cpu_hal.h"
#include "esp_rom_gpio.h"
#if CONFIG_IDF_TARGET_ESP32C3
#include "soc/usb_serial_jtag_reg.h"
#endif

namespace HwEscWire
{
static size_t echoToSkip; // our own bytes, heard back by the UART on the shared pin
static const uart_port_t UART = UART_NUM_1;
static int8_t wirePin = -1;
static uint32_t pinMask;
static uint32_t cyclesPerBit;
static uint32_t byteMs = 1;
static bool uartReady;
static bool listening;

static const size_t BUF_SIZE = 160;
static uint8_t rxBuf[BUF_SIZE];
static size_t rxLen;
static uint32_t lastByteMs;
static portMUX_TYPE wireMux = portMUX_INITIALIZER_UNLOCKED;

static inline uint32_t IRAM_ATTR cycles() { return cpu_hal_get_cycle_count(); }
static inline void IRAM_ATTR waitUntil(uint32_t target)
{
    while ((int32_t)(cycles() - target) < 0) {}
}
static inline void IRAM_ATTR lineLow() { REG_WRITE(GPIO_OUT_W1TC_REG, pinMask); }
static inline void IRAM_ATTR lineRelease() { REG_WRITE(GPIO_OUT_W1TS_REG, pinMask); }

static void drainUart()
{
    if (uartReady)
        uart_flush_input(UART);
}

bool begin(int8_t pin, uint32_t baud)
{
    if (pin < 0 || pin > 31)
        return false;
    end();
#if CONFIG_IDF_TARGET_ESP32C3
    // GPIO18/19 are the USB pins: turn the USB PHY and its D+ pull-up off
    if (pin == 18 || pin == 19)
    {
        CLEAR_PERI_REG_MASK(USB_SERIAL_JTAG_CONF0_REG, USB_SERIAL_JTAG_DP_PULLUP);
        CLEAR_PERI_REG_MASK(USB_SERIAL_JTAG_CONF0_REG, USB_SERIAL_JTAG_USB_PAD_ENABLE);
    }
#endif
    uart_config_t cfg = {};
    cfg.baud_rate = (int)baud;
    cfg.data_bits = UART_DATA_8_BITS;
    cfg.parity = UART_PARITY_DISABLE;
    cfg.stop_bits = UART_STOP_BITS_1;
    cfg.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    cfg.source_clk = UART_SCLK_APB;
    if (uart_driver_install(UART, 512, 0, 0, NULL, 0) != ESP_OK)
        return false; // UART1 in use (Serial1 protocol set?)
    uartReady = true;
    uart_param_config(UART, &cfg);
    uart_set_pin(UART, UART_PIN_NO_CHANGE, pin, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    wirePin = pin;
    pinMask = 1UL << pin;
    // Open-drain output with the input still on (the UART listens to the same pin),
    // released (high) when idle
    lineRelease();
    gpio_set_direction((gpio_num_t)pin, GPIO_MODE_INPUT_OUTPUT_OD);
    esp_rom_gpio_connect_out_signal(pin, SIG_GPIO_OUT_IDX, false, false);
    lineRelease();
    setBaud(baud);
    clear();
    return true;
}

void end()
{
    if (wirePin >= 0)
    {
        lineRelease();
        pinMode(wirePin, INPUT);
        wirePin = -1;
    }
    if (uartReady)
    {
        uart_driver_delete(UART);
        uartReady = false;
        echoToSkip = 0;
    }
    listening = false;
}

void setBaud(uint32_t baud)
{
    cyclesPerBit = ESP.getCpuFreqMHz() * 1000000UL / baud;
    byteMs = 10000UL / baud + 1;
    if (uartReady)
    {
        uart_set_baudrate(UART, baud);
        drainUart();
    }
}

void send(const uint8_t *data, size_t len)
{
    if (wirePin < 0)
        return;
    drainUart();
    echoToSkip = len; // the UART hears these bytes too: skipped in available()
    const uint32_t bit = cyclesPerBit;
    for (size_t i = 0; i < len; i++)
    {
        uint8_t v = data[i];
        portENTER_CRITICAL(&wireMux);
        uint32_t t = cycles();
        lineLow(); // start bit
        t += bit;
        waitUntil(t);
        for (uint8_t b = 0; b < 8; b++)
        {
            if (v & 1)
                lineRelease();
            else
                lineLow();
            v >>= 1;
            t += bit;
            waitUntil(t);
        }
        lineRelease(); // stop bit
        t += bit;
        waitUntil(t);
        portEXIT_CRITICAL(&wireMux);
    }
    clear();
}

void listen(bool enable)
{
    if (wirePin < 0 || enable == listening)
        return;
    if (enable && !echoToSkip)
        drainUart();
    listening = enable;
}

size_t available()
{
    if (!uartReady)
        return 0;
    size_t n = 0;
    uart_get_buffered_data_len(UART, &n);
    while (n && echoToSkip)
    {
        uint8_t dummy;
        if (uart_read_bytes(UART, &dummy, 1, 0) != 1)
            break;
        echoToSkip--;
        n--;
        lastByteMs = millis();
    }
    if (n && rxLen < BUF_SIZE)
    {
        const int got = uart_read_bytes(UART, rxBuf + rxLen, (BUF_SIZE - rxLen) < n ? (BUF_SIZE - rxLen) : n, 0);
        if (got > 0)
        {
            if (listening)
                rxLen += got;
            lastByteMs = millis();
        }
    }
    if (!rxLen)
        return 0;
    // complete once the line has been quiet for ~3 byte times (plus margin)
    if (millis() - lastByteMs < byteMs * 3 + 2)
        return 0;
    return rxLen;
}

const uint8_t *packet() { return rxBuf; }

void clear()
{
    rxLen = 0;
}

} // namespace HwEscWire

#endif // ESP32
