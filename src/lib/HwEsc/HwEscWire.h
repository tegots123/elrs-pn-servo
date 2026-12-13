#pragma once
// Single-wire, half-duplex, open-drain UART on one GPIO (ESP8266/ESP8285).
// The pin only ever pulls the line low; the ESC's own pull-up makes it high,
// the same way the Hobbywing program box drives the throttle wire.
// TX is bit-banged with interrupts off for one byte at a time. RX uses the UART0
// hardware on GPIO3, or a one-byte-per-interrupt reader on other pins.

#include <stdint.h>
#include <stddef.h>

namespace HwEscWire
{
    bool begin(int8_t pin, uint32_t baud); // take the pin (open-drain, released)
    void end();                            // release the pin (left as input)
    void setBaud(uint32_t baud);
    void send(const uint8_t *data, size_t len); // blocking, ~87 us per byte at 115200
    void listen(bool enable);                   // arm/disarm packet reception
    // Returns the length of a completed received packet (0 if none). The packet stays
    // available until clear() or the next send().
    size_t available();
    const uint8_t *packet();
    void clear();
}
