#pragma once
// Single-wire 9600 baud link to a PN Racing servo on a receiver output.
// The line is driven low when idle (like the PN programmer), driven high for
// 5 ms before each request, and released (input + pull-up) for the reply.

#include <stddef.h>
#include <stdint.h>

namespace PnServoWire
{
bool begin(int8_t pin);                    // takes the pin, drives it low
void end();                                // drives it low and stops listening
void send(const uint8_t *data, size_t len); // preamble + frame, then listens
size_t available();                        // bytes received once the line went quiet
const uint8_t *packet();
void clear();
void idle();                                // stop listening, drive the line low (between requests)
} // namespace PnServoWire
