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
// Stop (hold=true) or resume (hold=false) driving one output, so another module
// (e.g. the Hobbywing ESC programmer) can use the pin. Returns the GPIO, or -1.
int8_t servoHoldOutput(uint8_t ch, bool hold);
// Current output pulse of a channel in us (0 if none yet)
uint16_t servoGetOutputUs(uint8_t ch);

#endif
