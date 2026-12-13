#pragma once
#if defined(TARGET_RX)

#include "device.h"
#include <stdint.h>

// PN Racing programmable servo: read/write its settings over the servo's
// signal wire, in program mode (shared with the Hobbywing ESC programming).

extern device_t PnServo_device;

enum PnServoState : uint8_t
{
    PNS_IDLE,
    PNS_BUSY,
    PNS_DONE,
    PNS_FAILED,
};

int8_t pnServoGetOutput();          // 0-based output with the servo, or -1
bool pnServoStartRead();
bool pnServoStartWrite();
PnServoState pnServoGetState();
const char *pnServoGetMessage();
bool pnServoBlockValid();
int pnServoGet(uint8_t setting);            // PnServo::Setting, display units
void pnServoSet(uint8_t setting, int value); // edits the local copy only
bool pnServoIsDirty();

#endif
