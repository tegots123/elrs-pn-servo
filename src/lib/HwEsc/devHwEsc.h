#pragma once
#if defined(TARGET_RX)

#include "device.h"
#include <stdint.h>

// Hobbywing ESC programmer: reads/writes the ESC's settings over the throttle
// wire, on the PWM output that has the hwEsc flag set in its output config.

extern device_t HwEsc_device;

enum HwEscState : uint8_t
{
    HWESC_IDLE,
    HWESC_BUSY,
    HWESC_DONE,
    HWESC_FAILED,
};

int8_t hwEscGetOutput();          // 0-based output with the ESC, or -1
bool hwEscStartRead();            // false if it cannot start (message explains)
bool hwEscStartWrite();
HwEscState hwEscGetState();
const char *hwEscGetMessage();    // short status for the radio screen
bool hwEscBlockValid();           // settings were read from the ESC
uint8_t hwEscGetRaw(uint8_t setting);            // HwEsc::Setting index
void hwEscSetRaw(uint8_t setting, uint8_t raw);  // edits the local copy only
bool hwEscIsDirty();
bool hwEscLoadDefaults();
// One backup per receiver, kept in the receiver's settings storage
bool hwEscHasBackup();
bool hwEscSaveBackup();           // the settings on the ESC (last read/write)
bool hwEscLoadBackup();           // into the local copy (Write to save)
bool hwEscGetBackup(uint8_t *values); // S_COUNT raw values         // factory values into the local copy (Write to save)              // local copy differs from the ESC
const char *hwEscSessionCode();   // code used to unlock the ESC
bool hwEscSetSessionCode(const char *code); // 8 digits

// The ESC only accepts programming before it has seen a throttle signal, so
// programming happens in "program mode": requested here, it starts at the next
// power-up and keeps the ESC output silent (ESC not armed) until exited.
bool hwEscInProgMode();
void hwEscRequestProgMode();      // takes effect at the next power-up
bool hwEscExitProgMode();         // give the ESC its throttle signal back (throttle at neutral)
const char *hwEscLastReset();     // why the receiver last rebooted, if it crashed (else "")

#endif
