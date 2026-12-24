#include "targets.h"

#if defined(TARGET_RX)

#include "devPnServo.h"
#include "PnServoProtocol.h"
#include "common.h"
#include "config.h"
#include "devHwEsc.h"
#include "devServoOutput.h"
#include "logging.h"

#if defined(PLATFORM_ESP8266) || defined(PLATFORM_ESP32)
#include "PnServoWire.h"
#include "elrs_eeprom.h"
#define PNSERVO_SUPPORTED 1
#else
#define PNSERVO_SUPPORTED 0
#endif

using namespace PnServo;

static const uint32_t REPLY_TIMEOUT_MS = 80;
static const uint32_t SAVE_WAIT_MS = 150;   // after a write, before reading back
static const uint32_t BOOT_TRY_MS = 2500;   // keep asking this long after power-up (a deaf receiver gives up quickly)
static const uint32_t FIRST_REQUEST_MS = 1400; // PN programmer: line held low ~1.4 s after power-on, then the first request
static const uint32_t KEEPALIVE_MS = 300;   // the PN software polls every ~0.3 s

enum Job : uint8_t { JOB_NONE, JOB_READ, JOB_WRITE };
enum Step : uint8_t { ST_IDLE, ST_BOOT_WAIT, ST_VERSION, ST_READ, ST_WRITE2_WAIT, ST_WRITE_WAIT, ST_HELD, ST_KEEPALIVE };

static int8_t output = -1;
static int8_t pin = -1;
static bool held;
static Job job;
static Step step = ST_IDLE;
static PnServoState state = PNS_IDLE;
static const char *message = "";
static uint8_t tries;
static uint32_t stepStart;
static bool verifying;
static bool booting;      // first read after power-up: retry until BOOT_TRY_MS
static bool writePending; // Write pressed during the power-up read: write instead
static bool cantHear;     // a read got no answer: skip the read-back after writes
static uint32_t bootStart;
static uint32_t lastPoll;

static uint8_t block[BLOCK_LEN];
static uint8_t servoBlock[BLOCK_LEN];
static bool blockValid;
static uint8_t txBuf[BLOCK_LEN + 8];

// --- Write-only fallback ------------------------------------------------------
// Some receivers (RadioMaster ER3C-i) have ~500 ohm pull-ups on every servo
// output. The servo hears and obeys the receiver, but its answer (it can only
// sink ~1 kohm) never pulls the line low enough to be read. So the receiver
// keeps the last known settings block itself and programs the servo blindly:
// a read that gets no answer falls back to these values, and a write that
// cannot be read back is reported as "sent, not verified".
//
// Starting values: the block read from this servo (500833, V031201) with the
// RP2040 bench on 2026-12-12 (Futaba SR mode, angle 90, neutral -67).
static const uint8_t DEFAULT_BLOCK[BLOCK_LEN] = {
    0x19, 0x1F, 0x0A, 0xC4, 0x5A, 0x5A, 0x3D, 0x03, 0x00, 0x26, 0x00, 0x78,
    0x20, 0x00, 0x00, 0xEB, 0x05, 0xFF, 0xFF, 0xFF, 0x18, 0x10, 0x0C, 0x08,
    0x02, 0x00, 0x26, 0x00, 0x26, 0x00, 0x26, 0x00, 0x00, 0x00, 0x00, 0x01,
    0x01, 0xE9, 0x40, 0x00, 0x78, 0x00, 0x78, 0x00, 0x78, 0x00, 0x00, 0x00,
    0x18, 0x08, 0x17, 0x00, 0x00, 0xA0, 0x32, 0x80, 0x50, 0x40, 0x78};

// Name/date block (0x3B..0x5E). The PN software writes it right after the
// settings (captures 22/23: settings, then 125 ms later this block); the servo
// appears to store the new settings only after it. Contents: "#500833**", date.
static const uint8_t ID_ADDR = 0x3B;
static const uint8_t ID_LEN = 36;
static const uint8_t ID_BLOCK[ID_LEN] = {
    0x23, 0xE3, 0x00, 0x00, 0x00, 0x35, 0x30, 0x30, 0x38, 0x33, 0x33, 0x2A,
    0x2A, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01};
static const uint32_t WRITE_GAP_MS = 125; // between the two writes, like the PN software

// Stored near the end of the 1 KB settings storage, before the ESC backup (960):
// "PNB1", 59 bytes, checksum.
static const uint32_t STORE_ADDR = 880;
static const uint8_t STORE_MAGIC[4] = {'P', 'N', 'B', '1'};

#if PNSERVO_SUPPORTED
static ELRS_EEPROM store; // same storage the receiver config uses (already started)

static bool loadStored(uint8_t *b)
{
    for (uint8_t i = 0; i < 4; i++)
        if (store.ReadByte(STORE_ADDR + i) != STORE_MAGIC[i])
            return false;
    uint8_t sum = 0;
    for (uint8_t i = 0; i < BLOCK_LEN; i++)
    {
        b[i] = store.ReadByte(STORE_ADDR + 4 + i);
        sum += b[i];
    }
    return store.ReadByte(STORE_ADDR + 4 + BLOCK_LEN) == (uint8_t)~sum;
}

static void saveStored(const uint8_t *b)
{
    uint8_t stored[BLOCK_LEN];
    if (loadStored(stored) && memcmp(stored, b, BLOCK_LEN) == 0)
        return; // unchanged: spare the flash
    uint8_t sum = 0;
    for (uint8_t i = 0; i < 4; i++)
        store.WriteByte(STORE_ADDR + i, STORE_MAGIC[i]);
    for (uint8_t i = 0; i < BLOCK_LEN; i++)
    {
        store.WriteByte(STORE_ADDR + 4 + i, b[i]);
        sum += b[i];
    }
    store.WriteByte(STORE_ADDR + 4 + BLOCK_LEN, ~sum);
    config.RequestCommit(); // saved by the receiver's safe commit (radio paused), not here
}

static void loadKnownBlock()
{
    if (!loadStored(block))
        memcpy(block, DEFAULT_BLOCK, BLOCK_LEN);
    memcpy(servoBlock, block, BLOCK_LEN);
    blockValid = true;
}
#endif

static int8_t findOutput()
{
    for (uint8_t ch = 0; ch < GPIO_PIN_PWM_OUTPUTS_COUNT; ch++)
        if (config.GetPwmChannel(ch)->val.pnServo)
            return ch;
    return -1;
}

int8_t pnServoGetOutput() { return findOutput(); }
PnServoState pnServoGetState() { return state; }
const char *pnServoGetMessage() { return message; }
bool pnServoBlockValid() { return blockValid; }
int pnServoGet(uint8_t s) { return getSetting(block, s); }
void pnServoSet(uint8_t s, int v) { setSetting(block, s, v); }
bool pnServoIsDirty() { return blockValid && memcmp(block, servoBlock, BLOCK_LEN) != 0; }

#if PNSERVO_SUPPORTED
static bool holdOutput()
{
    if (held)
        return true;
    output = findOutput();
    if (output < 0)
        return false;
    pin = servoHoldOutput(output, true);
    if (pin < 0 || !PnServoWire::begin(pin))
    {
        servoHoldOutput(output, false);
        return false;
    }
    held = true;
    return true;
}

static void releaseOutput()
{
    if (!held)
        return;
    PnServoWire::end();
    servoHoldOutput(output, false);
    held = false;
}

static void finish(PnServoState result, const char *msg)
{
    PnServoWire::idle();
    lastPoll = millis();
    job = JOB_NONE;
    step = ST_HELD;
    state = result;
    message = msg;
    DBGLN("PnServo: %s", msg);
    devicesTriggerEvent(EVENT_HWESC_JOB); // refresh the Lua fields
}

// Same sequence as the PN software: firmware version first, then the whole block
static void requestVersion()
{
    size_t len = buildVersion(txBuf);
    PnServoWire::send(txBuf, len);
    step = ST_VERSION;
    stepStart = millis();
}

static void requestBlock()
{
    size_t len = buildRead(0, BLOCK_LEN, txBuf);
    PnServoWire::send(txBuf, len);
    step = ST_READ;
    stepStart = millis();
}

static void startRead(bool verify)
{
    verifying = verify;
    tries = 0;
    requestVersion();
}

static void beginWrite()
{
    job = JOB_WRITE;
    state = PNS_BUSY;
    message = "Writing...";
    writePending = false;
    booting = false;
    PnServoWire::idle();           // stop listening for a read reply, line low
    size_t len = buildWrite(0, block, BLOCK_LEN, txBuf);
    PnServoWire::send(txBuf, len); // no reply to a write
    step = ST_WRITE2_WAIT;         // then the name/date block, like the PN software
    stepStart = millis();
}
#endif

static bool startJob(Job j)
{
    // Write pressed while the power-up read is still trying: don't make the
    // user wait for it (a receiver that cannot hear the servo never succeeds)
    if (state == PNS_BUSY && booting && j == JOB_WRITE && blockValid)
    {
        writePending = true;
        message = "Writing...";
        devicesTriggerEvent(EVENT_HWESC_JOB);
        return true;
    }
    if (state == PNS_BUSY)
        return false;
#if !PNSERVO_SUPPORTED
    state = PNS_FAILED;
    message = "Not supported on this RX";
    return false;
#else
    if (findOutput() < 0)
    {
        state = PNS_FAILED;
        message = "Set Servo Output first";
        return false;
    }
    if (!hwEscInProgMode() && connectionState != wifiUpdate)
    {
        state = PNS_FAILED;
        message = "Enter Prog Mode first";
        return false;
    }
    if (j == JOB_WRITE && !blockValid)
    {
        state = PNS_FAILED;
        message = "Read the servo first";
        return false;
    }
    if (!holdOutput())
    {
        state = PNS_FAILED;
        message = "Servo pin not usable";
        return false;
    }
    job = j;
    state = PNS_BUSY;
    if (j == JOB_READ)
    {
        message = "Reading...";
        startRead(false);
    }
    else
    {
        beginWrite();
    }
    devicesTriggerEvent(EVENT_HWESC_JOB);
    return true;
#endif
}

bool pnServoStartRead() { return startJob(JOB_READ); }
bool pnServoStartWrite() { return startJob(JOB_WRITE); }

// ---------------------------------------------------------------------------

static bool initialize()
{
#if PNSERVO_SUPPORTED
    loadKnownBlock(); // last written/read settings, or this servo's starting values
    // HwEsc_device is initialized first and decides whether this power-up is in program mode
    if (hwEscInProgMode() && findOutput() >= 0 && holdOutput())
    {
        step = ST_BOOT_WAIT; // line held low (PnServoWire::begin), first request after FIRST_REQUEST_MS
        stepStart = millis();
        bootStart = stepStart;
        booting = true;
        state = PNS_BUSY;
        message = "Prog mode: reading servo...";
    }
#endif
    return true;
}

static int start()
{
    return step == ST_IDLE ? DURATION_NEVER : 0;
}

static int event()
{
    return step == ST_IDLE ? DURATION_IGNORE : 2;
}

static int timeout()
{
#if PNSERVO_SUPPORTED
    const uint32_t now = millis();
    switch (step)
    {
    case ST_IDLE:
        return DURATION_NEVER;

    case ST_HELD:
        // No pulses on this output until program mode ends
        if (!hwEscInProgMode())
        {
            releaseOutput();
            step = ST_IDLE;
            if (state != PNS_BUSY)
                state = PNS_IDLE;
            return DURATION_NEVER;
        }
        // Keep the servo in its programming state, like the PN software does
        if (now - lastPoll >= KEEPALIVE_MS)
        {
            lastPoll = now;
            size_t len = buildVersion(txBuf);
            PnServoWire::send(txBuf, len);
            step = ST_KEEPALIVE;
            stepStart = now;
            return 10;
        }
        return 20;

    case ST_KEEPALIVE:
        // Answer not needed; just let it finish before going back to idle
        if (PnServoWire::available() || now - stepStart > 150)
        {
            PnServoWire::idle();
            step = ST_HELD;
        }
        return 10;

    case ST_BOOT_WAIT:
        if (now - bootStart < FIRST_REQUEST_MS)
            return 20;  // keep the line quietly low, like the PN programmer after power-on
        if (writePending)
        {
            beginWrite();
            return 10;
        }
        job = JOB_READ;
        startRead(false);
        return 5;

    case ST_VERSION:
    case ST_READ: {
        if (writePending)
        {
            beginWrite(); // abandon the power-up read
            return 10;
        }
        const size_t n = PnServoWire::available();
        const uint8_t *data;
        size_t len;
        const size_t want = step == ST_VERSION ? 4 : BLOCK_LEN;
        if (n && parseReply(PnServoWire::packet(), n, &data, &len) && len == want)
        {
            tries = 0;
            if (step == ST_VERSION)
            {
                requestBlock();
                return 5;
            }
            if (verifying)
            {
                const bool ok = memcmp(data, block, BLOCK_LEN) == 0;
                memcpy(servoBlock, data, BLOCK_LEN);
                saveStored(servoBlock);
                finish(ok ? PNS_DONE : PNS_FAILED, ok ? "Saved to servo" : "Servo did not take it");
            }
            else
            {
                memcpy(block, data, BLOCK_LEN);
                memcpy(servoBlock, data, BLOCK_LEN);
                blockValid = true;
                booting = false;
                cantHear = false;
                saveStored(servoBlock);
                finish(PNS_DONE, "Servo read OK");
            }
            return 100;
        }
        if (n || now - stepStart > REPLY_TIMEOUT_MS + 100)
        {
            // Space requests ~300 ms apart like the PN programmer, line low in between
            if (now - stepStart < KEEPALIVE_MS)
            {
                PnServoWire::idle();
                return 10;
            }
            const bool keepTrying = booting && (now - bootStart < BOOT_TRY_MS);
            if (++tries > 4 && !keepTrying)
            {
                booting = false;
                if (verifying)
                {
                    // Write-only: the servo got it but we cannot hear it confirm
                    memcpy(servoBlock, block, BLOCK_LEN);
                    saveStored(servoBlock);
                    finish(PNS_DONE, "Sent (not verified)");
                }
                else
                {
                    // Keep showing the last known values so they can be edited and written
                    cantHear = true;
                    finish(PNS_FAILED, "No answer: saved values");
                }
                return 100;
            }
            PnServoWire::idle();
            if (step == ST_VERSION)
                requestVersion(); // retry (after >= 20 ms low)
            else
                requestBlock();
        }
        return 5;
    }

    case ST_WRITE2_WAIT:
        if (now - stepStart < WRITE_GAP_MS)
            return 10;
        {
            size_t len = buildWrite(ID_ADDR, ID_BLOCK, ID_LEN, txBuf);
            PnServoWire::send(txBuf, len);
        }
        step = ST_WRITE_WAIT;
        stepStart = now;
        return 10;

    case ST_WRITE_WAIT:
        if (now - stepStart < SAVE_WAIT_MS)
            return 10;
        if (cantHear)
        {
            // This receiver cannot hear the servo: don't spend ~1.5 s on a read-back
            memcpy(servoBlock, block, BLOCK_LEN);
            saveStored(servoBlock);
            finish(PNS_DONE, "Sent (not verified)");
            return 100;
        }
        startRead(true); // read back to check
        return 5;
    }
#endif
    return DURATION_NEVER;
}

device_t PnServo_device = {
    .initialize = initialize,
    .start = start,
    .event = event,
    .timeout = timeout,
    .subscribe = EVENT_HWESC_JOB,
};

#endif
