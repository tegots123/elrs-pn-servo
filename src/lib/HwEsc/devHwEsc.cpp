#include "targets.h"

#if defined(TARGET_RX)

#include "devHwEsc.h"
#include "HwEscProtocol.h"
#include "common.h"
#include "config.h"
#include "crsf_protocol.h"
#include "devServoOutput.h"
#include "logging.h"

#if defined(PLATFORM_ESP8266)
#include <Arduino.h>
#include "elrs_eeprom.h"
extern "C" {
#include <user_interface.h>
}
#include "HwEscWire.h"
#define HWESC_SUPPORTED 1
#elif defined(PLATFORM_ESP32)
#include <Arduino.h>
#include "elrs_eeprom.h"
#include "esp_system.h"
#include "HwEscWire.h"
#define HWESC_SUPPORTED 1
#else
#define HWESC_SUPPORTED 0
#endif

#if !defined(HW_ESC_DEFAULT_CODE)
// Session code of the ESC this was developed on (EZRUN Mini28 FW 01-00.2.12).
// Used only if the code broadcast at power-up was missed.
#define HW_ESC_DEFAULT_CODE "43267240"
#endif

using namespace HwEsc;

static const uint32_t BOOT_LISTEN_MS = 3000;
static const uint32_t REPLY_TIMEOUT_MS = 60;
static const uint32_t READ_TIMEOUT_MS = 150;
static const uint32_t WRITE_TIMEOUT_MS = 600;
static const uint16_t NEUTRAL_TOLERANCE_US = 60;

enum Job : uint8_t { JOB_NONE, JOB_READ, JOB_WRITE };

enum Step : uint8_t
{
    ST_IDLE,
    ST_BOOT_LISTEN,
    ST_POLL,          // waiting for a poll reply
    ST_WAKE_HELLO,    // hello sent, short pause
    ST_WAKE_POLL1,
    ST_WAKE_CODE,     // code + poll sent
    ST_WAKE_ENTER,    // enter + poll sent
    ST_WAKE_POLLS,    // polling until the ESC answers
    ST_READ,          // settings read sent
    ST_WRITE,         // settings write sent
    ST_VERIFY_WAIT,   // write got no clean reply: wait, then read back
    ST_VERIFY,        // verification read sent
};

static int8_t escOutput = -1;
static int8_t escPin = -1;
static Job job = JOB_NONE;
static Step step = ST_IDLE;
static HwEscState state = HWESC_IDLE;
static const char *message = "";
static uint8_t tries;
static uint32_t stepStart;
static uint32_t stepTimeout;

static uint8_t block[BLOCK_LEN];   // local (editable) copy
static uint8_t escBlock[BLOCK_LEN];// what the ESC has
static bool blockValid;
static char sessionCode[9] = HW_ESC_DEFAULT_CODE;
static bool codeFromBoot;

static uint8_t txBuf[BLOCK_LEN + 16];
static bool progMode;
static char bootMessage[48];

// ---------------------------------------------------------------------------

static int8_t findEscOutput()
{
    for (uint8_t ch = 0; ch < GPIO_PIN_PWM_OUTPUTS_COUNT; ch++)
    {
        if (config.GetPwmChannel(ch)->val.hwEsc)
            return ch;
    }
    return -1;
}

static bool throttleAtNeutral()
{
    const rx_config_pwm_t *cfg = config.GetPwmChannel(escOutput);
    const uint32_t crsf = ChannelData[cfg->val.inputChannel];
    if (crsf == CRSF_CHANNEL_VALUE_UNSET)
        return true; // nothing sent to the ESC yet
    int32_t us = CRSF_to_US(crsf);
    if (cfg->val.inverted)
        us = 2 * US_CHANNEL_VALUE_CENTER - us;
    return abs(us - (int32_t)US_CHANNEL_VALUE_CENTER) <= NEUTRAL_TOLERANCE_US;
}

#if HWESC_SUPPORTED
static void sendFrame(const uint8_t *d, size_t n, Step next, uint32_t timeoutMs)
{
    HwEscWire::send(d, n);
    step = next;
    stepStart = millis();
    stepTimeout = timeoutMs;
}

static void sendPoll(Step next)
{
    size_t n = buildRead(REG_POLL, 1, txBuf);
    sendFrame(txBuf, n, next, REPLY_TIMEOUT_MS);
}

static void finish(HwEscState result, const char *msg)
{
    HwEscWire::end(); // line released: the ESC's pull-up keeps it idle
    if (!progMode && connectionState != wifiUpdate)
        servoHoldOutput(escOutput, false);
    job = JOB_NONE;
    step = ST_IDLE;
    state = result;
    message = msg;
    DBGLN("HwEsc: %s", msg);
    devicesTriggerEvent(EVENT_HWESC_JOB); // refresh the Lua fields
}

static void startJobAction()
{
    if (job == JOB_READ)
    {
        size_t n = buildRead(REG_SETTINGS, SETTINGS_READ_REGS, txBuf);
        sendFrame(txBuf, n, ST_READ, READ_TIMEOUT_MS);
    }
    else
    {
        size_t n = buildWrite(REG_SETTINGS, block, BLOCK_LEN, txBuf);
        sendFrame(txBuf, n, ST_WRITE, WRITE_TIMEOUT_MS);
    }
    tries = 0;
}

// What arrived since the last frame was sent
static ReplyKind takeReply(uint8_t fn, uint16_t reg, const uint8_t **data, size_t *len)
{
    size_t n = HwEscWire::available();
    if (!n)
        return REPLY_NONE;
    ReplyKind k = parseReply(HwEscWire::packet(), n, fn, reg, data, len);
    HwEscWire::clear();
    return k;
}
#endif

static bool startJob(Job j)
{
    if (state == HWESC_BUSY)
        return false;
#if !HWESC_SUPPORTED
    state = HWESC_FAILED;
    message = "Not supported on this RX";
    return false;
#else
    escOutput = findEscOutput();
    if (escOutput < 0)
    {
        state = HWESC_FAILED;
        message = "Set ESC Output first";
        return false;
    }
    if (j == JOB_WRITE && !blockValid)
    {
        state = HWESC_FAILED;
        message = "Read the ESC first";
        return false;
    }
    // In WiFi mode the receiver sends no pulses, so the ESC is not armed if
    // the radio was off since power-up
    if (!progMode && connectionState != wifiUpdate)
    {
        state = HWESC_FAILED;
        message = "Enter Prog Mode first";
        return false;
    }
    escPin = servoHoldOutput(escOutput, true);
    if (escPin < 0 || !HwEscWire::begin(escPin, BAUD))
    {
        state = HWESC_FAILED;
        message = "ESC pin not usable";
        return false;
    }
    HwEscWire::listen(true);
    job = j;
    state = HWESC_BUSY;
    message = j == JOB_READ ? "Reading..." : "Writing...";
    tries = 0;
    sendPoll(ST_POLL);
    devicesTriggerEvent(EVENT_HWESC_JOB); // schedule a timeout soon
    return true;
#endif
}

bool hwEscStartRead() { return startJob(JOB_READ); }
bool hwEscStartWrite() { return startJob(JOB_WRITE); }
HwEscState hwEscGetState() { return state; }
const char *hwEscGetMessage() { return message; }
bool hwEscBlockValid() { return blockValid; }
int8_t hwEscGetOutput() { return findEscOutput(); }
const char *hwEscSessionCode() { return sessionCode; }

bool hwEscSetSessionCode(const char *code)
{
    if (strlen(code) != 8)
        return false;
    for (uint8_t i = 0; i < 8; i++)
        if (code[i] < '0' || code[i] > '9')
            return false;
    memcpy(sessionCode, code, 8);
    sessionCode[8] = '\0';
    return true;
}
bool hwEscInProgMode() { return progMode; }

void hwEscRequestProgMode()
{
    // Stored on the ESC output, or on the PN servo output when there is no ESC
    int8_t out = findEscOutput();
    for (uint8_t ch = 0; out < 0 && ch < GPIO_PIN_PWM_OUTPUTS_COUNT; ch++)
        if (config.GetPwmChannel(ch)->val.pnServo)
            out = ch;
    if (out < 0)
    {
        state = HWESC_FAILED;
        message = "Set ESC/Servo Output first";
        return;
    }
    rx_config_pwm_t pwm;
    pwm.raw = config.GetPwmChannel(out)->raw;
    pwm.val.hwEscProg = 1;
    config.SetPwmChannelRaw(out, pwm.raw);
    state = HWESC_IDLE;
    message = "Now power-cycle the car";
}

bool hwEscExitProgMode()
{
    if (!progMode || state == HWESC_BUSY)
        return false;
    escOutput = findEscOutput();
    if (escOutput >= 0 && !throttleAtNeutral())
    {
        state = HWESC_FAILED;
        message = "Throttle not at neutral";
        return false;
    }
#if HWESC_SUPPORTED
    if (step == ST_BOOT_LISTEN)
    {
        HwEscWire::end();
        step = ST_IDLE;
    }
#endif
    progMode = false; // the PN servo device releases its output when it sees this
    if (escOutput >= 0)
        servoHoldOutput(escOutput, false);
    state = HWESC_IDLE;
    message = "Outputs on, ready to drive";
    return true;
}

const char *hwEscLastReset() { return bootMessage; }

uint8_t hwEscGetRaw(uint8_t setting)
{
    if (setting >= S_COUNT)
        return 0;
    return block[SETTINGS[setting].offset];
}

void hwEscSetRaw(uint8_t setting, uint8_t raw)
{
    if (setting >= S_COUNT)
        return;
    const SettingInfo &s = SETTINGS[setting];
    if (raw < s.rawMin) raw = s.rawMin;
    if (raw > s.rawMax) raw = s.rawMax;
    block[s.offset] = raw;
}

bool hwEscIsDirty() { return blockValid && memcmp(block, escBlock, BLOCK_LEN) != 0; }

// --- Backup: one per receiver, in the receiver's settings storage ------------
// The receiver config uses the start of the 1 KB storage; the backup sits near
// the end: "HWB1", 26 raw settings, checksum.
static const uint32_t BACKUP_ADDR = 960;
static const uint8_t BACKUP_MAGIC[4] = {'H', 'W', 'B', '1'};

#if HWESC_SUPPORTED
static ELRS_EEPROM backupStore; // same storage the receiver config uses (already started)

static bool readBackup(uint8_t *values)
{
    uint8_t sum = 0;
    for (uint8_t i = 0; i < 4; i++)
        if (backupStore.ReadByte(BACKUP_ADDR + i) != BACKUP_MAGIC[i])
            return false;
    for (uint8_t i = 0; i < S_COUNT; i++)
    {
        values[i] = backupStore.ReadByte(BACKUP_ADDR + 4 + i);
        sum += values[i];
        if (values[i] < SETTINGS[i].rawMin || values[i] > SETTINGS[i].rawMax)
            return false;
    }
    return backupStore.ReadByte(BACKUP_ADDR + 4 + S_COUNT) == (uint8_t)~sum;
}
#endif

bool hwEscHasBackup()
{
#if HWESC_SUPPORTED
    uint8_t v[S_COUNT];
    return readBackup(v);
#else
    return false;
#endif
}

bool hwEscSaveBackup()
{
#if HWESC_SUPPORTED
    if (!blockValid)
    {
        state = HWESC_FAILED;
        message = "Read the ESC first";
        return false;
    }
    // What is on the ESC (last read/write), not unsaved edits
    uint8_t sum = 0;
    for (uint8_t i = 0; i < 4; i++)
        backupStore.WriteByte(BACKUP_ADDR + i, BACKUP_MAGIC[i]);
    for (uint8_t i = 0; i < S_COUNT; i++)
    {
        const uint8_t v = escBlock[SETTINGS[i].offset];
        backupStore.WriteByte(BACKUP_ADDR + 4 + i, v);
        sum += v;
    }
    backupStore.WriteByte(BACKUP_ADDR + 4 + S_COUNT, ~sum);
    config.RequestCommit(); // saved by the receiver's safe commit (radio paused), not here
    state = HWESC_DONE;
    message = "Backup saved";
    return true;
#else
    return false;
#endif
}

bool hwEscLoadBackup()
{
#if HWESC_SUPPORTED
    uint8_t v[S_COUNT];
    if (!blockValid)
    {
        state = HWESC_FAILED;
        message = "Read the ESC first";
        return false;
    }
    if (!readBackup(v))
    {
        state = HWESC_FAILED;
        message = "No backup saved";
        return false;
    }
    for (uint8_t i = 0; i < S_COUNT; i++)
        block[SETTINGS[i].offset] = v[i];
    state = HWESC_IDLE;
    message = "Backup loaded: Write to save";
    return true;
#else
    return false;
#endif
}

bool hwEscGetBackup(uint8_t *values)
{
#if HWESC_SUPPORTED
    return readBackup(values);
#else
    return false;
#endif
}

bool hwEscLoadDefaults()
{
    if (!blockValid)
    {
        state = HWESC_FAILED;
        message = "Read the ESC first";
        return false;
    }
    for (uint8_t i = 0; i < S_COUNT; i++)
        block[SETTINGS[i].offset] = DEFAULTS[i];
    state = HWESC_IDLE;
    message = "Defaults loaded: Write to save";
    return true;
}

// ---------------------------------------------------------------------------
// Device callbacks
// ---------------------------------------------------------------------------

static void noteLastReset()
{
#if defined(PLATFORM_ESP8266)
    const rst_info *ri = ESP.getResetInfoPtr();
    if (ri->reason == REASON_EXCEPTION_RST)
        snprintf(bootMessage, sizeof(bootMessage), "E%u %08x", (unsigned)ri->exccause, (unsigned)ri->epc1);
    else if (ri->reason == REASON_SOFT_WDT_RST)
        snprintf(bootMessage, sizeof(bootMessage), "WDT %08x", (unsigned)ri->epc1);
    else if (ri->reason == REASON_WDT_RST)
        snprintf(bootMessage, sizeof(bootMessage), "HW WDT");
    else
        return;
#elif defined(PLATFORM_ESP32)
    const esp_reset_reason_t r = esp_reset_reason();
    if (r == ESP_RST_PANIC)
        snprintf(bootMessage, sizeof(bootMessage), "PANIC");
    else if (r == ESP_RST_INT_WDT || r == ESP_RST_TASK_WDT || r == ESP_RST_WDT)
        snprintf(bootMessage, sizeof(bootMessage), "WDT");
    else
        return;
#endif
}

static bool initialize()
{
    noteLastReset();
    // Program mode, for this power-up only (the flag may be on any output).
    // Also on receivers without ESC support: the PN servo uses the same program mode.
    for (uint8_t ch = 0; ch < GPIO_PIN_PWM_OUTPUTS_COUNT; ch++)
    {
        rx_config_pwm_t pwm;
        pwm.raw = config.GetPwmChannel(ch)->raw;
        if (pwm.val.hwEscProg)
        {
            pwm.val.hwEscProg = 0;
            config.SetPwmChannelRaw(ch, pwm.raw);
            progMode = true;
        }
    }
    if (progMode)
        devicesTriggerEvent(EVENT_HWESC_JOB); // refresh the Lua fields (Program Mode -> Exit Prog Mode)
#if HWESC_SUPPORTED
    escOutput = findEscOutput();
    if (!progMode || escOutput < 0)
        return true; // normal start: the ESC gets its throttle signal at once

    message = "Prog mode: reading ESC...";
    escPin = servoHoldOutput(escOutput, true);
    if (escPin >= 0 && HwEscWire::begin(escPin, BOOT_BAUD))
    {
        // Catch the session code the ESC broadcasts after power-up, then read it
        HwEscWire::listen(true);
        step = ST_BOOT_LISTEN;
        stepStart = millis();
    }
#endif
    return true;
}

static int start()
{
    return step == ST_BOOT_LISTEN ? 5 : DURATION_NEVER;
}

static int event()
{
    return state == HWESC_BUSY || step == ST_BOOT_LISTEN ? 1 : DURATION_IGNORE;
}

static int timeout()
{
#if HWESC_SUPPORTED
    const uint32_t now = millis();
    const uint8_t *data;
    size_t len;
    ReplyKind k;

    switch (step)
    {
    case ST_IDLE:
        return DURATION_NEVER;

    case ST_BOOT_LISTEN:
        if (HwEscWire::available())
        {
            char code[9];
            if (findSessionCode(HwEscWire::packet(), HwEscWire::available(), code))
            {
                memcpy(sessionCode, code, sizeof(sessionCode));
                codeFromBoot = true;
                DBGLN("HwEsc: session code %s", sessionCode);
            }
            HwEscWire::clear();
        }
        if (codeFromBoot || now - stepStart > BOOT_LISTEN_MS)
        {
            HwEscWire::end();
            step = ST_IDLE;
            if (progMode)
                startJob(JOB_READ); // the ESC is not armed yet: read it now
            return state == HWESC_BUSY ? 2 : DURATION_NEVER;
        }
        return 5;

    case ST_POLL:
        k = takeReply(FN_READ, REG_POLL, &data, &len);
        if (k == REPLY_OK)
        {
            startJobAction();
            return 2;
        }
        if (k == REPLY_BUSY || now - stepStart > stepTimeout)
        {
            if (++tries < 3)
            {
                sendPoll(ST_POLL);
                return 2;
            }
            // Not answering: send the program box's connect sequence.
            sendFrame(HELLO, sizeof(HELLO), ST_WAKE_HELLO, 300);
            return 10;
        }
        return 2;

    case ST_WAKE_HELLO:
        if (now - stepStart > stepTimeout)
        {
            HwEscWire::clear();
            sendPoll(ST_WAKE_POLL1);
        }
        return 5;

    case ST_WAKE_POLL1:
        if (now - stepStart > stepTimeout)
        {
            size_t n = 0;
            memcpy(txBuf, sessionCode, 8);
            n = 8 + buildRead(REG_POLL, 1, txBuf + 8);
            sendFrame(txBuf, n, ST_WAKE_CODE, 30);
        }
        return 5;

    case ST_WAKE_CODE:
        if (now - stepStart > stepTimeout)
        {
            memcpy(txBuf, ENTER, sizeof(ENTER));
            size_t n = sizeof(ENTER) + buildRead(REG_POLL, 1, txBuf + sizeof(ENTER));
            sendFrame(txBuf, n, ST_WAKE_ENTER, REPLY_TIMEOUT_MS);
            tries = 0;
        }
        return 5;

    case ST_WAKE_ENTER:
    case ST_WAKE_POLLS:
        k = takeReply(FN_READ, REG_POLL, &data, &len);
        if (k == REPLY_OK)
        {
            startJobAction();
            return 2;
        }
        if (now - stepStart > stepTimeout)
        {
            if (++tries > 12)
            {
                finish(HWESC_FAILED, "No answer from ESC");
                return DURATION_NEVER;
            }
            sendPoll(ST_WAKE_POLLS);
        }
        return 2;

    case ST_READ:
    case ST_VERIFY:
        k = takeReply(FN_READ, REG_SETTINGS, &data, &len);
        if (k == REPLY_OK && len >= BLOCK_LEN)
        {
            if (step == ST_VERIFY)
            {
                const bool ok = memcmp(data, block, BLOCK_LEN) == 0;
                memcpy(escBlock, data, BLOCK_LEN);
                finish(ok ? HWESC_DONE : HWESC_FAILED, ok ? "Saved to ESC" : "ESC did not take it");
            }
            else
            {
                memcpy(block, data, BLOCK_LEN);
                memcpy(escBlock, data, BLOCK_LEN);
                blockValid = true;
                finish(HWESC_DONE, "Read OK");
            }
            return DURATION_NEVER;
        }
        if (k == REPLY_BUSY || k == REPLY_ERROR || now - stepStart > stepTimeout)
        {
            if (++tries > 5)
            {
                finish(HWESC_FAILED, "Read failed");
                return DURATION_NEVER;
            }
            size_t n = buildRead(REG_SETTINGS, SETTINGS_READ_REGS, txBuf);
            sendFrame(txBuf, n, step, READ_TIMEOUT_MS);
        }
        return 2;

    case ST_WRITE:
        k = takeReply(FN_RW, REG_SETTINGS, &data, &len);
        if (k == REPLY_OK && len == BLOCK_LEN && memcmp(data, block, BLOCK_LEN) == 0)
        {
            memcpy(escBlock, block, BLOCK_LEN);
            finish(HWESC_DONE, "Saved to ESC");
            return DURATION_NEVER;
        }
        if (k != REPLY_NONE || now - stepStart > stepTimeout)
        {
            // Busy/odd reply or none: the ESC may still be saving. Check by reading back.
            step = ST_VERIFY_WAIT;
            stepStart = now;
            stepTimeout = 600;
        }
        return 5;

    case ST_VERIFY_WAIT:
        if (now - stepStart > stepTimeout)
        {
            tries = 0;
            HwEscWire::clear();
            size_t n = buildRead(REG_SETTINGS, SETTINGS_READ_REGS, txBuf);
            sendFrame(txBuf, n, ST_VERIFY, READ_TIMEOUT_MS);
        }
        return 5;
    }
#endif
    return DURATION_NEVER;
}

device_t HwEsc_device = {
    .initialize = initialize,
    .start = start,
    .event = event,
    .timeout = timeout,
    .subscribe = EVENT_HWESC_JOB,
};

#endif
