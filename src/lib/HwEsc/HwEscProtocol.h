#pragma once
// Hobbywing ESC programming protocol (EZRUN Mini28 / LCD Program Box Pro).
// Reverse engineered from logic analyzer captures; plain C++, no Arduino deps.
//
// Link: the ESC's throttle signal wire, single-wire half duplex, 115200 8N1.
// Frames are Modbus-like with CRC-16/MODBUS (little-endian) over the whole frame:
//   READ    01 FD 03 03  RR RR  CC CC                               CRC
//   reply   FD 01 00 03  RR RR  NN <NN bytes>                       CRC
//   WRITE   01 FD 03 17  RR RR CC CC  RR RR CC CC  NN <NN bytes>    CRC
//   reply   FD 01 00 17  RR RR  00 NN <NN bytes read back>          CRC
//   error   function code with bit 7 set; code 05 = busy/acknowledge
// Connect (as the LCD box does): poll, "hello", 8-digit session code + poll,
// enter-programming broadcast + poll, then polls until the ESC answers.
// The ESC broadcasts its session code at 19200 baud ~0.4-0.8 s after power-up.

#include <stdint.h>
#include <stddef.h>
#include <string.h>

namespace HwEsc {

static const uint32_t BAUD = 115200;
static const uint32_t BOOT_BAUD = 19200;

static const uint8_t ADDR_BOX = 0x01;
static const uint8_t ADDR_ESC = 0xFD;
static const uint8_t FN_READ = 0x03;
static const uint8_t FN_RW = 0x17;

static const uint16_t REG_POLL = 0x2C24;
static const uint16_t REG_SETTINGS = 0x3538;
static const uint8_t SETTINGS_WRITE_REGS = 0x18; // 48 bytes are written
static const uint8_t SETTINGS_READ_REGS = 0x30;  // the box reads 96 bytes
static const size_t BLOCK_LEN = SETTINGS_WRITE_REGS * 2;

static const uint8_t HELLO[] = {0x04, 0x00, 0x02, 0x04, 0x02, 0x02, 0x00, 0x00};
static const uint8_t ENTER[] = {0x00, 0x00, 0x00, 0x80, 0x00, 0x00, 0x05, 0xF2, 0xC3};

inline uint16_t crc16(const uint8_t *d, size_t n)
{
    uint16_t c = 0xFFFF;
    for (size_t i = 0; i < n; i++)
    {
        c ^= d[i];
        for (int b = 0; b < 8; b++)
            c = (c & 1) ? (uint16_t)((c >> 1) ^ 0xA001) : (uint16_t)(c >> 1);
    }
    return c;
}

inline size_t finish(uint8_t *out, size_t n)
{
    uint16_t c = crc16(out, n);
    out[n++] = c & 0xFF;
    out[n++] = c >> 8;
    return n;
}

inline bool crcOk(const uint8_t *in, size_t n)
{
    if (n < 4)
        return false;
    uint16_t c = crc16(in, n - 2);
    return in[n - 2] == (c & 0xFF) && in[n - 1] == (c >> 8);
}

// cap >= 10
inline size_t buildRead(uint16_t reg, uint16_t regs, uint8_t *out)
{
    size_t n = 0;
    out[n++] = ADDR_BOX; out[n++] = ADDR_ESC; out[n++] = 0x03; out[n++] = FN_READ;
    out[n++] = reg >> 8; out[n++] = reg & 0xFF;
    out[n++] = regs >> 8; out[n++] = regs & 0xFF;
    return finish(out, n);
}

// cap >= len + 15, len even
inline size_t buildWrite(uint16_t reg, const uint8_t *data, size_t len, uint8_t *out)
{
    uint16_t regs = (uint16_t)(len / 2);
    size_t n = 0;
    out[n++] = ADDR_BOX; out[n++] = ADDR_ESC; out[n++] = 0x03; out[n++] = FN_RW;
    out[n++] = reg >> 8; out[n++] = reg & 0xFF; out[n++] = regs >> 8; out[n++] = regs & 0xFF;
    out[n++] = reg >> 8; out[n++] = reg & 0xFF; out[n++] = regs >> 8; out[n++] = regs & 0xFF;
    out[n++] = (uint8_t)len;
    memcpy(out + n, data, len);
    n += len;
    return finish(out, n);
}

enum ReplyKind : uint8_t { REPLY_NONE, REPLY_OK, REPLY_BUSY, REPLY_ERROR };

// Finds an ESC reply frame inside a received packet (which may also contain an
// echo or other traffic) and validates it. On REPLY_OK *data/*len point at the payload.
inline ReplyKind parseReply(const uint8_t *in, size_t n, uint8_t fn, uint16_t reg,
                            const uint8_t **data, size_t *len)
{
    for (size_t i = 0; i + 4 <= n; i++)
    {
        if (in[i] != ADDR_ESC || in[i + 1] != ADDR_BOX || in[i + 2] != 0x00)
            continue;
        const uint8_t *f = in + i;
        size_t rest = n - i;
        if (f[3] & 0x80)
        {
            // error frame: FD 01 00 Fx RR RR EE CRC CRC
            if (rest >= 9 && crcOk(f, 9))
                return f[6] == 0x05 ? REPLY_BUSY : REPLY_ERROR;
            continue;
        }
        if (f[3] != fn || rest < 8 || (((uint16_t)f[4] << 8) | f[5]) != reg)
            continue;
        size_t hdr, cnt;
        if (fn == FN_READ) { hdr = 7; cnt = f[6]; }
        else { hdr = 8; cnt = ((size_t)f[6] << 8) | f[7]; }
        if (rest < hdr + cnt + 2 || !crcOk(f, hdr + cnt + 2))
            continue;
        *data = f + hdr;
        *len = cnt;
        return REPLY_OK;
    }
    return REPLY_NONE;
}

// Looks for the 8-digit session code the ESC broadcasts at boot.
inline bool findSessionCode(const uint8_t *in, size_t n, char code[9])
{
    for (size_t i = 0; i + 8 <= n; i++)
    {
        bool ok = true;
        for (size_t k = 0; k < 8 && ok; k++)
            ok = in[i + k] >= '0' && in[i + k] <= '9';
        if (ok && (i + 8 == n || in[i + 8] == ' '))
        {
            memcpy(code, in + i, 8);
            code[8] = 0;
            return true;
        }
    }
    return false;
}

// ---------------------------------------------------------------------------
// Settings block map (48 bytes at REG_SETTINGS; 1..15 = profile name)
// ---------------------------------------------------------------------------
enum Setting : uint8_t {
    S_RUNNING_MODE, S_MAX_FWD, S_MAX_REV, S_CUTOFF, S_THERMAL, S_BEC, S_ROTATION,
    S_THROTTLE_RATE, S_NEUTRAL, S_INITIAL_FORCE, S_COAST, S_PWM_FREQ, S_SOFT_VALUE,
    S_SOFT_RANGE, S_DRAG_BRAKE, S_MAX_BRAKE, S_BRAKE_RATE, S_BRAKE_FREQ, S_BOOST,
    S_BOOST_ACT, S_BOOST_START, S_BOOST_END, S_TURBO, S_TURBO_DELAY, S_TURBO_UP,
    S_TURBO_DOWN,
    S_COUNT
};

struct SettingInfo {
    uint8_t offset;   // byte in the block
    uint8_t rawMin;   // valid raw range
    uint8_t rawMax;
    int8_t display;   // shown value = raw + display (numeric settings only)
};

// Every setting is stored as an index or value; see the comments for meaning.
// Factory defaults (raw), same order as Setting. Confirmed on an EZRUN Mini28
// after a reset, and against Hobbywing's spec table.
static const uint8_t DEFAULTS[S_COUNT] = {
    1, 24, 0, 1, 1, 0, 0, 20, 3, 1, 0, 4, 0,  // run mode .. softening value
    0, 0, 80, 8, 4, 0, 0, 11, 39, 20, 2, 7, 7, // softening range .. turbo decrease
};

static const SettingInfo SETTINGS[S_COUNT] = {
    {16, 0, 2, 0},    // running mode: Fwd/Br, Fwd/Rev/Br, Fwd/Rev
    {17, 0, 24, 0},   // max forward: MAX_FWD_PCT[raw]
    {18, 0, 3, 0},    // max reverse: 25/50/75/100 %
    {19, 0, 36, 0},   // cutoff: off, auto 3.3V/cell, 4.0..7.4 V
    {20, 0, 2, 0},    // thermal: off, 105 C, 125 C
    {21, 0, 1, 0},    // BEC: 6.0 V, 7.4 V
    {22, 0, 1, 0},    // rotation: CCW, CW
    {23, 1, 30, 0},   // throttle rate 1..30
    {24, 0, 7, 3},    // neutral range: raw + 3 = 3..10 %
    {25, 0, 14, 1},   // initial force: raw + 1 = 1..15 %
    {26, 0, 15, 0},   // coast 0..15 %
    {27, 0, 8, 0},    // PWM: 1K 2K 4K 8K 12K 16K 24K 32K custom
    {28, 0, 30, 0},   // softening value 0..30 deg
    {29, 0, 13, 0},   // softening range: SOFT_RANGE_PCT[raw]
    {30, 0, 100, 0},  // drag brake %
    {31, 0, 100, 0},  // max brake %
    {32, 1, 20, 0},   // brake rate 1..20
    {33, 0, 8, 0},    // brake freq: 1K 2K 3K 4K 6K 8K 12K 16K custom
    {34, 0, 56, 0},   // boost timing deg
    {35, 0, 1, 0},    // boost activation: RPM, Auto
    {36, 0, 69, 0},   // boost start: 500 + 500*raw RPM
    {37, 0, 114, 0},  // boost end: 3000 + 500*raw RPM
    {38, 0, 56, 0},   // turbo timing deg
    {39, 0, 11, 0},   // turbo delay: TURBO_DELAY list
    {40, 0, 10, 0},   // turbo increase: 3*(raw+1) deg/0.1s, 10 = instant
    {41, 0, 10, 0},   // turbo decrease: same
};

static const uint8_t MAX_FWD_PCT[25] = {30, 32, 34, 36, 38, 40, 42, 44, 46, 48, 50, 53, 56,
                                        59, 62, 65, 68, 71, 74, 77, 80, 85, 90, 95, 100};
static const uint8_t SOFT_RANGE_PCT[14] = {0, 10, 20, 25, 30, 35, 40, 45, 50, 55, 60, 65, 70, 75};

} // namespace HwEsc
