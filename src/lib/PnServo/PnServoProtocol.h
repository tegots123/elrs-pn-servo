#pragma once
// PN Racing programmable servo board (500804C V4, e.g. "500833") protocol,
// reverse engineered from the PN USB programmer #500804U + PN-V2105 software.
//
// Link: the servo signal wire, 9600 8N1, idle high. The programmer holds the
// line high for 5 ms before each request (a PWM pulse is never that long),
// then sends a Dynamixel 1.0 style frame. The servo answers right after it.
//   FF FF id len instr params... chk      len = params + 2, chk = ~(id+len+instr+params)
//   reply: FF FF id len err data... chk
// Instructions seen:
//   8A 00 04      -> 4 bytes: 03 03 12 01 (firmware V031201)
//   CD addr n     -> read n bytes of the settings memory
//   CB addr data  -> write (no reply)
//   5A 00 01      -> factory reset, reply data AA
// Memory: 0x00..0x3A (59 bytes) settings, 0x3B..0x5E (36 bytes) name/date.

#include <stddef.h>
#include <stdint.h>
#include <string.h>

namespace PnServo
{
static const uint32_t BAUD = 9600;
static const uint32_t PREAMBLE_US = 5000;
static const uint8_t ID = 0x01;
static const uint8_t INS_VERSION = 0x8A;
static const uint8_t INS_READ = 0xCD;
static const uint8_t INS_WRITE = 0xCB;
static const uint8_t INS_RESET = 0x5A;
static const uint8_t BLOCK_LEN = 59;

// Settings block offsets
static const uint8_t OFS_CALIB = 0;       // 4 bytes, depend on the input mode
static const uint8_t OFS_ANGLE_A = 4;     // degrees (both written the same)
static const uint8_t OFS_ANGLE_B = 5;
static const uint8_t OFS_NEUTRAL = 6;     // raw - 128
static const uint8_t OFS_DAMPING = 11;    // copied to 40, 42, 44
static const uint8_t OFS_SENSITIVITY = 12; // 10 ultra high, 20 high, 30 medium, 40 low
static const uint8_t OFS_POWER_LOW = 15;  // power - 20
static const uint8_t OFS_POWER = 17;      // 17, 18, 19: power % * 255
static const uint8_t OFS_FLAGS = 37;
static const uint8_t OFS_DAMPING_COPIES[3] = {40, 42, 44};
static const uint8_t OFS_OVERLOAD = 53;   // 3 x {max output %*255, time *0.102 s}
static const uint8_t OFS_DATE = 48;       // day, month, year-2000

// Flags (byte 37)
static const uint8_t F_DIR_MASK = 0x03;   // 01 normal, 10 inverted
static const uint8_t F_DIR_NORMAL = 0x01;
static const uint8_t F_DIR_INVERTED = 0x02;
static const uint8_t F_SSR = 0x04;        // Sanwa SSR
static const uint8_t F_NARROW = 0x08;     // Futaba SR (narrow band)
static const uint8_t F_SOFT_START = 0x10;
static const uint8_t F_LOST_MASK = 0x60;  // 00 release, 40 keep position, 60 neutral
static const uint8_t F_OVERLOAD = 0x80;

enum InputMode : uint8_t { MODE_NORMAL, MODE_SR, MODE_SSR };
static const uint8_t CALIB[3][4] = {
    {0x3B, 0xD0, 0x0B, 0xF6}, // normal
    {0x19, 0x1F, 0x0A, 0xC4}, // Futaba SR
    {0x0B, 0x3E, 0x03, 0x1C}, // Sanwa SSR
};

inline uint8_t checksum(const uint8_t *f, size_t n) // n = whole frame length
{
    uint8_t s = 0;
    for (size_t i = 2; i < n - 1; i++)
        s += f[i];
    return ~s;
}

inline size_t buildFrame(uint8_t ins, const uint8_t *params, size_t np, uint8_t *out)
{
    out[0] = 0xFF;
    out[1] = 0xFF;
    out[2] = ID;
    out[3] = (uint8_t)(np + 2);
    out[4] = ins;
    memcpy(out + 5, params, np);
    const size_t n = np + 6;
    out[n - 1] = checksum(out, n);
    return n;
}

inline size_t buildVersion(uint8_t *out)
{
    const uint8_t p[2] = {0x00, 0x04};
    return buildFrame(INS_VERSION, p, 2, out);
}

inline size_t buildRead(uint8_t addr, uint8_t len, uint8_t *out)
{
    const uint8_t p[2] = {addr, len};
    return buildFrame(INS_READ, p, 2, out);
}

inline size_t buildWrite(uint8_t addr, const uint8_t *data, uint8_t len, uint8_t *out)
{
    uint8_t p[1 + 64];
    p[0] = addr;
    memcpy(p + 1, data, len);
    return buildFrame(INS_WRITE, p, 1 + len, out);
}

// Finds a valid status reply in a buffer that may also hold our own request.
// Returns a pointer to its data (after the error byte) and the data length.
inline bool parseReply(const uint8_t *in, size_t n, const uint8_t **data, size_t *len)
{
    for (size_t i = 0; i + 6 <= n; i++)
    {
        if (in[i] != 0xFF || in[i + 1] != 0xFF || in[i + 2] != ID)
            continue;
        const size_t flen = in[i + 3] + 4;
        if (i + flen > n || in[i + 3] < 2)
            continue;
        if (checksum(in + i, flen) != in[i + flen - 1])
            continue;
        if (in[i + 4] != 0x00) // a request (instruction) or an error status
            continue;
        *data = in + i + 5;
        *len = flen - 6;
        return true;
    }
    return false;
}

// --- Settings <-> block ----------------------------------------------------

enum Setting : uint8_t
{
    P_ANGLE,       // degrees 0..255
    P_NEUTRAL,     // -128..127
    P_POWER,       // percent 0..100
    P_DAMPING,     // 0..255
    P_SENSITIVITY, // 0 ultra high, 1 high, 2 medium, 3 low
    P_MODE,        // InputMode
    P_INVERT,      // 0/1
    P_SOFT_START,  // 0/1
    P_LOST_PPM,    // 0 release, 1 keep position, 2 go neutral
    P_OVERLOAD,    // 0/1
    P_OL1_TIME, P_OL1_POWER, // time in 0.1 s, power percent
    P_OL2_TIME, P_OL2_POWER,
    P_OL3_TIME, P_OL3_POWER,
    P_COUNT
};

inline uint8_t pctToRaw(int pct) { return (uint8_t)((pct * 255 + 99) / 100); } // rounds up, like the PN software
inline int rawToPct(uint8_t raw) { return (raw * 100 + 127) / 255; }
inline int rawToTenths(uint8_t raw) { return (raw * 102 + 50) / 100; } // 0.102 s per step, in 0.1 s
inline uint8_t tenthsToRaw(int t)
{
    int r = (t * 100 + 51) / 102;
    return r > 255 ? 255 : (r < 0 ? 0 : r);
}

inline int getSetting(const uint8_t *b, uint8_t s)
{
    const uint8_t f = b[OFS_FLAGS];
    switch (s)
    {
    case P_ANGLE: return b[OFS_ANGLE_A];
    case P_NEUTRAL: return (int)b[OFS_NEUTRAL] - 128;
    case P_POWER: return rawToPct(b[OFS_POWER]);
    case P_DAMPING: return b[OFS_DAMPING];
    case P_SENSITIVITY: {
        const int lvl = (b[OFS_SENSITIVITY] + 8) / 16 - 1; // nearest level
        return lvl < 0 ? 0 : (lvl > 3 ? 3 : lvl);
    }
    case P_MODE: return (f & F_NARROW) ? MODE_SR : (f & F_SSR) ? MODE_SSR : MODE_NORMAL;
    case P_INVERT: return (f & F_DIR_MASK) == F_DIR_INVERTED;
    case P_SOFT_START: return (f & F_SOFT_START) != 0;
    case P_LOST_PPM: return (f & F_LOST_MASK) == F_LOST_MASK ? 2 : ((f & F_LOST_MASK) == 0x40 ? 1 : 0);
    case P_OVERLOAD: return (f & F_OVERLOAD) != 0;
    default:
        if (s >= P_OL1_TIME && s < P_COUNT)
        {
            const uint8_t lvl = (s - P_OL1_TIME) / 2;
            const bool isPower = (s - P_OL1_TIME) & 1;
            const uint8_t raw = b[OFS_OVERLOAD + lvl * 2 + (isPower ? 0 : 1)];
            return isPower ? rawToPct(raw) : rawToTenths(raw);
        }
        return 0;
    }
}

inline void setSetting(uint8_t *b, uint8_t s, int v)
{
    uint8_t &f = b[OFS_FLAGS];
    switch (s)
    {
    case P_ANGLE:
        b[OFS_ANGLE_A] = b[OFS_ANGLE_B] = (uint8_t)v;
        break;
    case P_NEUTRAL:
        b[OFS_NEUTRAL] = (uint8_t)(v + 128);
        break;
    case P_POWER: {
        const uint8_t r = pctToRaw(v);
        b[OFS_POWER] = b[OFS_POWER + 1] = b[OFS_POWER + 2] = r;
        b[OFS_POWER_LOW] = r > 20 ? r - 20 : 0;
        break;
    }
    case P_DAMPING:
        b[OFS_DAMPING] = (uint8_t)v;
        for (uint8_t o : OFS_DAMPING_COPIES)
            b[o] = (uint8_t)v;
        break;
    case P_SENSITIVITY:
        b[OFS_SENSITIVITY] = (uint8_t)((v < 0 ? 0 : (v > 3 ? 3 : v)) + 1) * 0x10;
        break;
    case P_MODE:
        if (v > MODE_SSR)
            v = MODE_NORMAL;
        f &= ~(F_NARROW | F_SSR);
        if (v == MODE_SR) f |= F_NARROW;
        if (v == MODE_SSR) f |= F_SSR;
        memcpy(b + OFS_CALIB, CALIB[v], 4);
        break;
    case P_INVERT:
        f = (f & ~F_DIR_MASK) | (v ? F_DIR_INVERTED : F_DIR_NORMAL);
        break;
    case P_SOFT_START:
        f = v ? (f | F_SOFT_START) : (f & ~F_SOFT_START);
        break;
    case P_LOST_PPM:
        f = (f & ~F_LOST_MASK) | (v == 2 ? 0x60 : (v == 1 ? 0x40 : 0x00));
        break;
    case P_OVERLOAD:
        f = v ? (f | F_OVERLOAD) : (f & ~F_OVERLOAD);
        break;
    default:
        if (s >= P_OL1_TIME && s < P_COUNT)
        {
            const uint8_t lvl = (s - P_OL1_TIME) / 2;
            const bool isPower = (s - P_OL1_TIME) & 1;
            b[OFS_OVERLOAD + lvl * 2 + (isPower ? 0 : 1)] = isPower ? pctToRaw(v) : tenthsToRaw(v);
        }
        break;
    }
}
} // namespace PnServo
