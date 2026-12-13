#pragma once
// Decodes UART bytes (8N1, idle high) from a list of edge timestamps.
// The edge ISR only records (time, new level); decoding happens later, so a
// slow bit rate like 9600 never holds interrupts off.

#include <stddef.h>
#include <stdint.h>

namespace EdgeUart
{
// One edge = timestamp (e.g. CPU cycles) with bit 0 replaced by the line
// level after the edge (4 bytes per edge; 1 cycle of error is irrelevant).
typedef uint32_t Edge;
inline uint32_t edgeTime(Edge e) { return e & ~1u; }
inline uint8_t edgeLevel(Edge e) { return e & 1u; }
inline Edge makeEdge(uint32_t t, uint8_t level) { return (t & ~1u) | (level & 1u); }

// Level of the line at time t, given edges sorted by time and the level before
// the first edge. Advances *idx for sequential queries.
inline uint8_t levelAt(const Edge *e, size_t n, size_t *idx, uint8_t initial, uint32_t t)
{
    uint8_t lvl = (*idx == 0) ? initial : edgeLevel(e[*idx - 1]);
    while (*idx < n && (int32_t)(edgeTime(e[*idx]) - t) <= 0)
    {
        lvl = edgeLevel(e[*idx]);
        (*idx)++;
    }
    return lvl;
}

// Returns the number of bytes written to out.
inline size_t decode(const Edge *e, size_t n, uint32_t bitTime, uint8_t *out, size_t maxOut)
{
    size_t count = 0;
    size_t i = 0;
    while (i < n && count < maxOut)
    {
        // next falling edge = start bit
        while (i < n && edgeLevel(e[i]) != 0)
            i++;
        if (i >= n)
            break;
        const uint32_t start = edgeTime(e[i]);
        size_t idx = i;
        uint8_t v = 0;
        for (uint8_t b = 0; b < 8; b++)
        {
            if (levelAt(e, n, &idx, 1, start + bitTime * (3 + 2 * b) / 2))
                v |= 1 << b;
        }
        out[count++] = v;
        // skip to the middle of the stop bit, then on to the next falling edge
        const uint32_t stopMid = start + bitTime * 19 / 2;
        while (i < n && (int32_t)(edgeTime(e[i]) - stopMid) <= 0)
            i++;
    }
    return count;
}
} // namespace EdgeUart
