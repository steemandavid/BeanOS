// tel_logic.c — the V6 telemetry frame encoder (FSD 13.2). Pure, see tel_logic.h.
//
// Everything is little-endian and written byte by byte, so the layout is the same on
// the device (ESP32-S3, little-endian anyway), on the dongle and on a big-endian
// machine reading the recorded file. The field order is the FSD table's order; nothing
// here may reorder or resize a field without a frame version bump (magic byte).

#include "tel_logic.h"
#include <math.h>
#include <string.h>

uint8_t tel_magic_version_byte(void)
{
    return (uint8_t)(0xA0u | (TEL_FRAME_VERSION & 0x1Fu));
}

static void put_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static void put_u32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

uint16_t tel_crc16(const uint8_t *data, size_t len)
{
    // CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, MSB-first, bit by bit.
    // The same routine lives in the dongle firmware and in the ground station;
    // changing it here changes all three, so it stays this simple on purpose.
    uint16_t crc = 0xFFFFu;
    for (size_t i = 0; i < len; i++)
    {
        crc ^= (uint16_t)data[i] << 8;
        for (int bit = 0; bit < 8; bit++)
            crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u) : (uint16_t)(crc << 1);
    }
    return crc;
}

uint16_t tel_sound(uint8_t id, uint32_t at_ms, uint32_t now_ms)
{
    int32_t ahead = (int32_t)(at_ms - now_ms);
    if (id == 0 || id > 15 || ahead < -1000 || ahead > 2750)
        return 0;
    return (uint16_t)((id << 4 | (at_ms / 250 & 15)) << 8);
}

size_t tel_build_frame(const tel_frame_t *in, uint8_t out[TEL_FRAME_LEN])
{
    uint8_t *p = out;
    *p++       = tel_magic_version_byte();
    put_u16(p, in->seq);
    p += 2;
    put_u32(p, in->tboot_ms);
    p += 4;
    *p++ = in->state;
    *p++ = in->flags;
    put_u16(p, in->batt_mv);
    p += 2;
    put_u16(p, (uint16_t)in->height_dm);
    p += 2;
    put_u16(p, (uint16_t)in->vz_dm_s);
    p += 2;
    put_u16(p, in->accel_dm_s2);
    p += 2;
    *p++ = in->tilt_deg;
    *p++ = in->channels;
    put_u16(p, in->events);
    p += 2;
    for (int i = 0; i < 3; i++, p += 2)
        put_u16(p, (uint16_t)in->turn[i]);
    // p now points at the CRC slot: 27 payload bytes before it
    put_u16(p, tel_crc16(out, TEL_FRAME_LEN - 2));
    return TEL_FRAME_LEN;
}

bool tel_frame_valid(const uint8_t *bytes, size_t len)
{
    if (len != TEL_FRAME_LEN && len != TEL_FRAME_LEN_V1)
        return false;
    if (bytes[0] != (len == TEL_FRAME_LEN ? tel_magic_version_byte() : 0xA1u))
        return false;
    uint16_t want = (uint16_t)bytes[len - 2] | ((uint16_t)bytes[len - 1] << 8);
    return tel_crc16(bytes, len - 2) == want;
}

void tel_pack_turn(const float q[4], int16_t turn[3])
{
    for (int i = 0; i < 3; i++)
    {
        float v = q[0] < 0.0f ? -q[i + 1] : q[i + 1];
        turn[i] = isfinite(v) ? (int16_t)lroundf(fmaxf(-1.0f, fminf(1.0f, v)) * 32767.0f) : 0;
    }
}

static int tel_hex_nibble(char c)
{
    if (c >= '0' && c <= '9')
        return c - '0';
    if (c >= 'a' && c <= 'f')
        return c - 'a' + 10;
    if (c >= 'A' && c <= 'F')
        return c - 'A' + 10;
    return -1;
}

// Parse "aa:bb:cc:dd:ee:ff" into six bytes. Only a unicast address is accepted (B29):
// the multicast bit of the first octet rules out multicast and broadcast addresses,
// which ESP-NOW cannot encrypt, and the all-zero address is not a destination either.
bool tel_mac_parse(const char *text, uint8_t out[6])
{
    if (text == NULL || out == NULL || strlen(text) != 17)
        return false;
    unsigned long first = 0;
    bool any            = false;
    for (int i = 0; i < 6; i++)
    {
        if (i > 0 && text[i * 3 - 1] != ':')
            return false;
        int hi = tel_hex_nibble(text[i * 3]);
        int lo = tel_hex_nibble(text[i * 3 + 1]);
        if (hi < 0 || lo < 0)
            return false;
        unsigned long v = (unsigned long)(hi * 16 + lo);
        out[i]          = (uint8_t)v;
        any |= (v != 0);
        if (i == 0)
            first = v;
    }
    if (!any)
        return false; // 00:00:00:00:00:00 is not a destination
    return (first & 0x01u) == 0u; // unicast: the multicast bit is clear
}

uint16_t tel_events(const tel_moment_t *m)
{
    uint16_t ev = 0;
    if (m->state >= TEL_STATE_LAUNCH)
        ev |= TEL_EVENT_LAUNCH;
    if (m->state >= TEL_STATE_DESCENT && m->state <= TEL_STATE_MAIN)
        ev |= TEL_EVENT_APOGEE;
    if (m->state == TEL_STATE_LANDED)
        ev |= TEL_EVENT_LANDED;
    if (m->fired & m->drogue)
        ev |= TEL_EVENT_DROGUE;
    if (m->fired & m->main)
        ev |= TEL_EVENT_MAIN;
    if (m->fired & m->backup)
        ev |= TEL_EVENT_BACKUP;
    if (m->previous == TEL_STATE_LAUNCH && m->state == TEL_STATE_ARMED)
        ev |= TEL_EVENT_FALSE_START;
    if (m->previous > TEL_STATE_PRELAUNCH && m->state == TEL_STATE_PRELAUNCH)
        ev |= TEL_EVENT_DISARMED;
    return ev;
}
