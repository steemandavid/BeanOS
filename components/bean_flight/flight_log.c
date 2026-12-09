#include "flight_log.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static const char MAGIC[4] = { 'S', 'K', 'Y', 'B' };
static const char CSV_HEAD[] =
  "tijd_s,fase,druk_pa,temp_c,hoogte_m,ax_ms2,ay_ms2,az_ms2,gx_rads,gy_rads,gz_rads,batterij_v,begrensd\n";

static uint8_t crc8(const uint8_t *data, size_t length)
{
    uint8_t crc = 0xFF;
    for (size_t i = 0; i < length; i++)
    {
        crc ^= data[i];
        for (int b = 0; b < 8; b++)
        {
            crc = (uint8_t)((crc & 0x80) ? (crc << 1) ^ 0x31 : crc << 1);
        }
    }
    return crc;
}

static uint8_t *put16(uint8_t *p, int32_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
    return p + 2;
}

static uint8_t *put32(uint8_t *p, uint32_t v)
{
    for (int i = 0; i < 4; i++)
    {
        p[i] = (uint8_t)(v >> (8 * i));
    }
    return p + 4;
}

static uint8_t *putf(uint8_t *p, float v)
{
    uint32_t u;
    memcpy(&u, &v, 4);
    return put32(p, u);
}

static int16_t get16(const uint8_t *p)
{
    return (int16_t)(p[0] | p[1] << 8);
}

static uint32_t get32(const uint8_t *p)
{
    return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static float getf(const uint8_t *p)
{
    uint32_t u = get32(p);
    float v;
    memcpy(&v, &u, 4);
    return v;
}

static int32_t scaled(float value, float scale, int32_t limit)
{
    float x = value * scale;
    if (!(x == x))
    {
        return 0;
    }
    return x > (float)limit ? limit : (x < (float)-limit ? -limit : (int32_t)lrintf(x));
}

size_t flog_record_size(uint8_t type)
{
    switch (type)
    {
    case FLOG_IMU:
        return 18;
    case FLOG_BARO:
        return 12;
    case FLOG_ESTIMATE:
        return 19;
    case FLOG_EVENT:
        return 25;
    case FLOG_BATTERY:
        return 8;
    case FLOG_DROPPED:
        return 10;
    default:
        return 0;
    }
}

static uint8_t *begin(uint8_t *out, flog_type_t type, uint32_t time)
{
    out[0] = (uint8_t)type;
    return put32(out + 1, time);
}

static size_t finish(uint8_t *out, uint8_t *p)
{
    size_t n = (size_t)(p - out);
    *p       = crc8(out, n);
    return n + 1;
}

size_t flog_imu(uint8_t *out, uint32_t time, const int16_t accel[3], const int16_t gyro[3])
{
    uint8_t *p = begin(out, FLOG_IMU, time);
    for (int i = 0; i < 6; i++)
    {
        p = put16(p, i < 3 ? accel[i] : gyro[i - 3]);
    }
    return finish(out, p);
}

size_t flog_baro(uint8_t *out, uint32_t time, float pressure, float temperature)
{
    uint8_t *p = begin(out, FLOG_BARO, time);
    p          = put32(p, (uint32_t)(pressure * 100.0 + 0.5));
    p          = put16(p, scaled(temperature, 100, 32767));
    return finish(out, p);
}

size_t flog_estimate(uint8_t *out, uint32_t time, const flight_logic_t *fl)
{
    uint8_t *p = begin(out, FLOG_ESTIMATE, time);
    p          = put32(p, (uint32_t)scaled(fl->h, 100, 2000000000));
    p          = put16(p, scaled(fl->v, 10, 32767));
    p          = put16(p, scaled(fl->vi, 10, 32767));
    p          = put16(p, scaled(fl->baro_velocity, 10, 32767));
    p          = put16(p, scaled(flight_logic_tilt_deg(fl), 10, 32767));
    *p++       = (uint8_t)fl->state;
    return finish(out, p);
}

size_t flog_event(uint8_t *out, uint32_t time, const flight_event_t *e)
{
    uint8_t *p = begin(out, FLOG_EVENT, time);
    *p++       = (uint8_t)e->type;
    *p++       = (uint8_t)e->from;
    *p++       = (uint8_t)e->to;
    *p++       = (uint8_t)e->reason;
    p          = put32(p, (uint32_t)scaled(e->height, 100, 2000000000));
    p          = put16(p, scaled(e->velocity, 10, 32767));
    p          = put16(p, scaled(e->inertial_velocity, 10, 32767));
    p          = put16(p, scaled(e->baro_velocity, 10, 32767));
    p          = put16(p, scaled(e->tilt_deg, 10, 32767));
    p          = put16(p, scaled(e->backup_timer_s, 10, 32767));
    *p++       = (uint8_t)((e->saturated ? 1 : 0) | (e->thrust_mismatch ? 2 : 0));
    return finish(out, p);
}

size_t flog_battery(uint8_t *out, uint32_t time, int millivolt)
{
    return finish(out, put16(begin(out, FLOG_BATTERY, time), millivolt));
}

size_t flog_dropped(uint8_t *out, uint32_t time, uint32_t total)
{
    return finish(out, put32(begin(out, FLOG_DROPPED, time), total));
}

void flog_encode_header(const flog_header_t *h, uint8_t out[FLOG_HEADER_SIZE])
{
    memset(out, 0, FLOG_HEADER_SIZE);
    memcpy(out, MAGIC, 4);
    uint8_t *p = put16(out + 4, FLOG_VERSION);
    p          = put16(p, FLOG_HEADER_SIZE);
    memcpy(p, h->firmware, 31);
    memcpy(p + 32, h->device_id, 6);
    p += 38;
    *p++ = (uint8_t)h->mounting;
    *p++ = h->flags;
    p    = putf(p, h->accel_lsb);
    p    = putf(p, h->gyro_lsb);
    p    = putf(p, h->ground_pressure);
    p    = put32(p, h->launch_time);
    p    = put16(p, h->fast_hz);
    p    = put16(p, h->slow_hz);
    putf(p, h->launch_accel_g);
    out[FLOG_HEADER_SIZE - 1] = crc8(out, FLOG_HEADER_SIZE - 1);
}

bool flog_decode_header(const uint8_t in[FLOG_HEADER_SIZE], flog_header_t *h)
{
    if (memcmp(in, MAGIC, 4) != 0 || get16(in + 4) != FLOG_VERSION || get16(in + 6) != FLOG_HEADER_SIZE ||
        in[FLOG_HEADER_SIZE - 1] != crc8(in, FLOG_HEADER_SIZE - 1))
    {
        return false;
    }
    const uint8_t *p = in + 8;
    memcpy(h->firmware, p, 32);
    h->firmware[31] = '\0';
    memcpy(h->device_id, p + 32, 6);
    h->mounting        = (int8_t)p[38];
    h->flags           = p[39];
    h->accel_lsb       = getf(p + 40);
    h->gyro_lsb        = getf(p + 44);
    h->ground_pressure = getf(p + 48);
    h->launch_time     = get32(p + 52);
    h->fast_hz         = (uint16_t)get16(p + 56);
    h->slow_hz         = (uint16_t)get16(p + 58);
    h->launch_accel_g  = getf(p + 60);
    return true;
}

void flog_ring_init(flog_ring_t *ring, uint8_t *data, size_t size)
{
    *ring = (flog_ring_t){ .data = data, .size = size };
}

void flog_ring_reset(flog_ring_t *ring)
{
    ring->head = ring->used = 0;
    ring->dropped           = 0;
    ring->session++;
}

static uint8_t ring_byte(const flog_ring_t *ring, size_t offset)
{ // offset from the oldest byte
    return ring->data[(ring->head + ring->size - ring->used + offset) % ring->size];
}

static void drop_oldest(flog_ring_t *ring)
{
    size_t n   = flog_record_size(ring_byte(ring, 0));
    ring->used = n == 0 || n > ring->used ? 0 : ring->used - n;
}

bool flog_ring_put(flog_ring_t *ring, const uint8_t *record, size_t length, bool overwrite)
{
    while (overwrite && ring->used > 0 && ring->size - ring->used < length)
    {
        drop_oldest(ring);
    }
    if (ring->size - ring->used < length)
    {
        ring->dropped++;
        return false;
    }
    size_t first = ring->size - ring->head < length ? ring->size - ring->head : length;
    memcpy(ring->data + ring->head, record, first);
    memcpy(ring->data, record + first, length - first);
    ring->head = (ring->head + length) % ring->size;
    ring->used += length;
    return true;
}

void flog_ring_trim(flog_ring_t *ring, uint32_t oldest_time)
{
    while (ring->used > 5)
    {
        uint8_t t[4];
        for (size_t i = 0; i < 4; i++)
        {
            t[i] = ring_byte(ring, i + 1);
        }
        if ((int32_t)(get32(t) - oldest_time) >= 0)
        {
            return;
        }
        drop_oldest(ring);
    }
}

size_t flog_ring_get(flog_ring_t *ring, uint32_t session, uint8_t *out, size_t max)
{
    if (session != ring->session)
    {
        return 0;
    }
    size_t n     = ring->used < max ? ring->used : max;
    size_t start = (ring->head + ring->size - ring->used) % ring->size;
    size_t first = ring->size - start < n ? ring->size - start : n;
    memcpy(out, ring->data + start, first);
    memcpy(out + first, ring->data, n - first);
    ring->used -= n;
    return n;
}

static void flush(flog_csv_t *c)
{
    if (c->out_n > 0 && !c->failed)
    {
        c->failed = !c->write(c->out, c->out_n, c->arg);
    }
    c->out_n = 0;
}

void flog_csv_init(flog_csv_t *c, flog_write_t write, void *arg)
{
    memset(c, 0, sizeof(*c));
    c->write = write;
    c->arg   = arg;
    c->state = FLIGHT_STATE_ARMED;
}

static void csv_row(flog_csv_t *c, const uint8_t *r)
{
    if (sizeof(c->out) - c->out_n < 256)
    {
        flush(c);
    }
    char *p         = c->out + c->out_n;
    const char *end = c->out + sizeof(c->out);
    int32_t t       = (int32_t)(get32(r + 1) - c->header.launch_time);
    uint32_t u      = t < 0 ? 0u - (uint32_t)t : (uint32_t)t;
    p += snprintf(p,
                  (size_t)(end - p),
                  "%s%lu.%04lu,%s,",
                  t < 0 ? "-" : "",
                  (unsigned long)(u / 10000),
                  (unsigned long)(u % 10000),
                  flight_logic_state_name((flight_state_t)c->state));
    if (c->have_baro)
    {
        p += snprintf(p, (size_t)(end - p), "%.2f,%.2f,%.2f", c->pressure, c->temperature, c->height);
    }
    else
    {
        p += snprintf(p, (size_t)(end - p), ",,");
    }
    bool limit = false;
    for (int i = 0; i < 6; i++)
    {
        int16_t raw = get16(r + 5 + 2 * i);
        limit |= raw >= FLOG_SATURATED || raw <= -FLOG_SATURATED;
        p += snprintf(p, (size_t)(end - p), ",%.4f", raw * (double)(i < 3 ? c->header.accel_lsb : c->header.gyro_lsb));
    }
    if (c->have_battery)
    {
        p += snprintf(p, (size_t)(end - p), ",%.3f", c->millivolt / 1000.0);
    }
    else
    {
        p += snprintf(p, (size_t)(end - p), ",");
    }
    p += snprintf(p, (size_t)(end - p), ",%d\n", limit);
    c->out_n = (size_t)(p - c->out);
}

static void csv_record(flog_csv_t *c, const uint8_t *r)
{
    switch (r[0])
    {
    case FLOG_IMU:
        csv_row(c, r);
        break;
    case FLOG_BARO:
        c->pressure    = get32(r + 5) / 100.0;
        c->temperature = get16(r + 9) / 100.0;
        c->height      = 44330.8 * (pow((double)c->header.ground_pressure / 101325.0, 0.190263) -
                               pow(c->pressure / 101325.0, 0.190263));
        c->have_baro   = true;
        break;
    case FLOG_BATTERY:
        c->millivolt    = get16(r + 5);
        c->have_battery = true;
        break;
    case FLOG_EVENT:
        if (r[5] == FLIGHT_EVENT_STATE)
        {
            c->state = r[7];
        }
        break;
    default:
        break;
    }
}

bool flog_csv_feed(flog_csv_t *c, const uint8_t *data, size_t length)
{
    for (size_t i = 0; i < length && !c->failed; i++)
    {
        c->pending[c->pending_n++] = data[i];
        if (!c->have_header)
        {
            if (c->pending_n == FLOG_HEADER_SIZE)
            {
                if (!flog_decode_header(c->pending, &c->header))
                {
                    c->failed = true;
                    return false;
                }
                c->have_header = true;
                c->pending_n   = 0;
                memcpy(c->out, CSV_HEAD, sizeof(CSV_HEAD) - 1);
                c->out_n = sizeof(CSV_HEAD) - 1;
            }
            continue;
        }
        while (c->pending_n > 0)
        {
            size_t n = flog_record_size(c->pending[0]);
            if (n > c->pending_n)
            {
                break; // not complete yet
            }
            if (n > 0 && crc8(c->pending, n - 1) == c->pending[n - 1])
            {
                csv_record(c, c->pending);
            }
            else
            { // Damaged: look for the next record one byte further
                n = 1;
                c->bad_bytes++;
            }
            c->pending_n -= n;
            memmove(c->pending, c->pending + n, c->pending_n);
        }
    }
    return !c->failed;
}

bool flog_csv_finish(flog_csv_t *c)
{
    flush(c);
    return c->have_header && !c->failed;
}
