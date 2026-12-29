#include "flight_log.h"
#include <ctype.h>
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
    case FLOG_SETTINGS:
        return 64;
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

size_t flog_settings(uint8_t *out, uint32_t time, const char *text, size_t part)
{
    size_t length = strlen(text), parts = (length + FLOG_TEXT_PART - 1) / FLOG_TEXT_PART;
    if (part >= parts || parts > 255)
    {
        return 0;
    }
    uint8_t *p  = begin(out, FLOG_SETTINGS, time);
    size_t left = length - part * FLOG_TEXT_PART;
    *p++        = (uint8_t)part;
    *p++        = (uint8_t)parts;
    memset(p, 0, FLOG_TEXT_PART);
    memcpy(p, text + part * FLOG_TEXT_PART, left < FLOG_TEXT_PART ? left : FLOG_TEXT_PART);
    return finish(out, p + FLOG_TEXT_PART);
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

bool flog_reader_feed(flog_reader_t *r, const uint8_t *data, size_t length)
{
    for (size_t i = 0; i < length; i++)
    {
        r->pending[r->pending_n++] = data[i];
        if (!r->have_header)
        {
            if (r->pending_n == FLOG_HEADER_SIZE)
            {
                r->pending_n = 0;
                if (!flog_decode_header(r->pending, &r->header))
                {
                    return false;
                }
                r->have_header = true;
            }
            continue;
        }
        while (r->pending_n > 0)
        {
            size_t n = flog_record_size(r->pending[0]);
            if (n > r->pending_n)
            {
                break; // not complete yet
            }
            if (n > 0 && crc8(r->pending, n - 1) == r->pending[n - 1])
            {
                r->record(r->pending, r->arg);
            }
            else
            { // Damaged: look for the next record one byte further
                n = 1;
                r->bad_bytes++;
            }
            r->pending_n -= n;
            memmove(r->pending, r->pending + n, r->pending_n);
        }
    }
    return true;
}

/* ---------- summary ---------- */

#define BLOCK_TICKS 2500 // 0.25 s
#define END_BLOCKS  32 // 8 s at rest after the landing
#define LAND_BAND   2.0f // m around the final height
#define SPEED_TIME  16 // blocks, 4 s
#define SHORT_FALL  24 // blocks, 6 s: not certain that the speed is steady

static void next_block(flog_summarizer_t *s)
{
    if (s->count < s->size)
    {
        s->heights[s->count] = s->n > 0 ? (float)(s->sum / s->n) : NAN;
    }
    s->count++;
    s->sum = 0;
    s->n   = 0;
}

static double baro_height(const flog_header_t *h, double pressure)
{
    return 44330.8 * (pow((double)h->ground_pressure / 101325.0, 0.190263) - pow(pressure / 101325.0, 0.190263));
}

static void highest(flog_summarizer_t *s, int32_t t, float height)
{
    if (height > s->result.max_height)
    {
        s->result.max_height = height;
        s->result.apogee_s   = (float)t / 10000;
    }
}

static void summary_record(const uint8_t *r, void *arg)
{
    flog_summarizer_t *s = arg;
    int32_t t            = (int32_t)(get32(r + 1) - s->reader.header.launch_time);
    bool up              = s->state == FLIGHT_STATE_LAUNCH || s->state == FLIGHT_STATE_ASCENT;
    switch (r[0])
    {
    case FLOG_IMU:
        if (t >= 0 && s->thrust)
        {
            float a2 = 0;
            for (int i = 0; i < 3; i++)
            {
                int16_t raw = get16(r + 5 + 2 * i);
                float a     = raw * s->reader.header.accel_lsb;
                a2 += a * a;
                s->result.accel_limited |= raw >= FLOG_SATURATED || raw <= -FLOG_SATURATED;
            }
            s->accel2 = fmaxf(s->accel2, a2);
        }
        break;
    case FLOG_ESTIMATE:
        if (up)
        {
            highest(s, t, (int32_t)get32(r + 5) / 100.0f);
        }
        break;
    case FLOG_BARO:
        if (t >= 0)
        {
            // The limit also stops damaged times from looping for long
            while (s->count < (size_t)(t / BLOCK_TICKS) && s->count < s->size)
            {
                next_block(s);
            }
            if (s->count == (size_t)(t / BLOCK_TICKS))
            {
                s->sum += baro_height(&s->reader.header, get32(r + 5) / 100.0);
                s->n++;
            }
        }
        break;
    case FLOG_EVENT:
        if (r[5] == FLIGHT_EVENT_BURNOUT || r[5] == FLIGHT_EVENT_RELIGHT)
        {
            s->thrust = r[5] == FLIGHT_EVENT_RELIGHT;
        }
        else if (r[5] == FLIGHT_EVENT_STATE)
        {
            s->state = r[7];
            if ((s->state == FLIGHT_STATE_DESCENT || s->state == FLIGHT_STATE_DROGUE) && up) // DROGUE: dual deploy
            {
                highest(s, t, (int32_t)get32(r + 9) / 100.0f);
                s->apogee = t > 0 ? (size_t)(t / BLOCK_TICKS) + 1 : 0;
                s->thrust = false;
            }
        }
        break;
    default:
        break;
    }
}

void flog_summary_init(flog_summarizer_t *s, float *heights, size_t size)
{
    *s = (flog_summarizer_t){ .reader  = { .record = summary_record, .arg = s },
                              .state   = FLIGHT_STATE_ARMED,
                              .thrust  = true,
                              .heights = heights,
                              .size    = size };
}

bool flog_summary_feed(flog_summarizer_t *s, const uint8_t *data, size_t length)
{
    return flog_reader_feed(&s->reader, data, length);
}

static bool in_air(float height, float ground)
{
    return !isnan(height) && height > ground + LAND_BAND;
}

static double det3(const double a[3], const double b[3], const double c[3])
{
    return a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0]) + a[2] * (b[0] * c[1] - b[1] * c[0]);
}

// Speed at the touchdown from the sums of x^k and of height * x^k, x = seconds before the last block. left: height of
// that block above the ground, *more: the time it still needs. A short fall can still go faster and faster: then it
// counts with its acceleration. 0 = not known
static double touchdown(const double sx[5], const double sh[3], bool is_short, double left, double *more)
{
    double n = sx[0];
    if (is_short && n >= 6)
    {
        double d = det3(sx, sx + 1, sx + 2);
        if (d > 0)
        {
            double v = -det3(sx, sh, sx + 2) / d, a = -2 * det3(sx, sx + 1, sh) / d;
            if (v > 0.5 && a > 1)
            {
                double at_end = sqrt(v * v + 2 * a * left);
                *more         = 2 * left / (v + at_end);
                return at_end;
            }
        }
    }
    double d = n * sx[2] - sx[1] * sx[1];
    double v = n < 4 || d <= 0 ? 0 : -(n * sh[1] - sx[1] * sh[0]) / d;
    *more    = v > 0.5 ? left / v : 0;
    return v > 0.5 ? v : 0;
}

static void find_landing(flog_summarizer_t *s)
{
    const float *h = s->heights;
    size_t end     = s->count;
    if (s->apogee == 0 || end >= s->size || end < s->apogee + END_BLOCKS)
    {
        return;
    }
    // At rest: the last 8 s stay within the band
    double sum = 0;
    int n      = 0;
    for (size_t i = end - END_BLOCKS; i < end; i++)
    {
        if (!isnan(h[i]))
        {
            sum += h[i];
            n++;
        }
    }
    if (n < END_BLOCKS / 2)
    {
        return;
    }
    float ground = (float)(sum / n);
    // Nothing flies below the place where it lands: that is the pressure of a charge or of the impact
    size_t last = end; // last block in the air
    while (last > s->apogee && !in_air(h[last - 1], ground))
    {
        last--;
    }
    if (last > end - END_BLOCKS || last <= s->apogee)
    {
        return;
    }
    float left   = h[last - 1] - ground;
    double sx[5] = { 0 }, sh[3] = { 0 };
    for (size_t i = last > s->apogee + SPEED_TIME ? last - SPEED_TIME : s->apogee; i < last; i++)
    {
        if (in_air(h[i], ground))
        {
            double x = -0.25 * (double)(last - 1 - i), power = 1;
            for (int k = 0; k < 5; k++, power *= x)
            {
                sx[k] += power;
                if (k < 3)
                {
                    sh[k] += power * h[i];
                }
            }
        }
    }
    double more, speed = touchdown(sx, sh, last - s->apogee <= SHORT_FALL, left, &more);
    if (speed <= 0)
    {
        return;
    }
    s->result.landed        = true;
    s->result.landing_speed = (float)speed;
    // Middle of the last block, plus the time for the rest of the way down
    s->result.duration_s = (float)(((double)last - 0.5) * 0.25 + more);
}

bool flog_summary_finish(flog_summarizer_t *s, flog_summary_t *result)
{
    find_landing(s);
    s->result.max_accel = sqrtf(s->accel2);
    *result             = s->result;
    return s->reader.have_header && s->state >= FLIGHT_STATE_LAUNCH;
}

/* ---------- CSV ---------- */

static void flush(flog_csv_t *c)
{
    if (c->out_n > 0 && !c->failed)
    {
        c->failed = !c->write(c->out, c->out_n, c->arg);
    }
    c->out_n = 0;
}

static void csv_row(flog_csv_t *c, const uint8_t *r)
{
    if (sizeof(c->out) - c->out_n < 256)
    {
        flush(c);
    }
    char *p         = c->out + c->out_n;
    const char *end = c->out + sizeof(c->out);
    int32_t t       = (int32_t)(get32(r + 1) - c->reader.header.launch_time);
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
        p += snprintf(p,
                      (size_t)(end - p),
                      ",%.4f",
                      raw * (double)(i < 3 ? c->reader.header.accel_lsb : c->reader.header.gyro_lsb));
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

static void csv_record(const uint8_t *r, void *arg)
{
    flog_csv_t *c = arg;
    switch (r[0])
    {
    case FLOG_IMU:
        csv_row(c, r);
        break;
    case FLOG_BARO:
        c->pressure    = get32(r + 5) / 100.0;
        c->temperature = get16(r + 9) / 100.0;
        c->height      = baro_height(&c->reader.header, c->pressure);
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

void flog_csv_init(flog_csv_t *c, flog_write_t write, void *arg)
{
    memset(c, 0, sizeof(*c));
    c->write  = write;
    c->arg    = arg;
    c->state  = FLIGHT_STATE_ARMED;
    c->reader = (flog_reader_t){ .record = csv_record, .arg = c };
    c->out_n  = sizeof(CSV_HEAD) - 1;
    memcpy(c->out, CSV_HEAD, c->out_n);
}

bool flog_csv_feed(flog_csv_t *c, const uint8_t *data, size_t length)
{
    if (!flog_reader_feed(&c->reader, data, length))
    {
        c->failed = true;
    }
    return !c->failed;
}

bool flog_csv_finish(flog_csv_t *c)
{
    flush(c);
    return c->reader.have_header && !c->failed;
}

int flog_highest_number(const char *text, int highest)
{
    static const char start[] = "flight_";
    for (; *text != '\0'; text++)
    {
        size_t n = 0;
        while (start[n] != '\0' && tolower((unsigned char)text[n]) == start[n])
        {
            n++;
        }
        if (start[n] != '\0')
        {
            continue;
        }
        int number = 0, digits = 0;
        for (; isdigit((unsigned char)text[n]) && digits < 7; n++, digits++)
        {
            number = number * 10 + (text[n] - '0');
        }
        highest = number > highest ? number : highest;
    }
    return highest;
}
