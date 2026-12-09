#include "safe_sector.h"
#include <string.h>

#define MAGIC   0x4A4E4C31u
#define PENDING 0xFFFFFFFFu
#define ENTRIES (SAFE_SECTOR_SIZE / sizeof(entry_t))

typedef struct
{
    uint32_t magic, sequence, sector, slot;
    uint32_t content_crc, entry_crc; // entry_crc covers the fields before it
    uint32_t state; // PENDING until the target is written, then 0
    uint32_t unused;
} entry_t;

static uint32_t crc32(const void *data, size_t length)
{
    const uint8_t *p = data;
    uint32_t crc     = 0xFFFFFFFFu;
    while (length-- > 0)
    {
        crc ^= *p++;
        for (int b = 0; b < 8; b++)
        {
            crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1)));
        }
    }
    return ~crc;
}

static bool finish(safe_sector_t *s, uint32_t index)
{
    const uint32_t done = 0;
    return s->io->journal_write(index * sizeof(entry_t) + offsetof(entry_t, state), &done, sizeof(done));
}

static bool is_blank(const entry_t *e)
{
    const uint8_t *p = (const uint8_t *)e;
    for (size_t i = 0; i < sizeof(*e); i++)
    {
        if (p[i] != 0xFF)
        {
            return false;
        }
    }
    return true;
}

bool safe_sector_start(safe_sector_t *s, const safe_sector_io_t *io)
{
    entry_t e, newest = { 0 };
    uint32_t newest_index = 0;
    bool found            = false;
    s->io                 = io;
    s->next = s->sequence = 0;
    for (uint32_t i = 0; i < ENTRIES; i++)
    {
        if (!io->journal_read(i * sizeof(e), &e, sizeof(e)))
        {
            return false;
        }
        if (is_blank(&e))
        {
            continue;
        }
        s->next = i + 1; // never write on a place that was touched
        if (e.magic == MAGIC && e.entry_crc == crc32(&e, offsetof(entry_t, entry_crc)) &&
            (!found || e.sequence > newest.sequence))
        {
            newest       = e;
            newest_index = i;
            found        = true;
        }
    }
    if (!found)
    {
        return true;
    }
    s->sequence = newest.sequence;
    if (newest.state != PENDING || newest.slot == 0 || newest.slot >= io->journal_sectors)
    {
        return true;
    }
    if (!io->journal_read(newest.slot * SAFE_SECTOR_SIZE, s->buffer, SAFE_SECTOR_SIZE))
    {
        return false;
    }
    if (crc32(s->buffer, SAFE_SECTOR_SIZE) != newest.content_crc)
    {
        return true;
    }
    return io->target_rewrite(newest.sector, s->buffer) && finish(s, newest_index);
}

bool safe_sector_write(safe_sector_t *s, uint32_t sector, const void *data)
{
    const safe_sector_io_t *io = s->io;
    if (io->target_read(sector, s->buffer) && memcmp(s->buffer, data, SAFE_SECTOR_SIZE) == 0)
    {
        return true;
    }
    if (s->next >= ENTRIES)
    { // every entry is finished here
        if (!io->journal_erase(0))
        {
            return false;
        }
        s->next = 0;
    }
    entry_t e   = { .magic       = MAGIC,
                    .sequence    = s->sequence + 1,
                    .sector      = sector,
                    .slot        = 1 + (s->sequence + 1) % (io->journal_sectors - 1),
                    .content_crc = crc32(data, SAFE_SECTOR_SIZE),
                    .state       = PENDING,
                    .unused      = PENDING };
    e.entry_crc = crc32(&e, offsetof(entry_t, entry_crc));
    if (!io->journal_erase(e.slot * SAFE_SECTOR_SIZE) ||
        !io->journal_write(e.slot * SAFE_SECTOR_SIZE, data, SAFE_SECTOR_SIZE))
    {
        return false;
    }
    uint32_t index = s->next++;
    s->sequence++;
    return io->journal_write(index * sizeof(e), &e, sizeof(e)) && io->target_rewrite(sector, data) && finish(s, index);
}
