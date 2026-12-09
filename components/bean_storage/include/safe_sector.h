#pragma once
// Power-safe rewriting of one flash sector. Flash must be erased before it is written, so a power loss in between
// empties the sector. For the sector with the file list that means losing every flight. Here the new content first
// goes to a journal, and an unfinished write is completed at the next start. No hardware or RTOS dependency.
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define SAFE_SECTOR_SIZE 4096

typedef struct
{
    // Journal: address from 0. Target: sector number. All return true on success
    bool (*journal_read)(size_t address, void *data, size_t length);
    bool (*journal_erase)(size_t address); // one sector
    bool (*journal_write)(size_t address, const void *data, size_t length);
    bool (*target_read)(uint32_t sector, void *data);
    bool (*target_rewrite)(uint32_t sector, const void *data); // erase and write
    size_t journal_sectors; // at least 3: one for the list, the others hold content
} safe_sector_io_t;

typedef struct
{
    const safe_sector_io_t *io;
    uint32_t next; // first free place in the list
    uint32_t sequence;
    uint8_t buffer[SAFE_SECTOR_SIZE];
} safe_sector_t;

// Completes an interrupted write. Call before the file system reads anything
bool safe_sector_start(safe_sector_t *s, const safe_sector_io_t *io);
bool safe_sector_write(safe_sector_t *s, uint32_t sector, const void *data);
