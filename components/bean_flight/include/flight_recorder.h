#pragma once
// Moves flight records from RAM to the external flash. The put and control calls only copy memory and never wait
// for the flash, so the flight task can use them (FL-13).
#include "esp_err.h"
#include "flight_log.h"

esp_err_t recorder_init(bool in_flight); // in_flight: leave unfinished files alone for now
void recorder_put(const uint8_t *record, size_t length);
void recorder_prepare(void); // ARMED: start with an empty buffer and reserve a file. Also after a false launch
void recorder_discard(void); // PRELAUNCH: no file needed, remove what is there
// Launch. With flag 1 in the header (restart in flight) it continues in the file of the same flight
void recorder_start(const flog_header_t *header, uint32_t oldest_time);
void recorder_finish(void); // landed: write what is left and close
void recorder_note(const char *format, ...) __attribute__((format(printf, 1, 2))); // line in events.txt

typedef struct
{
    uint32_t dropped; // records lost since the last clear
    uint32_t highest_fill; // most bytes ever waiting during a recording
    uint32_t longest_write_ms;
    bool write_failed;
} recorder_stats_t;
void recorder_get_stats(recorder_stats_t *stats);
bool recorder_file_active(const char *name);
bool recorder_busy(void); // recording, or a close still running (BAT-07: wait before power-off)
