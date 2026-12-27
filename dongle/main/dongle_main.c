// dongle_main.c — the V6 telemetry dongle (FSD 13.2, B28).
//
// A small ESP-IDF app for an ESP32-S3 or ESP32-C3 board with native USB. It
// listens for the SkyBean's ESP-NOW telemetry frames on the configured
// channel, checks length, magic and CRC (tel_logic.c, the same file the craft
// uses), applies the sender filter, and bridges every good frame to the laptop
// as one line over USB-CDC:
//
//     T <sender mac 12 hex> <payload 54 hex, 42 for a version 1 frame> <crc 4 hex>
//
// payload = the first 21 frame bytes (magic .. gebeurtenissen), crc = the
// frame's own CRC-16 field, so a bare serial monitor is enough to check a
// frame by hand. Informational and ack lines start with '#'. The ground
// station filters by sender address (TEL-08); the mac command does the same
// job here, and is required for encrypted telemetry (see below).
//
// The dongle decides nothing about the flight (TEL-02): it receives, checks
// and prints. Commands, one per line (see help):
//
//     help
//     channel <1..13>              listen channel (the craft's telemetry.channel)
//     key <text>                   telemetry.key; 'key' alone clears it
//     mac <aa:bb:cc:dd:ee:ff>     accept only this sender
//     mac auto                     lock onto the first sender seen
//     mac none                     accept any sender (default)
//     stats                        rx counters and current settings
//
// Encryption (TEL-08): lmk = SHA-256(telemetry.key)[0:16] with tel_sha256.c,
// the same derivation as the craft. ESP-NOW decrypts an incoming frame only
// when the sender's MAC is a registered peer with the right lmk, so with a key
// set, 'mac' must name the craft. Unencrypted frames arrive without any peer
// at all. channel, key and the sender filter live in NVS and survive a
// power cycle.

#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#include "esp_err.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs.h"
#include "nvs_flash.h"

#include "tel_logic.h"
#include "tel_sha256.h"

#define NVS_NAMESPACE "telcfg"
#define KEY_MAX_LEN   63 // same cap as the craft's telemetry.key rule (config_rules.c)
#define KEY_MIN_LEN   8 // same floor as the craft's telemetry.key rule

typedef enum
{
    FILTER_NONE = 0, // accept any sender (default)
    FILTER_AUTO, // lock onto the first sender seen
    FILTER_FIXED, // accept one configured sender MAC only
} filter_mode_t;

static struct
{
    uint8_t channel; // 1..13, the craft's telemetry.channel
    char key[KEY_MAX_LEN + 1]; // telemetry.key text, empty = unencrypted
    uint8_t lmk[16]; // SHA-256(key)[0:16], valid when have_lmk
    bool have_lmk;
    filter_mode_t filter;
    uint8_t filter_mac[6]; // last fixed sender MAC
    uint8_t peer_mac[6]; // the registered peer, when peer_up
    bool first_sender_seen; // none: logged once; auto: the lock
    uint8_t first_sender[6];
    bool espnow_up;
    bool peer_up; // the sender peer is registered in the ESP-NOW list
    // rx counters, written from the ESP-NOW task and print_task, read by 'stats'
    uint32_t rx_ok, rx_badlen, rx_badcrc, rx_filtered;
    uint32_t rx_dropped; // the laptop did not read fast enough
    uint32_t rx_open; // unencrypted, refused because a key is set
} d;

// The receive callback runs in the WiFi task, which must never wait. It only puts the frame here; print_task does the
// rest, so a slow or closed serial port costs frames at most, not the radio
typedef struct
{
    uint8_t src[6];
    bool broadcast;
    uint8_t len; // version 1 or 2, so the craft and the dongle can be updated one after the other
    uint8_t frame[TEL_FRAME_LEN];
} received_t;

#define QUEUE_FRAMES 32 // more than 3 s at the highest rate
static QueueHandle_t frames;

static SemaphoreHandle_t out_mutex;

// ---------------------------------------------------------------- helpers

static void put_hex(char *p, const uint8_t *data, size_t len)
{
    static const char H[] = "0123456789abcdef";
    for (size_t i = 0; i < len; i++)
    {
        *p++ = H[data[i] >> 4];
        *p++ = H[data[i] & 0x0F];
    }
    *p = '\0';
}

// A line of a version 1 frame is 64 bytes with its line end, a whole USB packet. The laptop then waits for more, and the line only
// arrived together with the next one. fsync() also sends the empty packet that ends the transfer
static void flush_line(void)
{
    fflush(stdout);
    fsync(fileno(stdout));
}

// One line per good frame, built in one buffer and written with one fwrite so
// two tasks never interleave mid-line (print_task prints, 'stats' too).
static void emit_line(const uint8_t *src, const uint8_t *frame, size_t len)
{
    char buf[96];
    char *p = buf;
    *p++    = 'T';
    *p++    = ' ';
    put_hex(p, src, 6);
    p += 12;
    *p++ = ' ';
    put_hex(p, frame, len - 2); // everything before the CRC
    p += 2 * (len - 2);
    *p++         = ' ';
    uint16_t crc = (uint16_t)(frame[len - 2] | (frame[len - 1] << 8)); // the frame's own CRC, little-endian
    p += sprintf(p, "%04x\n", crc);

    if (out_mutex != NULL)
        xSemaphoreTake(out_mutex, portMAX_DELAY);
    fwrite(buf, 1, (size_t)(p - buf), stdout);
    flush_line();
    if (out_mutex != NULL)
        xSemaphoreGive(out_mutex);
}

static void emit_info(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

static void emit_info(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    if (out_mutex != NULL)
        xSemaphoreTake(out_mutex, portMAX_DELAY);
    vprintf(fmt, ap);
    flush_line();
    if (out_mutex != NULL)
        xSemaphoreGive(out_mutex);
    va_end(ap);
}

static void emit_mac(const char *what, const uint8_t *mac)
{
    emit_info("# %s %02x:%02x:%02x:%02x:%02x:%02x\n", what, mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

// ---------------------------------------------------------------- ESP-NOW

static void on_recv(const esp_now_recv_info_t *info, const uint8_t *data, int len)
{
    if (len != TEL_FRAME_LEN && len != TEL_FRAME_LEN_V1)
    {
        d.rx_badlen++;
        return;
    }
    if (!tel_frame_valid(data, (size_t)len))
    {
        d.rx_badcrc++;
        return;
    }
    received_t r;
    memcpy(r.src, info->src_addr, sizeof(r.src));
    r.len = (uint8_t)len;
    memcpy(r.frame, data, (size_t)len);
    r.broadcast = (info->des_addr[0] & 1) != 0;
    if (xQueueSend(frames, &r, 0) != pdTRUE)
        d.rx_dropped++;
}

static void handle_frame(const received_t *r)
{
    const uint8_t *src = r->src;

    // Without a fixed sender ESP-NOW has no peer to decrypt for, so with a key set every frame that arrives is an open
    // one, also when it was sent to this address (TEL-08)
    if (d.have_lmk && d.filter != FILTER_FIXED)
    {
        if (d.rx_open++ % 50 == 0)
            emit_info("# ! frame refused: with a key the dongle needs the address of the craft too, type mac "
                      "aa:bb:cc:dd:ee:ff\n");
        return;
    }
    // ESP-NOW cannot encrypt a broadcast (B29). With a key set, an open frame can come from anyone
    if (d.have_lmk && r->broadcast)
    {
        if (d.rx_open++ % 50 == 0)
            emit_info("# ! open frame refused: a key is set here, but the sender does not encrypt (telemetry.key and "
                      "telemetry.dongle_mac on the craft)\n");
        return;
    }

    if (d.filter == FILTER_FIXED)
    {
        if (memcmp(src, d.filter_mac, 6) != 0)
        {
            d.rx_filtered++;
            return;
        }
    }
    else if (d.filter == FILTER_AUTO)
    {
        if (!d.first_sender_seen)
        {
            memcpy(d.first_sender, src, 6);
            d.first_sender_seen = true;
            emit_mac("locked onto sender", d.first_sender);
        }
        else if (memcmp(src, d.first_sender, 6) != 0)
        {
            d.rx_filtered++;
            return;
        }
    }
    else // FILTER_NONE
    {
        if (!d.first_sender_seen)
        {
            memcpy(d.first_sender, src, 6);
            d.first_sender_seen = true;
            emit_mac("first sender (filter none, all senders pass)", d.first_sender);
        }
    }

    d.rx_ok++;
    emit_line(src, r->frame, r->len);
}

static void print_task(void *arg)
{
    received_t r;
    while (1)
        if (xQueueReceive(frames, &r, portMAX_DELAY) == pdTRUE)
            handle_frame(&r);
}

// The sender peer: ESP-NOW decrypts an incoming frame only when the sender's
// MAC is a registered peer with the right lmk. Unencrypted frames need no peer
// at all, so in none/auto mode the list stays empty.
static void refresh_peer(void)
{
    if (!d.espnow_up)
        return;
    if (d.peer_up)
    {
        esp_now_del_peer(d.peer_mac); // not found any more: fine
        d.peer_up = false;
    }
    if (d.filter != FILTER_FIXED)
        return;
    esp_now_peer_info_t peer = { 0 };
    memcpy(peer.peer_addr, d.filter_mac, 6);
    memcpy(peer.lmk, d.lmk, sizeof(peer.lmk));
    peer.channel = 0; // the current interface channel
    peer.ifidx   = WIFI_IF_STA;
    peer.encrypt = d.have_lmk;
    if (esp_now_add_peer(&peer) != ESP_OK)
        emit_info("# ! could not register the sender peer\n");
    else
    {
        memcpy(d.peer_mac, d.filter_mac, 6); // the filter can change before this peer is removed
        d.peer_up = true;
    }
}

// ---------------------------------------------------------------- settings

static void apply_key(void)
{
    if (d.key[0] == '\0')
    {
        memset(d.lmk, 0, sizeof(d.lmk));
        d.have_lmk = false;
    }
    else
    {
        uint8_t digest[TEL_SHA256_LEN];
        tel_sha256((const uint8_t *)d.key, strlen(d.key), digest);
        memcpy(d.lmk, digest, sizeof(d.lmk));
        d.have_lmk = true;
    }
    refresh_peer();
}

static void nvs_save(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK)
        return;
    nvs_set_u8(h, "chan", d.channel);
    nvs_set_str(h, "key", d.key);
    nvs_set_u8(h, "fmode", (uint8_t)d.filter);
    if (d.filter == FILTER_FIXED)
        nvs_set_blob(h, "fmac", d.filter_mac, 6);
    else
        nvs_erase_key(h, "fmac");
    nvs_commit(h);
    nvs_close(h);
}

static void nvs_load(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &h) != ESP_OK)
        return; // nothing stored yet: keep the defaults
    uint8_t u8;
    if (nvs_get_u8(h, "chan", &u8) == ESP_OK && u8 >= 1 && u8 <= 13)
        d.channel = u8;
    size_t need = sizeof(d.key);
    if (nvs_get_str(h, "key", d.key, &need) == ESP_OK)
        d.key[sizeof(d.key) - 1] = '\0';
    if (nvs_get_u8(h, "fmode", &u8) == ESP_OK && u8 <= (uint8_t)FILTER_FIXED)
        d.filter = (filter_mode_t)u8;
    if (d.filter == FILTER_FIXED)
    {
        size_t len = sizeof(d.filter_mac);
        if (nvs_get_blob(h, "fmac", d.filter_mac, &len) != ESP_OK || len != 6)
        {
            emit_info("# ! stored sender filter said fixed but no address was there; using none\n");
            d.filter = FILTER_NONE;
        }
    }
    nvs_close(h);
}

// ---------------------------------------------------------------- commands

static void print_help(void)
{
    emit_info("# commands:\n");
    emit_info("#   help                        this text\n");
    emit_info("#   channel <1..13>               listen channel (the craft's telemetry.channel)\n");
    emit_info("#   key <text>                     telemetry key; 'key' alone clears it\n");
    emit_info("#   mac <aa:bb:cc:dd:ee:ff>      accept only this sender (needed with a key)\n");
    emit_info("#   mac auto                      lock onto the first sender seen\n");
    emit_info("#   mac none                       accept any sender (default)\n");
    emit_info("#   stats                          rx counters and settings\n");
    emit_info("# frames: T <mac12> <payload54> <crc4>, one line per good frame\n");
}

static void cmd_channel(const char *arg)
{
    int ch;
    char extra;
    if (sscanf(arg, "%d%c", &ch, &extra) != 1 || ch < 1 || ch > 13)
    {
        emit_info("# ? channel needs a number 1..13\n");
        return;
    }
    if (esp_wifi_set_channel((uint8_t)ch, WIFI_SECOND_CHAN_NONE) != ESP_OK)
    {
        emit_info("# ! could not move to channel %d\n", ch);
        return;
    }
    d.channel = (uint8_t)ch;
    nvs_save();
    emit_info("# ok, listening on channel %d\n", ch);
}

static void cmd_key(const char *arg)
{
    size_t n = strlen(arg);
    while (n > 0 && (arg[n - 1] == ' ' || arg[n - 1] == '\t'))
        n--;
    // arg is const here; the trim only matters for the length report
    if (n == 0)
    {
        d.key[0] = '\0';
        apply_key();
        nvs_save();
        emit_info("# ok, key cleared, telemetry unencrypted\n");
        return;
    }
    if (n > KEY_MAX_LEN)
    {
        emit_info("# ? key longer than %d characters, the craft would refuse it\n", KEY_MAX_LEN);
        return;
    }
    memcpy(d.key, arg, n);
    d.key[n] = '\0';
    apply_key();
    nvs_save();
    if (n < KEY_MIN_LEN)
        emit_info("# note: the craft wants a key of at least %d characters\n", KEY_MIN_LEN);
    emit_info("# ok, key set (%d characters), lmk derived\n", (int)n);
}

static bool parse_mac(const char *s, uint8_t out[6])
{
    if (strlen(s) != 17)
        return false;
    unsigned v;
    for (int i = 0; i < 6; i++)
    {
        if (sscanf(s + i * 3, "%02x", &v) != 1 || v > 0xFF)
            return false;
        if (i < 5 && s[i * 3 + 2] != ':')
            return false;
        out[i] = (uint8_t)v;
    }
    return true;
}

static void cmd_mac(const char *arg)
{
    if (strcmp(arg, "none") == 0)
    {
        d.filter            = FILTER_NONE;
        d.first_sender_seen = false;
    }
    else if (strcmp(arg, "auto") == 0)
    {
        d.filter            = FILTER_AUTO;
        d.first_sender_seen = false;
    }
    else
    {
        uint8_t mac[6];
        if (!parse_mac(arg, mac))
        {
            emit_info("# ? mac needs aa:bb:cc:dd:ee:ff, auto or none\n");
            return;
        }
        memcpy(d.filter_mac, mac, 6);
        d.filter            = FILTER_FIXED;
        d.first_sender_seen = false;
    }
    refresh_peer();
    nvs_save();
    if (d.filter == FILTER_FIXED)
        emit_mac("ok, sender filter fixed on", d.filter_mac);
    else
        emit_info("# ok, sender filter %s\n", d.filter == FILTER_AUTO ? "auto" : "none");
}

static void cmd_stats(void)
{
    emit_info("# rx ok %lu, bad length %lu, bad crc %lu, filtered %lu, dropped %lu, open refused %lu\n",
              (unsigned long)d.rx_ok,
              (unsigned long)d.rx_badlen,
              (unsigned long)d.rx_badcrc,
              (unsigned long)d.rx_filtered,
              (unsigned long)d.rx_dropped,
              (unsigned long)d.rx_open);
    emit_info("# channel %d, key %s, sender filter %s\n",
              d.channel,
              d.key[0] ? "set" : "none",
              d.filter == FILTER_FIXED  ? "fixed"
              : d.filter == FILTER_AUTO ? "auto"
                                        : "none");
    if (d.filter == FILTER_FIXED)
        emit_mac("fixed sender", d.filter_mac);
    if (d.first_sender_seen)
        emit_mac("first sender seen", d.first_sender);
}

static void handle_line(char *line)
{
    line[strcspn(line, "\r\n")] = '\0';
    char *cmd                   = line;
    while (*cmd == ' ')
        cmd++;
    if (*cmd == '\0')
        return;
    char *arg = cmd;
    while (*arg != '\0' && *arg != ' ')
        arg++;
    if (*arg != '\0')
    {
        *arg++ = '\0';
        while (*arg == ' ')
            arg++;
    }
    else
    {
        arg = "";
    }

    if (strcmp(cmd, "help") == 0)
        print_help();
    else if (strcmp(cmd, "channel") == 0)
        cmd_channel(arg);
    else if (strcmp(cmd, "key") == 0)
        cmd_key(arg);
    else if (strcmp(cmd, "mac") == 0)
        cmd_mac(arg);
    else if (strcmp(cmd, "stats") == 0)
        cmd_stats();
    else
        emit_info("# ? unknown command '%s', type help\n", cmd);
}

// ---------------------------------------------------------------- main

void app_main(void)
{
    d.channel = 1; // same default as the craft's telemetry.channel
    d.filter  = FILTER_NONE;

    out_mutex = xSemaphoreCreateMutex();
    if (out_mutex == NULL)
    {
        emit_info("# ! no mutex, lines may interleave\n");
    }

    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ESP_ERROR_CHECK(nvs_flash_init());
    }
    else
    {
        ESP_ERROR_CHECK(err);
    }
    nvs_load();
    apply_key(); // derives the lmk; the peer waits for esp_now_init below

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    wifi_init_config_t wcfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&wcfg));
    // The European rules, as the craft: channels 1 to 13 (TEL-11). In RAM, the settings of the dongle are its own
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_country_code("DE", false));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_channel(d.channel, WIFI_SECOND_CHAN_NONE));

    frames = xQueueCreate(QUEUE_FRAMES, sizeof(received_t));
    if (frames == NULL || xTaskCreate(print_task, "print", 4096, NULL, 5, NULL) != pdPASS)
        ESP_ERROR_CHECK(ESP_ERR_NO_MEM); // useless without it: restart

    ESP_ERROR_CHECK(esp_now_init());
    ESP_ERROR_CHECK(esp_now_register_recv_cb(on_recv));
    d.espnow_up = true;
    refresh_peer();

    emit_info("# BeanOS telemetry dongle, frame v%d\n", TEL_FRAME_VERSION);
    emit_info("# channel %d, key %s, sender filter %s\n",
              d.channel,
              d.key[0] ? "set" : "none",
              d.filter == FILTER_FIXED  ? "fixed"
              : d.filter == FILTER_AUTO ? "auto"
                                        : "none");
    emit_info("# type help for commands\n");

    // Character by character: the console returns what has been typed so far, which can be half a command
    char line[128];
    size_t used   = 0;
    bool too_long = false;
    for (;;)
    {
        int c = getchar();
        if (c == EOF)
        {
            clearerr(stdin);
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }
        if (c != '\n' && c != '\r')
        {
            if (used < sizeof(line) - 1)
                line[used++] = (char)c;
            else
                too_long = true;
            continue;
        }
        line[used] = '\0';
        if (too_long)
            emit_info("# ? line too long, nothing changed\n");
        else
            handle_line(line);
        used     = 0;
        too_long = false;
    }
}