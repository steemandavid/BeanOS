// bean_telemetry.c — V6 telemetry transmitter (FSD 13.2): builds one frame per tick with
// tel_logic.c and broadcasts it over ESP-NOW while the flight is not in PRELAUNCH.
//
// Radio ownership: when bean_webui.enabled is false nobody else brings the radio up, so this
// task does it once (netif, wifi driver in STA mode, start). When the web UI is enabled the
// main loop's want-logic keeps the radio on (bean_telemetry_enabled()). Either way esp_now_init
// only runs once the WiFi driver has posted its first event: esp_now_init dereferences the
// driver, so calling it before the driver exists faults (this task can preempt app_main before
// bean_webui_init has run, which is exactly how the V6 boot loop happened).
//
// Send window: state != PRELAUNCH. Frames flow from ARMED through LANDED. The transition back
// to PRELAUNCH (a disarm) sends one final frame carrying the DISARMED event bit.
//
// Channel (B30): one radio cannot be on two channels. On the ground the access point runs on
// telemetry.channel too (bean_webui_wifi.c), so nothing has to change when the craft is armed.
// While the craft has joined another network, the frames follow the channel of that network. In
// flight the main loop switches the access point and that connection off. keep_channel() looks
// every second and moves to telemetry.channel as soon as nobody is connected any more.
//
// Interface: always the station side, so the sender address stays the same during the flight. The
// web UI keeps that side on in every WiFi mode when telemetry is on.
//
// Encryption (TEL-08, B29): lmk = SHA-256(telemetry.key)[0:16] with tel_sha256.c, the same
// file the dongle uses, so both sides derive the same key. ESP-NOW only encrypts unicast
// peers, so with a key set the frames go to telemetry.dongle_mac as an encrypted unicast
// peer. An empty key means unencrypted open broadcast; a key without a valid dongle MAC
// falls back to open broadcast and sets the CONFIG_WARNING flag, never a silently dead link.
//
// Control (B41): with a key and a dongle MAC the dongle can also ask something. Those frames go to tel_control.c.

#include "bean_telemetry.h"

#include "attitude.h"
#include "bean_bits.h"
#include "bean_battery.h"
#include "bean_context.h"
#include "bean_flight.h"
#include "bean_pyro.h"
#include "bean_servo.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_now.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "tel_control.h"
#include "tel_link.h"
#include "tel_logic.h"
#include "tel_sha256.h"
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#define TEL_CLOSING_FRAMES 3
#define TEL_PRIORITY       7 // above the recorder (6) and the web server (5), which both work long at arming and disarming

static const char *TAG            = "BEAN_TEL";
static const uint8_t BROADCAST[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };

typedef struct
{
    bean_context_t *ctx;
    bool webui_on; // the web UI owns the radio; do not bring it up here
    bool wifi_self; // this task brought the radio up
    bool espnow_up;
    char key[64]; // the telemetry.key the current peer was built with
    char mac[18]; // the telemetry.dongle_mac the current peer was built with, empty = none
    bool peer_applied; // tel.peer_addr is the peer in the ESP-NOW list
    uint8_t lmk[16];
    bool encrypt;
    uint8_t peer_addr[6]; // where tick() sends: broadcast, or the dongle MAC (B29)
    bool enc_warning; // key set without a valid dongle_mac: frames go out open (B29)
    uint8_t channel; // telemetry.channel, read once at startup (restart = true)
    bool enabled; // telemetry.enabled at startup (restart = true)
    bool window_open;
    int closing; // frames still to send after a disarm
    uint16_t seq;
    int prev_state; // flight state of the previous tick, -1 before the first one
    uint16_t latch; // sticky event bits since the window opened
    int rejected; // frames in a row that ESP-NOW did not take
    int64_t channel_check_ms, warned_ms;
} tel_state_t;

static tel_state_t tel = { .prev_state = -1 };

// For the status on the web page. Written by the telemetry task and the ESP-NOW callback
static volatile uint8_t other_channel; // sending here instead of on telemetry.channel, 0 = on the right one
static volatile bool send_failing;
static volatile bool sending; // the window is open. Closed: nothing is known about the dongle (TEL-17)
static volatile int unanswered; // encrypted frames in a row that the dongle did not confirm

_Static_assert(TEL_STATE_LAUNCH == (int)FLIGHT_STATE_LAUNCH && TEL_STATE_DESCENT == (int)FLIGHT_STATE_DESCENT &&
                 TEL_STATE_LANDED == (int)FLIGHT_STATE_LANDED,
               "the flight states over the air");

// Set by the first WIFI_EVENT: proves the WiFi driver is initialized and started, so
// esp_now_init may run. Written from the event loop task, read by tel_task.
static volatile bool wifi_driver_up = false;

static void on_wifi_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    (void)base;
    (void)id;
    (void)data;
    wifi_driver_up = true;
}

// Two tasks send: the telemetry, which never waits, and the control, which wants to know if a part arrived. The callback
// does not say for which frame it is, but it comes in the order of sending: this list remembers whose turn it is
#define ON_THE_WAY 16
static SemaphoreHandle_t send_lock, control_sent;
static portMUX_TYPE way_lock = portMUX_INITIALIZER_UNLOCKED;
static bool way_control[ON_THE_WAY];
static unsigned way_first, way_count;
static volatile bool control_ok;

static esp_err_t send_frame(const uint8_t *to, const uint8_t *data, size_t len, bool control)
{
    if (xSemaphoreTake(send_lock, pdMS_TO_TICKS(50)) != pdTRUE)
        return ESP_ERR_TIMEOUT;
    taskENTER_CRITICAL(&way_lock);
    if (way_count == ON_THE_WAY)
        way_count = 0; // callbacks were lost, at a restart of the radio
    way_control[(way_first + way_count++) % ON_THE_WAY] = control;
    taskEXIT_CRITICAL(&way_lock);
    esp_err_t err = esp_now_send(to, data, len);
    if (err != ESP_OK)
    {
        taskENTER_CRITICAL(&way_lock);
        if (way_count > 0)
            way_count--;
        taskEXIT_CRITICAL(&way_lock);
    }
    xSemaphoreGive(send_lock);
    return err;
}

bool tel_send_confirmed(const uint8_t *data, size_t len)
{
    if (!tel.peer_applied || !tel.encrypt)
        return false;
    xSemaphoreTake(control_sent, 0);
    if (send_frame(tel.peer_addr, data, len, true) != ESP_OK)
        return false;
    if (xSemaphoreTake(control_sent, pdMS_TO_TICKS(300)) == pdTRUE)
        return control_ok;
    taskENTER_CRITICAL(&way_lock);
    way_count = 0;
    taskEXIT_CRITICAL(&way_lock);
    return false;
}

// Only of the dongle, and only when the link has a key
static void on_receive(const esp_now_recv_info_t *info, const uint8_t *data, int len)
{
    if (len > 0 && tel.encrypt && memcmp(info->src_addr, tel.peer_addr, sizeof(tel.peer_addr)) == 0)
        tel_control_received(data, (size_t)len);
}

static void on_send(const esp_now_send_info_t *info, esp_now_send_status_t status)
{
    (void)info;
    bool control = false;
    taskENTER_CRITICAL(&way_lock);
    if (way_count > 0)
    {
        control   = way_control[way_first];
        way_first = (way_first + 1) % ON_THE_WAY;
        way_count--;
    }
    taskEXIT_CRITICAL(&way_lock);
    if (control)
    {
        control_ok = status == ESP_NOW_SEND_SUCCESS;
        xSemaphoreGive(control_sent);
    }
    // Only an addressed frame is confirmed, so this says something about the dongle, not about a broadcast
    if (status == ESP_NOW_SEND_SUCCESS || !sending)
        unanswered = 0;
    else if (unanswered < 1000)
        unanswered++;
}

static int16_t clamp_i16(float v)
{
    if (!isfinite(v))
        return 0;
    float x = lroundf(v);
    if (x < -32768.0f)
        return -32768;
    if (x > 32767.0f)
        return 32767;
    return (int16_t)x;
}

static uint16_t clamp_u16(float v)
{
    if (!isfinite(v) || v <= 0.0f)
        return 0;
    if (v > 65535.0f)
        return 65535.0f;
    return (uint16_t)lroundf(v);
}

// Only when the web UI is disabled: bring the radio up once, in STA mode, no network needed
static esp_err_t radio_up_self(void)
{
    esp_err_t err = esp_netif_init();
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "netif init failed: %s", esp_err_to_name(err));
        return err;
    }
    wifi_init_config_t init_cfg = WIFI_INIT_CONFIG_DEFAULT();
    err                         = esp_wifi_init(&init_cfg);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "wifi init failed: %s", esp_err_to_name(err));
        return err;
    }
    esp_wifi_set_storage(WIFI_STORAGE_RAM); // no network from an older configuration
    esp_wifi_set_country_code("DE", false); // the European rules: channels 1 to 13 (TEL-11)
    err = esp_wifi_set_mode(WIFI_MODE_STA);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "wifi set mode failed: %s", esp_err_to_name(err));
        return err;
    }
    err = esp_wifi_start();
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "wifi start failed: %s", esp_err_to_name(err));
        return err;
    }
    ESP_LOGI(TAG, "radio up (telemetry-only, STA mode)");
    return ESP_OK;
}

static void warn(const char *text)
{
    int64_t now = esp_timer_get_time() / 1000;
    if (tel.warned_ms == 0 || now - tel.warned_ms > 10000)
    {
        tel.warned_ms = now;
        ESP_LOGW(TAG, "%s", text);
    }
}

// The peer for the current key and MAC: encrypt when the key is set, lmk = SHA-256(key)[0:16],
// address = tel.peer_addr (the dongle MAC with a key, broadcast without, B29)
static void apply_peer(void)
{
    esp_now_peer_info_t peer = { 0 };
    memcpy(peer.peer_addr, tel.peer_addr, sizeof(peer.peer_addr));
    memcpy(peer.lmk, tel.lmk, sizeof(tel.lmk));
    peer.channel = 0; // the current interface channel
    peer.ifidx   = WIFI_IF_STA;
    peer.encrypt = tel.encrypt;
    if (esp_now_add_peer(&peer) != ESP_OK)
    {
        warn("could not add the ESP-NOW peer");
        return; // check_peer() tries again at the next tick
    }
    if (peer.encrypt)
        ESP_LOGI(TAG,
                 "encrypted unicast peer %02X:%02X:%02X:%02X:%02X:%02X",
                 tel.peer_addr[0],
                 tel.peer_addr[1],
                 tel.peer_addr[2],
                 tel.peer_addr[3],
                 tel.peer_addr[4],
                 tel.peer_addr[5]);
    tel.peer_applied = true;
}

// telemetry.key or telemetry.dongle_mac changed (or ESP-NOW came up): rebuild the peer (B29).
// ESP-NOW only encrypts unicast peers, so a key without a valid dongle MAC falls back to open
// broadcast frames with the CONFIG_WARNING flag, never a silently dead link. Key changes are
// restart = true settings, so in practice this happens once per boot; the check keeps a debug
// build honest.
static void check_peer(void)
{
    config_live_t live = config_store_live();
    const char *key = live.tel_key, *mac = live.tel_mac;
    if (strcmp(key, tel.key) == 0 && strcmp(mac, tel.mac) == 0 && (!tel.espnow_up || tel.peer_applied))
        return;
    uint8_t old_addr[6];
    memcpy(old_addr, tel.peer_addr, sizeof(old_addr));
    bool had_old = tel.peer_applied;
    snprintf(tel.key, sizeof(tel.key), "%s", key);
    snprintf(tel.mac, sizeof(tel.mac), "%s", mac);
    if (tel.key[0] == '\0')
    {
        // No key: open broadcast frames, anyone in range can read them
        memset(tel.lmk, 0, sizeof(tel.lmk));
        tel.encrypt     = false;
        tel.enc_warning = false;
        memcpy(tel.peer_addr, BROADCAST, sizeof(tel.peer_addr));
    }
    else
    {
        uint8_t digest[TEL_SHA256_LEN];
        tel_sha256((const uint8_t *)tel.key, strlen(tel.key), digest);
        memcpy(tel.lmk, digest, sizeof(tel.lmk));
        tel.encrypt = true;
        if (tel_mac_parse(tel.mac, tel.peer_addr))
        {
            tel.enc_warning = false; // B29: encrypted unicast peer to the dongle
        }
        else
        {
            // Key set without a valid telemetry.dongle_mac: ESP-NOW cannot encrypt broadcast,
            // so the frames go out open and the CONFIG_WARNING flag says so (TEL-08, B29)
            memcpy(tel.peer_addr, BROADCAST, sizeof(tel.peer_addr));
            tel.encrypt = false; // ESP-NOW refuses an encrypted broadcast peer
            if (!tel.enc_warning)
                ESP_LOGW(TAG, "telemetry.key set without a valid telemetry.dongle_mac: frames go out unencrypted");
            tel.enc_warning = true;
        }
    }
    tel.peer_applied = false;
    if (tel.espnow_up)
    {
        if (had_old && memcmp(old_addr, tel.peer_addr, sizeof(old_addr)) != 0)
            esp_now_del_peer(old_addr); // the address moved: drop the old peer first
        esp_now_del_peer(tel.peer_addr); // not found on the first pass: fine
        apply_peer();
    }
}

// B30. Tried until it succeeds: right after the access point is switched off it can still fail
static void keep_channel(void)
{
    int64_t now = esp_timer_get_time() / 1000;
    if (now - tel.channel_check_ms < 1000)
        return;
    tel.channel_check_ms = now;
    wifi_ps_type_t saving;
    if (tel.encrypt && esp_wifi_get_ps(&saving) == ESP_OK && saving != WIFI_PS_NONE)
        esp_wifi_set_ps(WIFI_PS_NONE); // a radio that sleeps in between misses what the dongle asks (B41)
    uint8_t primary           = 0;
    wifi_second_chan_t second = WIFI_SECOND_CHAN_NONE;
    if (esp_wifi_get_channel(&primary, &second) != ESP_OK)
        return;
    if (primary != tel.channel)
    {
        // ESP-IDF does not allow it with a phone on the access point, or while joined to a network
        wifi_ap_record_t network;
        wifi_sta_list_t phones = { 0 };
        wifi_mode_t mode       = WIFI_MODE_NULL;
        esp_wifi_get_mode(&mode);
        bool joined = esp_wifi_sta_get_ap_info(&network) == ESP_OK;
        bool phone  = mode == WIFI_MODE_APSTA && esp_wifi_ap_get_sta_list(&phones) == ESP_OK && phones.num > 0;
        if (!joined && !phone && esp_wifi_set_channel(tel.channel, WIFI_SECOND_CHAN_NONE) == ESP_OK)
            esp_wifi_get_channel(&primary, &second);
    }
    other_channel = primary != tel.channel ? primary : 0;
    if (other_channel != 0)
        warn("not on the telemetry channel yet: another WiFi connection is in use");
}

static void tick(void)
{
    bean_flight_status_t st;
    bean_flight_get_status(&st);
    uint8_t state = (uint8_t)st.state;

    if (state != FLIGHT_STATE_PRELAUNCH && (!tel.window_open || tel.closing > 0))
    {
        tel.window_open = true;
        tel.closing     = 0;
        tel.latch       = 0;
    }

    config_live_t live = config_store_live(); // the functions of the channels can change between flights
    uint8_t fired      = 0;
    for (int i = 0; i < PYRO_CHANNELS; i++)
        if (bean_pyro_channel_state(i) == PYRO_STATE_FIRED)
            fired |= (uint8_t)(1u << i);
    tel_moment_t moment = { .previous = tel.prev_state,
                            .state    = state,
                            .fired    = fired,
                            .drogue   = live.drogue_channels,
                            .main     = live.main_channels,
                            .backup   = live.backup_channels };
    uint16_t ev         = tel_events(&moment);
    tel.latch |= ev;

    // Flags
    uint8_t flags = 0;
    if (state >= FLIGHT_STATE_ARMED && state <= FLIGHT_STATE_MAIN)
        flags |= TEL_FLAG_ARMED;
    if (bean_battery_is_usb_powered())
        flags |= TEL_FLAG_USB_POWER;
    if (tel.ctx != NULL && (xEventGroupGetBits(tel.ctx->system_event_group) & BEAN_SYSTEM_BATTERY_CHARGING) != 0)
        flags |= TEL_FLAG_CHARGING;
    if (st.problems & (BEAN_FAULT_IMU | BEAN_FAULT_BARO))
        flags |= TEL_FLAG_SENSOR_FAULT;
    if (st.problems & BEAN_FAULT_STORAGE)
        flags |= TEL_FLAG_STORAGE_FAULT;
    if (config_store_needs_review() || tel.enc_warning)
        flags |= TEL_FLAG_CONFIG_WARNING;

    // Channel map
    uint8_t ch = fired; // TEL_CH_P0_FIRED to TEL_CH_P3_FIRED are bits 0 to 3
    if (bean_servo_has_moved(0))
        ch |= TEL_CH_S0_MOVED;
    if (bean_servo_has_moved(1))
        ch |= TEL_CH_S1_MOVED;

    tel_frame_t f = { 0 };
    f.seq         = tel.seq;
    f.tboot_ms    = (uint32_t)(esp_timer_get_time() / 1000);
    f.state       = state;
    f.flags       = flags;
    int mv        = bean_battery_get_voltage_mv();
    f.batt_mv     = (mv < 0) ? 0 : (mv > 65535 ? 65535 : (uint16_t)mv);
    f.height_dm   = clamp_i16(st.height * 10.0f);
    f.vz_dm_s     = clamp_i16(st.velocity * 10.0f);
    float mag     = sqrtf(st.accel[0] * st.accel[0] + st.accel[1] * st.accel[1] + st.accel[2] * st.accel[2]);
    f.accel_dm_s2 = clamp_u16(mag * 10.0f);
    f.tilt_deg    = (uint8_t)clamp_u16(st.tilt_deg > 255.0f ? 255.0f : st.tilt_deg);
    if (st.attitude_known)
    {
        f.flags |= TEL_FLAG_ATTITUDE;
        tel_pack_turn(st.attitude, f.turn);
        // The same tilt as that orientation, so the page never shows two
        if (state >= FLIGHT_STATE_DESCENT)
            f.tilt_deg = (uint8_t)clamp_u16(attitude_tilt_deg(st.attitude));
    }
    f.channels         = ch;
    bean_sound_t sound = bean_flight_sound();
    f.events           = tel.latch | tel_sound(sound.id, sound.at_ms, f.tboot_ms);

    // Send window: frames flow while the window is open. A disarm closes it after a few more frames: nothing repeats
    // the DISARMED event later, and one frame can get lost. Then nothing goes out until the next arm.
    if (ev & TEL_EVENT_DISARMED)
        tel.closing = TEL_CLOSING_FRAMES;
    if (tel.window_open)
    {
        uint8_t frame[TEL_FRAME_LEN];
        tel_build_frame(&f, frame);
        esp_err_t err = send_frame(tel.peer_addr, frame, TEL_FRAME_LEN, false);
        tel.seq++; // only frames that are sent: a hole is a lost frame (TEL-03)
        tel.rejected = err == ESP_OK ? 0 : tel.rejected + 1;
        send_failing = tel.rejected >= 3;
        if (send_failing)
        {
            char text[64];
            snprintf(text, sizeof(text), "frames are not sent: %s", esp_err_to_name(err));
            warn(text);
        }
    }

    tel.prev_state = state;
    if (state == FLIGHT_STATE_PRELAUNCH && (tel.closing == 0 || --tel.closing == 0))
    {
        tel.window_open = false;
        tel.rejected    = 0;
        send_failing    = false;
        unanswered      = 0;
    }
    sending = tel.window_open;
}

static void tel_task(void *arg)
{
    (void)arg;
    int failures    = 0;
    TickType_t last = xTaskGetTickCount();
    while (1)
    {
        int hz = config_store_live().tel_hz;
        if (hz < 1)
            hz = 1;
        if (hz > 10)
            hz = 10;

        if (!tel.espnow_up)
        {
            if (!tel.webui_on && !tel.wifi_self)
            {
                if (radio_up_self() != ESP_OK)
                {
                    if ((++failures % 100) == 1)
                        ESP_LOGW(TAG, "radio not up yet, retrying");
                    vTaskDelay(pdMS_TO_TICKS(1000 / hz));
                    continue;
                }
                tel.wifi_self = true;
            }
            // esp_now_init dereferences the WiFi driver: it may only run once the driver is
            // actually up. The first WIFI_EVENT is the signal, whoever brought the radio up.
            if (!wifi_driver_up)
            {
                if ((++failures % 100) == 1)
                    ESP_LOGW(TAG, "WiFi driver not up yet, waiting");
                vTaskDelay(pdMS_TO_TICKS(1000 / hz));
                continue;
            }
            esp_err_t err = esp_now_init();
            if (err == ESP_OK)
            {
                tel.espnow_up = true;
                esp_now_register_send_cb(on_send);
                check_peer();
                ESP_LOGI(TAG, "ESP-NOW up, broadcasting on channel %d", tel.channel);
                if (tel.encrypt && tel_control_start(tel.key) == ESP_OK)
                    esp_now_register_recv_cb(on_receive);
            }
            else if ((++failures % 100) == 1)
                ESP_LOGW(TAG, "ESP-NOW not up yet: %s", esp_err_to_name(err));
        }
        else
        {
            check_peer();
            keep_channel();
            tick();
        }
        // A fixed rhythm. After a long wait the missed frames are not sent all at once
        const TickType_t period = pdMS_TO_TICKS(1000 / hz);
        if (xTaskDelayUntil(&last, period) == pdFALSE)
            last = xTaskGetTickCount();
    }
}

bool bean_telemetry_enabled(void)
{
    return tel.enabled;
}

void bean_telemetry_problem(char *text, size_t size)
{
    text[0] = '\0';
    if (!tel.enabled)
        return;
    if (!tel.espnow_up)
        snprintf(text, size, "telemetry: the radio does not work yet");
    else if (send_failing)
        snprintf(text, size, "telemetry: the frames are not sent");
    else if (other_channel != 0)
        snprintf(text, size, "telemetry: on channel %d, not %d, because of a WiFi network", other_channel, tel.channel);
    else if (tel.encrypt && sending && unanswered >= 20)
        snprintf(text, size, "telemetry: no answer from the dongle");
    else if (tel.enc_warning)
        snprintf(text, size, "telemetry: not encrypted, a key needs telemetry.dongle_mac too");
}

esp_err_t bean_telemetry_init(bean_context_t *ctx)
{
    tel.ctx = ctx;

    // Does the web UI own the radio? Same read as bean_webui_init: it starts the driver only
    // when the bean_webui node exists and enabled is not false
    const cJSON *config  = config_store_get();
    const cJSON *webui   = config ? cJSON_GetObjectItem(config, "bean_webui") : NULL;
    const cJSON *enabled = webui ? cJSON_GetObjectItem(webui, "enabled") : NULL;
    tel.webui_on         = (webui != NULL) && !(cJSON_IsBool(enabled) && !cJSON_IsTrue(enabled));

    const cJSON *channel = config_find(config, "telemetry.channel");
    tel.channel          = cJSON_IsNumber(channel) ? channel->valueint : 1;
    if (tel.channel < 1 || tel.channel > 13)
        tel.channel = 1;

    // The web server does not run yet, so nobody replaces the settings during this
    tel.enabled = cJSON_IsTrue(config_find(config, "telemetry.enabled"));
    if (!tel.enabled)
    {
        ESP_LOGI(TAG, "telemetry disabled by configuration");
        return ESP_OK;
    }
    // Watch the WiFi events before anything can start the driver: the first event is the signal
    // that esp_now_init may run. app_main creates the default event loop before calling this,
    // so the registration always lands before bean_webui_init can bring the radio up.
    if (esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, on_wifi_event, NULL) != ESP_OK)
    {
        ESP_LOGE(TAG, "could not register the WiFi event handler");
        tel.enabled = false; // the radio follows the flight as without telemetry
        return ESP_FAIL;
    }
    send_lock    = xSemaphoreCreateMutex();
    control_sent = xSemaphoreCreateBinary();
    if (send_lock == NULL || control_sent == NULL)
    {
        tel.enabled = false;
        return ESP_ERR_NO_MEM;
    }
    if (xTaskCreatePinnedToCore(tel_task, "telemetry", 4096, NULL, TEL_PRIORITY, NULL, 0) != pdPASS)
    {
        ESP_LOGE(TAG, "could not start the telemetry task");
        tel.enabled = false;
        return ESP_FAIL;
    }
    return ESP_OK;
}