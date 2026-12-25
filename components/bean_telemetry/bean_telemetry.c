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
// to PRELAUNCH (a disarm) sends one final frame carrying the DISARMED event bit, then the
// window closes and the interface channel is restored to what it was.
//
// Encryption (TEL-08, B29): lmk = SHA-256(telemetry.key)[0:16] with tel_sha256.c, the same
// file the dongle uses, so both sides derive the same key. ESP-NOW only encrypts unicast
// peers, so with a key set the frames go to telemetry.dongle_mac as an encrypted unicast
// peer. An empty key means unencrypted open broadcast; a key without a valid dongle MAC
// falls back to open broadcast and sets the CONFIG_WARNING flag, never a silently dead link.

#include "bean_telemetry.h"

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
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "tel_logic.h"
#include "tel_sha256.h"
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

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
    uint8_t saved_channel;
    bool saved_channel_valid;
    bool window_open;
    uint16_t seq;
    uint8_t prev_state; // flight state of the previous tick
    float prev_vz; // m/s of the previous tick, for the apogee crossing
    bool have_prev;
    uint16_t latch; // sticky event bits since the window opened
} tel_state_t;

static tel_state_t tel;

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

static void on_send(const esp_now_send_info_t *info, esp_now_send_status_t status)
{
    (void)info;
    if (status != ESP_NOW_SEND_SUCCESS)
        ESP_LOGD(TAG, "ESP-NOW send failed");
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
        ESP_LOGW(TAG, "could not add the %s peer", tel.encrypt ? "encrypted unicast" : "broadcast");
    else if (tel.encrypt)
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
    char key[sizeof(tel.key)] = { 0 };
    char mac[sizeof(tel.mac)] = { 0 };
    const cJSON *cfg          = config_store_get();
    const cJSON *node         = config_find(cfg, "telemetry.key");
    if (cJSON_IsString(node))
        snprintf(key, sizeof(key), "%s", node->valuestring);
    const cJSON *mnode = config_find(cfg, "telemetry.dongle_mac");
    if (cJSON_IsString(mnode))
        snprintf(mac, sizeof(mac), "%s", mnode->valuestring);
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

static void window_open(void)
{
    if (tel.window_open)
        return;
    uint8_t primary           = 0;
    wifi_second_chan_t second = WIFI_SECOND_CHAN_NONE;
    if (esp_wifi_get_channel(&primary, &second) == ESP_OK)
    {
        tel.saved_channel       = primary;
        tel.saved_channel_valid = true;
    }
    if (tel.channel > 0 && esp_wifi_set_channel(tel.channel, WIFI_SECOND_CHAN_NONE) != ESP_OK)
        ESP_LOGW(TAG, "could not move to telemetry channel %d", tel.channel);
    tel.window_open = true;
    tel.latch       = 0;
}

static void window_close(void)
{
    if (!tel.window_open)
        return;
    if (tel.saved_channel_valid)
        esp_wifi_set_channel(tel.saved_channel, WIFI_SECOND_CHAN_NONE);
    tel.window_open         = false;
    tel.saved_channel_valid = false;
    tel.latch               = 0;
}

static void tick(void)
{
    bean_flight_status_t st;
    bean_flight_get_status(&st);
    uint8_t state = (uint8_t)st.state;

    if (state != FLIGHT_STATE_PRELAUNCH)
        window_open();

    // Event bits. The state thresholds are monotonic in the enum order; the apogee crossing
    // adds the moment the velocity goes from climbing to not climbing, in case a frame was
    // missed or the task started mid-flight. DISARMED only on the way back to PRELAUNCH.
    uint16_t ev = 0;
    if (state >= FLIGHT_STATE_LAUNCH)
        ev |= TEL_EVENT_LAUNCH;
    if (state >= FLIGHT_STATE_DROGUE)
        ev |= TEL_EVENT_DROGUE | TEL_EVENT_APOGEE;
    if (state >= FLIGHT_STATE_MAIN)
        ev |= TEL_EVENT_MAIN;
    if (state >= FLIGHT_STATE_LANDED)
        ev |= TEL_EVENT_LANDED;
    if (state >= FLIGHT_STATE_LAUNCH && tel.have_prev && tel.prev_vz > 0.0f && st.velocity <= 0.0f)
        ev |= TEL_EVENT_APOGEE;
    if (tel.have_prev && tel.prev_state != FLIGHT_STATE_PRELAUNCH && state == FLIGHT_STATE_PRELAUNCH)
        ev |= TEL_EVENT_DISARMED;
    // Back-up fires (ACT-04): live config, the act functions can change between flights
    const cJSON *cfg = config_store_get();
    for (int i = 0; i < PYRO_CHANNELS; i++)
    {
        char path[20];
        snprintf(path, sizeof(path), "act.p%d.function", i);
        const cJSON *fn = config_find(cfg, path);
        if (cJSON_IsString(fn) && strcmp(fn->valuestring, "backup") == 0 &&
            bean_pyro_channel_state(i) == PYRO_STATE_FIRED)
            ev |= TEL_EVENT_BACKUP;
    }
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
    uint8_t ch = 0;
    for (int i = 0; i < PYRO_CHANNELS; i++)
        if (bean_pyro_channel_state(i) == PYRO_STATE_FIRED)
            ch |= (uint8_t)(TEL_CH_P0_FIRED << i);
    if (bean_servo_has_moved(0))
        ch |= TEL_CH_S0_MOVED;
    if (bean_servo_has_moved(1))
        ch |= TEL_CH_S1_MOVED;

    tel_frame_t f = { 0 };
    f.seq         = tel.seq++;
    f.tboot_ms    = (uint32_t)esp_log_timestamp();
    f.state       = state;
    f.flags       = flags;
    int mv        = bean_battery_get_voltage_mv();
    f.batt_mv     = (mv < 0) ? 0 : (mv > 65535 ? 65535 : (uint16_t)mv);
    f.height_dm   = clamp_i16(st.height * 10.0f);
    f.vz_dm_s     = clamp_i16(st.velocity * 10.0f);
    float mag     = sqrtf(st.accel[0] * st.accel[0] + st.accel[1] * st.accel[1] + st.accel[2] * st.accel[2]);
    f.accel_dm_s2 = clamp_u16(mag * 10.0f);
    f.tilt_deg    = (uint8_t)clamp_u16(st.tilt_deg > 255.0f ? 255.0f : st.tilt_deg);
    f.channels    = ch;
    f.events      = tel.latch;

    // Send window: frames flow while the window is open, plus the one DISARMED frame that
    // closes it. Once closed (state back to PRELAUNCH) nothing goes out until the next arm.
    bool send_now = tel.window_open || (ev & TEL_EVENT_DISARMED) != 0;
    if (send_now)
    {
        uint8_t frame[TEL_FRAME_LEN];
        tel_build_frame(&f, frame);
        if (tel.espnow_up && esp_now_send(tel.peer_addr, frame, TEL_FRAME_LEN) != ESP_OK)
            ESP_LOGD(TAG, "ESP-NOW send rejected");
    }

    tel.prev_state = state;
    tel.prev_vz    = st.velocity;
    tel.have_prev  = true;

    // The disarm frame went out: close the window and start over for the next flight
    if (state == FLIGHT_STATE_PRELAUNCH && (tel.latch & TEL_EVENT_DISARMED) != 0)
        window_close();
}

static void tel_task(void *arg)
{
    (void)arg;
    int failures = 0;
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
            }
            else if ((++failures % 100) == 1)
                ESP_LOGW(TAG, "ESP-NOW not up yet: %s", esp_err_to_name(err));
        }
        else
        {
            check_peer();
            tick();
        }
        vTaskDelay(pdMS_TO_TICKS(1000 / hz));
    }
}

bool bean_telemetry_enabled(void)
{
    const cJSON *node = config_find(config_store_get(), "telemetry.enabled");
    return cJSON_IsTrue(node);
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

    if (!bean_telemetry_enabled())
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
        return ESP_FAIL;
    }
    if (xTaskCreatePinnedToCore(tel_task, "telemetry", 4096, NULL, 3, NULL, 0) != pdPASS)
    {
        ESP_LOGE(TAG, "could not start the telemetry task");
        return ESP_FAIL;
    }
    return ESP_OK;
}