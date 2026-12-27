#include <string.h>
#include "bean_webui_wifi.h"
#include "esp_check.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "mdns.h"

// In "sta" mode: failed join attempts before the fallback AP is started
#define WEBUI_STA_FALLBACK_RETRIES 5
// In "apsta" mode: reconnect attempts before giving up on STA (AP keeps running)
#define WEBUI_STA_MAX_RETRIES 10
// First this many attempts only on the telemetry channel, when the network has more than one access point (B30)
#define WEBUI_STA_CHANNEL_TRIES 5

// Without a country the driver allows an access point on channels 1 to 11 only. The European rules are 1 to 13 and at most
// 20 dBm (TEL-11), the same in every country of the EU
#define WEBUI_COUNTRY "DE"
// When the driver refuses the settings of the access point: every country allows this one
#define WEBUI_AP_SAFE_CHANNEL 6

static const char *TAG = "BEAN_WEBUI_WIFI";

typedef enum
{
    WEBUI_WIFI_MODE_AP, // access point only
    WEBUI_WIFI_MODE_APSTA, // AP always on + join configured network
    WEBUI_WIFI_MODE_STA, // join configured network; fallback AP if it fails
} webui_wifi_mode_t;

static webui_wifi_mode_t wifi_mode = WEBUI_WIFI_MODE_APSTA;
static wifi_config_t ap_config, sta_config; // kept for a later start and for the "sta" fallback path
static int sta_retries          = 0;
static int channel_tries        = 0; // attempts left on the telemetry channel only
static int telemetry_on         = 0; // the telemetry channel, 0 without telemetry
static bool scanning            = false; // our own scan, for join()
static bool ap_fallback_started = false;
static volatile bool quiet      = false; // no connecting: WiFi is off, or in flight only the telemetry uses it
static bool running             = false; // esp_wifi_start was done
static bool telemetry           = false; // the ESP-NOW frames use the station side, so that side is always on
static char hostname[32];

// What the start already did, so that a repeated start continues where it failed (n1)
static bool netifs_created = false;
static bool driver_ready   = false;
static bool handlers_ready = false;
static bool configured     = false; // from here on bean_webui_wifi_start is enough

static const char *cfg_str(const cJSON *obj, const char *key, const char *fallback)
{
    const cJSON *item = cJSON_GetObjectItem(obj, key);
    return cJSON_IsString(item) ? item->valuestring : fallback;
}

static int cfg_int(const cJSON *obj, const char *key, int fallback)
{
    const cJSON *item = cJSON_GetObjectItem(obj, key);
    return cJSON_IsNumber(item) ? (int)cJSON_GetNumberValue(item) : fallback;
}

// Without the access point nobody can reach the device any more, so a refused channel must not stop it
static esp_err_t set_ap_config(void)
{
    esp_err_t err = esp_wifi_set_config(WIFI_IF_AP, &ap_config);
    if (err == ESP_OK || ap_config.ap.channel == WEBUI_AP_SAFE_CHANNEL)
        return err;
    ESP_LOGE(TAG,
             "Access point refused on channel %d (%s), using %d",
             ap_config.ap.channel,
             esp_err_to_name(err),
             WEBUI_AP_SAFE_CHANNEL);
    ap_config.ap.channel = WEBUI_AP_SAFE_CHANNEL;
    return esp_wifi_set_config(WIFI_IF_AP, &ap_config);
}

// The configured network is unreachable: bring up the AP so the device
// stays accessible in the field
static void start_ap_fallback(void)
{
    if (ap_fallback_started)
        return;
    ap_fallback_started = true;
    ESP_LOGW(TAG, "Configured network not found, starting fallback access point \"%.32s\"", (char *)ap_config.ap.ssid);
    if (esp_wifi_set_mode(WIFI_MODE_APSTA) != ESP_OK || set_ap_config() != ESP_OK)
        ESP_LOGE(TAG, "Failed to start fallback access point");
}

static void connect_now(void)
{
    if (esp_wifi_set_config(WIFI_IF_STA, &sta_config) != ESP_OK)
        ESP_LOGW(TAG, "STA config invalid");
    esp_wifi_connect();
}

// One radio cannot be on two channels: an access point on another channel stops the telemetry (B30). So the ones on the
// telemetry channel come first (join_found), and only when that does not work any channel is good enough
static void join(void)
{
    sta_config.sta.bssid_set = false;
    if (channel_tries > 0)
    {
        uint8_t ssid[sizeof(sta_config.sta.ssid) + 1] = { 0 }; // 32 bytes has no end mark
        memcpy(ssid, sta_config.sta.ssid, sizeof(sta_config.sta.ssid));
        const wifi_scan_config_t scan = { .ssid = ssid, .channel = telemetry_on };
        scanning                      = true;
        if (esp_wifi_scan_start(&scan, false) == ESP_OK)
            return;
        scanning      = false;
        channel_tries = 0;
    }
    connect_now();
}

// An attempt on the telemetry channel did not work. They are not counted in sta_retries
static void next_channel_try(void)
{
    if (--channel_tries == 0)
        ESP_LOGW(TAG, "Network not joined on telemetry channel %d, trying all channels", telemetry_on);
    join();
}

static void join_found(void)
{
    wifi_ap_record_t best;
    uint16_t count = 1; // the strongest is the first
    bool found     = esp_wifi_scan_get_ap_records(&count, &best) == ESP_OK && count > 0;
    esp_wifi_clear_ap_list();
    if (quiet)
        return;
    if (!found || best.primary != telemetry_on)
    {
        next_channel_try();
        return;
    }
    memcpy(sta_config.sta.bssid, best.bssid, sizeof(sta_config.sta.bssid));
    sta_config.sta.bssid_set = true;
    connect_now();
}

static void wifi_event_handler(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data)
{
    if (event_base == WIFI_EVENT)
    {
        switch (event_id)
        {
        case WIFI_EVENT_STA_START:
            if (!quiet && wifi_mode != WEBUI_WIFI_MODE_AP)
                join();
            break;
        case WIFI_EVENT_STA_DISCONNECTED:
            if (quiet || wifi_mode == WEBUI_WIFI_MODE_AP)
                break;
            if (channel_tries > 0)
            { // not counted: the attempts on all channels still have to come
                next_channel_try();
                break;
            }
            sta_retries++;
            if (wifi_mode == WEBUI_WIFI_MODE_STA && sta_retries >= WEBUI_STA_FALLBACK_RETRIES)
                start_ap_fallback(); // keeps retrying STA below, AP now covers access
            if (sta_retries < WEBUI_STA_MAX_RETRIES)
            {
                ESP_LOGW(TAG, "STA disconnected, reconnect attempt %d/%d", sta_retries, WEBUI_STA_MAX_RETRIES);
                join();
            }
            else
            {
                ESP_LOGW(TAG, "STA gave up after %d attempts, continuing AP-only", WEBUI_STA_MAX_RETRIES);
                if (wifi_mode == WEBUI_WIFI_MODE_STA)
                    start_ap_fallback();
            }
            break;
        case WIFI_EVENT_SCAN_DONE:
            if (scanning)
            {
                scanning = false;
                join_found();
            }
            break;
        case WIFI_EVENT_AP_STACONNECTED:
            ESP_LOGI(TAG, "Client joined the access point");
            break;
        default:
            break;
        }
    }
    else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP)
    {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
        sta_retries              = 0;
        channel_tries            = telemetry_on > 0 ? WEBUI_STA_CHANNEL_TRIES : 0; // for after a lost connection
        ESP_LOGI(TAG, "STA got IP: " IPSTR, IP2STR(&event->ip_info.ip));
    }
}

static esp_err_t mdns_start(void)
{
    mdns_free(); // after a start that failed halfway it can still run
    ESP_RETURN_ON_ERROR(mdns_init(), TAG, "mDNS init failed");
    ESP_RETURN_ON_ERROR(mdns_hostname_set(hostname), TAG, "mDNS hostname failed");
    mdns_instance_name_set("Skybean flight logger");
    ESP_RETURN_ON_ERROR(mdns_service_add(NULL, "_http", "_tcp", 80, NULL, 0), TAG, "mDNS service failed");
    ESP_LOGI(TAG, "mDNS responder started: http://%s.local", hostname);
    return ESP_OK;
}

static webui_wifi_mode_t parse_mode(const cJSON *wifi_cfg, const char *sta_ssid)
{
    const char *mode = cfg_str(wifi_cfg, "mode", "apsta");
    webui_wifi_mode_t parsed;
    if (strcmp(mode, "ap") == 0)
        parsed = WEBUI_WIFI_MODE_AP;
    else if (strcmp(mode, "sta") == 0)
        parsed = WEBUI_WIFI_MODE_STA;
    else if (strcmp(mode, "apsta") == 0)
        parsed = WEBUI_WIFI_MODE_APSTA;
    else
    {
        ESP_LOGW(TAG, "Unknown wifi mode \"%s\", using apsta", mode);
        parsed = WEBUI_WIFI_MODE_APSTA;
    }

    if (parsed != WEBUI_WIFI_MODE_AP && strlen(sta_ssid) == 0)
    {
        ESP_LOGW(TAG, "wifi mode \"%s\" needs a station SSID, falling back to AP-only", mode);
        parsed = WEBUI_WIFI_MODE_AP;
    }
    return parsed;
}

// telemetry_channel: 0 without telemetry
static void build_ap_config(const cJSON *ap_cfg, int telemetry_channel)
{
    // B30: one radio cannot be on two channels, and with a phone connected the channel cannot change any more. So the
    // access point starts on the telemetry channel, and arming with a phone does not stop the frames
    int channel = cfg_int(ap_cfg, "channel", 6);
    if (telemetry_channel > 0 && channel != telemetry_channel)
    {
        ESP_LOGW(TAG, "Access point on telemetry channel %d instead of %d", telemetry_channel, channel);
        channel = telemetry_channel;
    }
    ap_config = (wifi_config_t){
        .ap = { .channel        = channel,
                .max_connection = cfg_int(ap_cfg, "max_connections", 2),
                .authmode       = WIFI_AUTH_WPA2_PSK },
    };
    const char *ap_ssid = cfg_str(ap_cfg, "ssid", "");
    if (strlen(ap_ssid) == 0)
    {
        uint8_t mac[6];
        esp_read_mac(mac, ESP_MAC_WIFI_SOFTAP);
        snprintf((char *)ap_config.ap.ssid, sizeof(ap_config.ap.ssid), "Skybean-%02X%02X", mac[4], mac[5]);
    }
    else
    {
        memcpy(ap_config.ap.ssid, ap_ssid, strnlen(ap_ssid, sizeof(ap_config.ap.ssid)));
    }
    ap_config.ap.ssid_len = strnlen((char *)ap_config.ap.ssid, sizeof(ap_config.ap.ssid)); // 32 bytes has no end mark

    const char *ap_password = cfg_str(ap_cfg, "password", "");
    if (strlen(ap_password) < 8)
    {
        ESP_LOGW(TAG, "AP password shorter than 8 characters, the access point will be OPEN");
        ap_config.ap.authmode = WIFI_AUTH_OPEN;
    }
    else
    {
        strlcpy((char *)ap_config.ap.password, ap_password, sizeof(ap_config.ap.password));
    }
}

esp_err_t bean_webui_wifi_init(const cJSON *webui_cfg, int telemetry_channel)
{
    telemetry             = telemetry_channel > 0;
    telemetry_on          = telemetry_channel;
    const cJSON *wifi_cfg = cJSON_GetObjectItem(webui_cfg, "wifi");
    const cJSON *sta_cfg  = cJSON_GetObjectItem(wifi_cfg, "sta");
    const char *sta_ssid  = cfg_str(sta_cfg, "ssid", "");

    wifi_mode = parse_mode(wifi_cfg, sta_ssid);
    build_ap_config(cJSON_GetObjectItem(wifi_cfg, "ap"), telemetry_channel);

    strlcpy(hostname, cfg_str(webui_cfg, "mdns_hostname", "skybean"), sizeof(hostname));

    ESP_RETURN_ON_ERROR(esp_netif_init(), TAG, "netif init failed");
    if (!netifs_created)
    {
        // Create both netifs regardless of mode so the "sta" fallback AP can start later
        esp_netif_create_default_wifi_ap();
        esp_netif_create_default_wifi_sta();
        netifs_created = true;
    }

    if (!driver_ready)
    {
        wifi_init_config_t init_cfg = WIFI_INIT_CONFIG_DEFAULT();
        ESP_RETURN_ON_ERROR(esp_wifi_init(&init_cfg), TAG, "wifi init failed");
        driver_ready = true;
    }
    // conf.json is the source of truth for credentials, don't shadow them in NVS
    ESP_RETURN_ON_ERROR(esp_wifi_set_storage(WIFI_STORAGE_RAM), TAG, "wifi storage failed");
    // false: a network that is joined does not change it
    if (esp_wifi_set_country_code(WEBUI_COUNTRY, false) != ESP_OK)
        ESP_LOGW(TAG, "WiFi country not set, channels 12 and 13 may not work");

    if (!handlers_ready)
    {
        // Registering the same handler again replaces it, so a retry after half of this is safe
        ESP_RETURN_ON_ERROR(
          esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL), TAG, "event reg failed");
        ESP_RETURN_ON_ERROR(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL),
                            TAG,
                            "event reg failed");
        handlers_ready = true;
    }

    memset(&sta_config, 0, sizeof(sta_config));
    if (wifi_mode != WEBUI_WIFI_MODE_AP)
    {
        memcpy(sta_config.sta.ssid, sta_ssid, strnlen(sta_ssid, sizeof(sta_config.sta.ssid)));
        strlcpy((char *)sta_config.sta.password, cfg_str(sta_cfg, "password", ""), sizeof(sta_config.sta.password));
    }
    configured = true;
    return ESP_OK;
}

bool bean_webui_wifi_configured(void)
{
    return configured;
}

const char *bean_webui_wifi_ap_password(void)
{
    return ap_config.ap.authmode == WIFI_AUTH_OPEN ? "" : (const char *)ap_config.ap.password;
}

esp_err_t bean_webui_wifi_stop(void)
{
    if (!driver_ready)
        return ESP_OK; // nothing that can transmit
    quiet = true;
    mdns_free();
    ESP_RETURN_ON_ERROR(esp_wifi_stop(), TAG, "wifi stop failed");
    running = false;
    return ESP_OK;
}

esp_err_t bean_webui_wifi_telemetry_only(void)
{
    quiet = true; // first, so the disconnect below does not start a new attempt
    mdns_free();
    if (running)
    {
        esp_wifi_scan_stop(); // an error only means that there was no scan
        esp_wifi_disconnect(); // an error only means that there was no connection
    }
    ESP_RETURN_ON_ERROR(esp_wifi_set_mode(WIFI_MODE_STA), TAG, "wifi set mode failed");
    ESP_RETURN_ON_ERROR(esp_wifi_start(), TAG, "wifi start failed");
    running = true;
    ESP_LOGI(TAG, "Access point and network off, the radio is for the telemetry");
    return ESP_OK;
}

esp_err_t bean_webui_wifi_start(void)
{
    bool was_running     = running;
    quiet                = false;
    sta_retries          = 0;
    channel_tries        = telemetry_on > 0 ? WEBUI_STA_CHANNEL_TRIES : 0;
    ap_fallback_started  = false;
    wifi_mode_t esp_mode = wifi_mode == WEBUI_WIFI_MODE_STA                ? WIFI_MODE_STA
                           : wifi_mode == WEBUI_WIFI_MODE_AP && !telemetry ? WIFI_MODE_AP
                                                                           : WIFI_MODE_APSTA;
    ESP_RETURN_ON_ERROR(esp_wifi_set_mode(esp_mode), TAG, "wifi set mode failed");
    if (wifi_mode != WEBUI_WIFI_MODE_STA)
        ESP_RETURN_ON_ERROR(set_ap_config(), TAG, "wifi AP config failed");
    // STA join failures must never take down the AP, so errors only log
    if (wifi_mode != WEBUI_WIFI_MODE_AP && esp_wifi_set_config(WIFI_IF_STA, &sta_config) != ESP_OK)
        ESP_LOGW(TAG, "STA config invalid");
    ESP_RETURN_ON_ERROR(esp_wifi_start(), TAG, "wifi start failed");
    running = true;
    if (was_running && wifi_mode != WEBUI_WIFI_MODE_AP)
        join(); // the station side was already on, so no start event comes

    if (wifi_mode != WEBUI_WIFI_MODE_STA)
        ESP_LOGI(TAG, "Access point \"%.32s\" started, web UI at http://192.168.4.1", (char *)ap_config.ap.ssid);
    if (wifi_mode != WEBUI_WIFI_MODE_AP)
        ESP_LOGI(TAG,
                 "Joining \"%.32s\" as station%s",
                 (char *)sta_config.sta.ssid,
                 wifi_mode == WEBUI_WIFI_MODE_STA ? " (AP fallback if it is not found)" : "");
    if (mdns_start() != ESP_OK)
        ESP_LOGW(TAG, "mDNS failed to start, device reachable by IP only");
    return ESP_OK;
}
