#include <ctype.h>
#include <stdlib.h>
#include <string.h>
#include "bean_webui_http.h"
#include "bean_webui_wifi.h"
#include "bean_webui_ws.h"
#include "bean_battery.h"
#include "bean_bits.h"
#include "bean_flight.h"
#include "bean_ota.h"
#include "bean_servo.h"
#include "bean_storage.h"
#include "bean_telemetry.h"
#include "cJSON.h"
#include "esp_app_desc.h"
#include "esp_check.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "lwip/sockets.h"
#include "esp_random.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "flight_log.h"

#define WEBUI_HTTPD_STACK  9216
#define WEBUI_DL_CHUNK     2048
#define WEBUI_MAX_LOG_NAME 32

// SAF-11 (FSD 485): commands that change the craft need a login. One session in RAM, 5 minutes.
#define WEBUI_SESSION_TTL_MS  300000
#define WEBUI_SESSION_HEADER  "X-Bean-Session"
#define WEBUI_SESSION_MAX_LEN 32

// N10: after this many wrong passwords in a row the login is closed for a while. It answers at once (429)
#define WEBUI_LOGIN_ATTEMPTS 5
#define WEBUI_LOGIN_LOCK_MS  30000

// SAF-05: there is one server task, so every request that waits for data keeps a disarm waiting. Each read ends after
// WEBUI_RECV_TIMEOUT_S without data, and a whole body has a limit too
#define WEBUI_RECV_TIMEOUT_S 2
#define WEBUI_HEADER_MS      2000 // the request line and the headers together, however slowly they come
#define WEBUI_BODY_MS        2000 // login and arm code: less than 256 bytes
#define WEBUI_CONFIG_BODY_MS 5000 // at most 16 kB
#define WEBUI_OTA_BODY_MS    180000 // a firmware image. Arming ends it earlier
#define WEBUI_DRAIN_BYTES    16384 // a refused body up to this size is still read, so the browser sees the answer
#define WEBUI_DRAIN_MS       500

static const char *TAG = "BEAN_WEBUI_HTTP";

static httpd_handle_t server = NULL;
static bean_context_t *bean_ctx;

// The single active session: the token (NUL-terminated, 32 hex chars) and when it expires.
// RAM only (B20 style): a reboot ends the login. One token at a time, so a new login replaces it.
static char g_session[WEBUI_SESSION_MAX_LEN + 1];
static int64_t g_session_expiry_ms;

extern const uint8_t index_html_gz_start[] asm("_binary_index_html_gz_start");
extern const uint8_t index_html_gz_end[] asm("_binary_index_html_gz_end");

// The UI can also run from file:// during development and call this API
// cross-origin, so the open /api responses carry the CORS header (see api.md). The answers of the
// login, the arm code and a refused command use set_cors_private(). Only the functions that send an answer
// call one of the two, so the header is never sent twice (n6)
static void set_cors(httpd_req_t *req)
{
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
}

// For the answers with a secret or a refusal. No "*": a page from elsewhere cannot read them. The ground station opened
// as a file has the Origin "null" and may (B27). A secret still needs the login first
static void set_cors_private(httpd_req_t *req)
{
    char origin[8];
    if (httpd_req_get_hdr_value_str(req, "Origin", origin, sizeof(origin)) == ESP_OK && strcmp(origin, "null") == 0)
        httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "null");
}

// Of the request that is being handled. One server task, so one is enough
static size_t body_received;
static int64_t body_deadline_ms;

static void set_body_limit(int64_t ms)
{
    body_deadline_ms = esp_timer_get_time() / 1000 + ms;
}

// Up to size bytes of the body. 0 or less: the end, a client that went away, or one that is too slow
static int receive(httpd_req_t *req, char *data, size_t size)
{
    if (esp_timer_get_time() / 1000 >= body_deadline_ms)
    {
        ESP_LOGW(TAG, "%s: the body takes too long", req->uri);
        return -1;
    }
    int n = httpd_req_recv(req, data, size);
    if (n > 0)
        body_received += (size_t)n;
    return n;
}

// The whole body, which must fit in data
static bool receive_all(httpd_req_t *req, char *data, int64_t limit_ms)
{
    set_body_limit(limit_ms);
    while (body_received < req->content_len)
    {
        if (receive(req, data + body_received, req->content_len - body_received) <= 0)
            return false;
    }
    return true;
}

// The headers are read by the server itself, before any handler, so their limit is checked in the function that reads the
// socket. There is no signal for the start of a request: it is the first read after a pause, because during one request
// the server only waits inside recv()
#define HEADER_PAUSE_MS 50
static bool in_handler; // the handler has its own limits, see receive()
static int header_fd = -1;
static int64_t header_start_ms, header_read_ms;

static int limited_recv(httpd_handle_t handle, int fd, char *data, size_t size, int flags)
{
    (void)handle;
    if (!in_handler)
    {
        int64_t now = esp_timer_get_time() / 1000;
        if (fd != header_fd || now - header_read_ms > HEADER_PAUSE_MS)
        {
            header_fd       = fd;
            header_start_ms = now;
        }
        int64_t left = header_start_ms + WEBUI_HEADER_MS - now;
        fd_set wait;
        FD_ZERO(&wait);
        FD_SET(fd, &wait);
        struct timeval limit = { .tv_sec = left / 1000, .tv_usec = left % 1000 * 1000 };
        if (left <= 0 || select(fd + 1, &wait, NULL, NULL, &limit) == 0)
        {
            ESP_LOGW(TAG, "a request takes too long, closed");
            header_fd = -1;
            return HTTPD_SOCK_ERR_FAIL;
        }
    }
    int n          = recv(fd, data, size, flags);
    header_read_ms = esp_timer_get_time() / 1000;
    if (n >= 0)
        return n;
    return errno == EAGAIN || errno == EINTR ? HTTPD_SOCK_ERR_TIMEOUT : HTTPD_SOCK_ERR_FAIL;
}

// Browsers keep connections open that they do not use. Without a free place a new one, maybe a disarm, has to wait. The
// purge of ESP-IDF (lru_purge_enable) queues the close of the oldest one and can then hit the new client that got its
// place meanwhile: measured, most requests right after saving the settings failed. So one place is always kept free here,
// by closing the connection that was idle longest, and a live data connection only when there is nothing else.
// shutdown() makes the server clean it up by itself. Only used in the httpd task
#define WEBUI_SESSIONS 6
static uint32_t last_used[CONFIG_LWIP_MAX_SOCKETS], use_count;

static void session_used(int fd)
{
    int i = fd - LWIP_SOCKET_OFFSET;
    if (i >= 0 && i < CONFIG_LWIP_MAX_SOCKETS)
        last_used[i] = ++use_count;
}

static esp_err_t session_opened(httpd_handle_t handle, int new_fd)
{
    session_used(new_fd);
    httpd_sess_set_recv_override(handle, new_fd, limited_recv);
    header_fd = -1; // the number of a closed connection is used again: the new client must not get its lost time
    int fds[WEBUI_SESSIONS];
    size_t count = WEBUI_SESSIONS;
    if (httpd_get_client_list(handle, &count, fds) != ESP_OK || count < WEBUI_SESSIONS)
        return ESP_OK;
    int oldest         = -1;
    uint64_t oldest_at = UINT64_MAX;
    for (size_t k = 0; k < count; k++)
    {
        int i = fds[k] - LWIP_SOCKET_OFFSET;
        if (fds[k] == new_fd || i < 0 || i >= CONFIG_LWIP_MAX_SOCKETS)
            continue;
        uint64_t at = last_used[i];
        if (httpd_ws_get_fd_info(handle, fds[k]) == HTTPD_WS_CLIENT_WEBSOCKET)
            at += 1ULL << 32;
        if (at < oldest_at)
        {
            oldest_at = at;
            oldest    = fds[k];
        }
    }
    if (oldest >= 0)
        shutdown(oldest, SHUT_RDWR);
    return ESP_OK;
}

// Every request comes through here, with its real handler in user_ctx. When a handler has answered without reading the
// body (a refusal), the server would first read all of it, and nothing else could be done meanwhile: a refused firmware
// upload blocked a disarm for its whole duration (SAF-05). A small rest is read, otherwise the connection is closed
static esp_err_t handle_whole(httpd_req_t *req)
{
    session_used(httpd_req_to_sockfd(req));
    body_received = 0;
    esp_err_t ret = ((esp_err_t(*)(httpd_req_t *))req->user_ctx)(req);
    if (ret != ESP_OK || body_received >= req->content_len)
        return ret;
    if (req->content_len - body_received <= WEBUI_DRAIN_BYTES)
    {
        char rest[256];
        set_body_limit(WEBUI_DRAIN_MS);
        while (body_received < req->content_len)
        {
            if (receive(req, rest, sizeof(rest)) <= 0)
                return ESP_FAIL;
        }
        return ESP_OK;
    }
    return ESP_FAIL; // closes the connection
}

static esp_err_t dispatch(httpd_req_t *req)
{
    in_handler    = true;
    esp_err_t ret = handle_whole(req);
    in_handler    = false;
    header_fd     = -1; // the next request starts from zero
    return ret;
}

static esp_err_t h_index(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html");
    httpd_resp_set_hdr(req, "Content-Encoding", "gzip");
    httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
    return httpd_resp_send(req, (const char *)index_html_gz_start, index_html_gz_end - index_html_gz_start);
}

// CORS preflight for POST/DELETE requests from a locally-opened UI
static esp_err_t h_options(httpd_req_t *req)
{
    set_cors(req);
    httpd_resp_set_hdr(req, "Access-Control-Allow-Methods", "GET, POST, DELETE, OPTIONS");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Headers", "Content-Type, X-Bean-Session");
    return httpd_resp_send(req, NULL, 0);
}

static esp_err_t send_error(httpd_req_t *req, httpd_err_code_t code, const char *text)
{
    set_cors(req);
    return httpd_resp_send_err(req, code, text);
}

static esp_err_t send_json_text(httpd_req_t *req, const char *json)
{
    set_cors(req);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, json, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t send_json_as_is(httpd_req_t *req, cJSON *root, bool readable)
{
    char *json = root == NULL ? NULL : (readable ? cJSON_Print(root) : cJSON_PrintUnformatted(root));
    cJSON_Delete(root);
    if (json == NULL)
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "out of memory");
    httpd_resp_set_type(req, "application/json");
    esp_err_t ret = httpd_resp_send(req, json, HTTPD_RESP_USE_STRLEN);
    free(json);
    return ret;
}

// Both take over root. NULL or a full memory gives an error
static esp_err_t send_json(httpd_req_t *req, cJSON *root, bool readable)
{
    set_cors(req);
    return send_json_as_is(req, root, readable);
}

static esp_err_t send_json_private(httpd_req_t *req, cJSON *root)
{
    set_cors_private(req);
    return send_json_as_is(req, root, false);
}

static bool query_is(httpd_req_t *req, const char *key, const char *value)
{
    char query[64], found[8];
    return httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK &&
           httpd_query_key_value(query, key, found, sizeof(found)) == ESP_OK && strcmp(found, value) == 0;
}

static esp_err_t send_status_json(httpd_req_t *req)
{
    EventBits_t bits = xEventGroupGetBits(bean_ctx->system_event_group);
    bean_flight_status_t s;
    bean_flight_get_status(&s);
    char problems[512];
    bean_flight_problem_text(s.problems, problems, sizeof(problems));

    cJSON *root = cJSON_CreateObject();
    if (root == NULL)
        return send_error(req, HTTPD_500_INTERNAL_SERVER_ERROR, "out of memory");
    cJSON_AddBoolToObject(root, "armed", s.state == FLIGHT_STATE_ARMED);
    cJSON_AddStringToObject(root, "flight_state", flight_logic_state_name(s.state));
    cJSON_AddBoolToObject(root, "ready", (s.problems & BEAN_FAULT_MASK) == 0);
    cJSON_AddStringToObject(root, "problems", problems);
    cJSON_AddStringToObject(root, "config_warnings", config_store_warnings());
    cJSON_AddBoolToObject(root, "config_needs_review", config_store_needs_review());
    cJSON_AddBoolToObject(root, "restart_needed", config_store_restart_needed());
    cJSON_AddBoolToObject(root, "slow_only", s.slow_only);
    cJSON_AddNumberToObject(root, "free_kb", s.free_kb);
    cJSON_AddNumberToObject(root, "max_height_m", (int)(s.max_height + 0.5f));
    cJSON_AddNumberToObject(root, "longest_gap_us", s.longest_gap_us);
    cJSON_AddNumberToObject(root, "missed_samples", s.missed_samples);
    cJSON_AddNumberToObject(root, "dropped_records", s.dropped_records);
    cJSON_AddNumberToObject(root, "battery_mv", bean_battery_get_voltage_mv());
    cJSON_AddBoolToObject(root, "usb_powered", (bits & BEAN_SYSTEM_USB_POWERED) != 0);
    cJSON_AddBoolToObject(root, "charging", (bits & BEAN_SYSTEM_BATTERY_CHARGING) != 0);
    cJSON_AddNumberToObject(root, "uptime_ms", (double)(esp_timer_get_time() / 1000));
    cJSON_AddStringToObject(root, "fw_version", esp_app_get_description()->version);
    cJSON_AddBoolToObject(
      root,
      "ota_confirm_pending",
      bean_ota_confirm_pending()); // B32: after an OTA update, auto-arm stays off until the next config save
    char telemetry[96];
    bean_telemetry_problem(telemetry, sizeof(telemetry));
    cJSON_AddStringToObject(root, "telemetry_problem", telemetry);
    cJSON_AddStringToObject(root, "idf_version", esp_get_idf_version());
    cJSON_AddNumberToObject(root, "free_heap", esp_get_free_heap_size());
    return send_json(req, root, false);
}

static esp_err_t h_status(httpd_req_t *req)
{
    return send_status_json(req);
}

static esp_err_t send_conflict(httpd_req_t *req, const char *text)
{
    char json[560];
    snprintf(json, sizeof(json), "{\"error\":\"%s\"}", text);
    httpd_resp_set_status(req, "409 Conflict");
    return send_json_text(req, json);
}

// SAF-11 (FSD 485): a refusal. Only a page on this host or one opened as a file can read it
static esp_err_t send_privilege_error(httpd_req_t *req, int status, const char *text)
{
    char json[160];
    snprintf(json, sizeof(json), "{\"error\":\"%s\"}", text);
    const char *st = "400 Bad Request";
    if (status == 401)
        st = "401 Unauthorized";
    else if (status == 403)
        st = "403 Forbidden";
    else if (status == 409)
        st = "409 Conflict";
    else if (status == 429)
        st = "429 Too Many Requests";
    set_cors_private(req);
    httpd_resp_set_status(req, st);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, json, HTTPD_RESP_USE_STRLEN);
}

// The Origin header, when present, must be this host. One that does not fit the buffer is refused (N11)
static bool origin_allowed(httpd_req_t *req)
{
    char origin[128];
    char host[128];
    esp_err_t err = httpd_req_get_hdr_value_str(req, "Origin", origin, sizeof(origin));
    // The server cuts a value of exactly the buffer size without an error, so a full buffer is too long too
    if (err != ESP_ERR_NOT_FOUND && (err != ESP_OK || strlen(origin) >= sizeof(origin) - 1))
        return false;
    if (httpd_req_get_hdr_value_str(req, "Host", host, sizeof(host)) != ESP_OK || strlen(host) >= sizeof(host) - 1)
        return false;
    return bean_flight_web_origin_allowed(err == ESP_OK ? origin : NULL, host);
}

// SAF-11 (FSD 485): gate for the commands that change the craft (arm, configure, reboot, delete) and
// for the arm code. Two checks: the Origin header, when present, must be this host (a foreign page is
// refused, 403), and a valid login session must be presented (401 without one). Disarm stays open
// (SAF-05, the safe direction) and the read endpoints stay open for the ground station and the file:// UI.
// true: allowed. false: refused, and the answer is already sent, so the caller must stop at once.
static bool require_privilege(httpd_req_t *req)
{
    if (!origin_allowed(req))
    {
        send_privilege_error(req, 403, "commands from another page are refused");
        return false;
    }
    char token[WEBUI_SESSION_MAX_LEN + 1];
    const char *t = NULL;
    if (httpd_req_get_hdr_value_str(req, WEBUI_SESSION_HEADER, token, sizeof(token)) == ESP_OK)
        t = token;
    if (!bean_flight_web_session_valid(g_session, t, esp_timer_get_time() / 1000, g_session_expiry_ms))
    {
        send_privilege_error(req, 401, "login required");
        return false;
    }
    // TEL-09 (FSD 13.2): the commands that change the craft wait for the landing. Disarm and the
    // read endpoints stay open, so the craft can always be stopped and watched from the ground
    bean_flight_status_t status;
    bean_flight_get_status(&status);
    if (bean_flight_in_flight(status.state))
    {
        send_privilege_error(req, 409, "the craft is in flight; commands wait for the landing");
        return false;
    }
    return true;
}

// SAF-11 (FSD 485): login with the public access-point password. That is the same password
// SAF-07 forces to be changed away from the factory default. A wrong password is a 401; a good
// one issues a token for WEBUI_SESSION_TTL_MS, replacing the previous session.
static esp_err_t h_login(httpd_req_t *req)
{
    // No session is required for a login (that would be circular); only the origin check applies.
    if (!origin_allowed(req))
        return send_privilege_error(req, 403, "login from another page is refused");

    // N10: only the httpd task comes here, so no lock is needed
    static int wrong_passwords;
    static int64_t closed_until_ms;
    int64_t now_ms = esp_timer_get_time() / 1000;
    if (now_ms < closed_until_ms)
        return send_privilege_error(req, 429, "too many wrong passwords, try again in 30 seconds");

    if (req->content_len == 0 || req->content_len > 255)
        return send_privilege_error(req, 400, "empty, or larger than 255 bytes");
    char body[256];
    if (!receive_all(req, body, WEBUI_BODY_MS))
        return ESP_FAIL;
    body[req->content_len] = '\0';
    cJSON *root            = cJSON_Parse(body);
    if (root == NULL)
        return send_privilege_error(req, 400, "this is not a readable JSON body");
    bool ok         = false;
    const cJSON *ap = config_find(config_store_get(), "bean_webui.wifi.ap.password");
    cJSON *pw       = cJSON_GetObjectItemCaseSensitive(root, "password");
    // An empty password (an open access point) never gives a login
    if (cJSON_IsString(pw) && pw->valuestring != NULL && ap != NULL && cJSON_IsString(ap) && ap->valuestring != NULL &&
        ap->valuestring[0] != '\0')
        ok = strcmp(pw->valuestring, ap->valuestring) == 0;
    cJSON_Delete(root);
    if (!ok)
    {
        if (++wrong_passwords >= WEBUI_LOGIN_ATTEMPTS)
        {
            wrong_passwords = 0;
            closed_until_ms = now_ms + WEBUI_LOGIN_LOCK_MS;
            ESP_LOGW(TAG,
                     "Web login closed for %d s after %d wrong passwords",
                     WEBUI_LOGIN_LOCK_MS / 1000,
                     WEBUI_LOGIN_ATTEMPTS);
        }
        return send_privilege_error(req, 401, "wrong password");
    }
    wrong_passwords = 0;

    uint8_t raw[16];
    esp_fill_random(raw, sizeof(raw));
    int n = 0;
    for (size_t i = 0; i < sizeof(raw); i++)
        n += snprintf(g_session + n, sizeof(g_session) - n, "%02x", raw[i]);
    g_session_expiry_ms = esp_timer_get_time() / 1000 + WEBUI_SESSION_TTL_MS;
    ESP_LOGI(TAG, "Web login: new session issued");

    cJSON *out = cJSON_CreateObject();
    cJSON_AddStringToObject(out, "session", g_session);
    cJSON_AddNumberToObject(out, "valid_ms", WEBUI_SESSION_TTL_MS);
    return send_json_private(req, out);
}

// SAF-12 / SAF-09: read the optional {"code": N, "switch_confirmed": true} body once. The body
// stream can only be read once, so both fields are pulled from the same parse. *have_code is set
// when a numeric code was present; *switch_confirmed is set to the boolean value (false by default).
static void read_arm_body(httpd_req_t *req, uint16_t *code, bool *have_code, bool *switch_confirmed)
{
    *code             = 0;
    *have_code        = false;
    *switch_confirmed = false;
    if (req->content_len == 0 || req->content_len > 255)
    {
        return;
    }
    char body[256];
    if (!receive_all(req, body, WEBUI_BODY_MS))
    {
        return;
    }
    body[req->content_len] = '\0';
    cJSON *root            = cJSON_Parse(body);
    if (root == NULL)
    {
        return;
    }
    cJSON *c = cJSON_GetObjectItemCaseSensitive(root, "code");
    if (cJSON_IsNumber(c))
    {
        // 0 is never a valid code, so a number that does not fit cannot match by accident
        *code      = c->valueint > 0 && c->valueint <= UINT16_MAX ? (uint16_t)c->valueint : 0;
        *have_code = true;
    }
    cJSON *s = cJSON_GetObjectItemCaseSensitive(root, "switch_confirmed");
    if (cJSON_IsBool(s))
    {
        *switch_confirmed = cJSON_IsTrue(s);
    }
    cJSON_Delete(root);
}

static esp_err_t h_arm(httpd_req_t *req)
{
    // SAF-11 (FSD 485): a login and the same-origin check come first; the SAF gates follow.
    if (!require_privilege(req))
        return ESP_OK;
    // SAF-07 (FSD 481): a web arm of the pyros is refused while the public AP password is still
    // the factory default ("Weigering met skybean123"). Both the saved password and the one the access
    // point is using now count: a saved change only works after a restart (N1). A logger flight has no
    // pyros, so bean_flight_web_arm_allowed passes and the arm stays one-click.
    const cJSON *ap         = config_find(config_store_get(), "bean_webui.wifi.ap.password");
    const char *ap_password = cJSON_IsString(ap) ? ap->valuestring : NULL;
    if (!bean_flight_web_arm_allowed(ap_password))
        return send_conflict(req, "change the public WiFi password before arming the pyros");
    if (!bean_flight_web_arm_allowed(bean_webui_wifi_ap_password()))
        return send_conflict(req, "restart the device first, the WiFi still uses the old password");

    // SAF-12 (FSD 486): a pyro arm needs the displayed, unexpired code. A logger flight has no
    // pyros, so bean_flight_arm_code_ok passes with no code and this stays one-click.
    // SAF-09 (FSD 483): the same body also carries the operator's switch confirmation. It is checked
    // before a given code, because a code works only once.
    uint16_t code         = 0;
    bool have_code        = false;
    bool switch_confirmed = false;
    read_arm_body(req, &code, &have_code, &switch_confirmed);
    if (have_code && !bean_flight_web_arm_allowed_switch(switch_confirmed))
        return send_conflict(req, "confirm the mechanical safety switch is in place before arming the pyros");
    if (!bean_flight_arm_code_ok(code))
        return send_conflict(req, have_code ? "arm code wrong or expired" : "arm code required");
    esp_err_t err = bean_flight_arm("web");
    if (err == ESP_OK)
        return send_status_json(req);
    bean_flight_status_t s;
    bean_flight_get_status(&s);
    char text[512] = "not possible in this flight state";
    if (err == ESP_FAIL)
        bean_flight_problem_text(s.problems & BEAN_FAULT_MASK, text, sizeof(text));
    return send_conflict(req, text);
}

static esp_err_t h_disarm(httpd_req_t *req)
{
    if (bean_flight_disarm("web") != ESP_OK)
        return send_conflict(req, "not possible in this flight state");
    return send_status_json(req);
}

// SAF-12 (FSD 486): display a fresh 4-digit arm code. The UI prompts the operator to type it
// back, then posts it with /api/arm. valid_ms is the 60 s window before it expires.
// It is a step of arming, so it needs the login too and other pages cannot read it (M6).
static esp_err_t h_armcode(httpd_req_t *req)
{
    if (!require_privilege(req))
        return ESP_OK;
    uint16_t code    = 0;
    int64_t valid_ms = 0;
    bean_flight_arm_code_request(&code, &valid_ms);
    cJSON *root = cJSON_CreateObject();
    cJSON_AddNumberToObject(root, "code", code);
    cJSON_AddNumberToObject(root, "valid_ms", valid_ms);
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return send_json_private(req, root);
}

static bool on_ground(void)
{
    bean_flight_status_t s;
    bean_flight_get_status(&s);
    return s.state == FLIGHT_STATE_PRELAUNCH || s.state == FLIGHT_STATE_LANDED;
}

// F10: reading a log keeps the only web server task busy, and a disarm would have to wait for it
#define LOG_LOCKED_TEXT "logs can be read before arming or after landing"

static bool has_extension(const char *name, const char *extension)
{
    const char *dot = strrchr(name, '.');
    return dot != NULL && strcasecmp(dot, extension) == 0;
}

// Flights, the event list and logs of older firmware. Never conf.json, which holds passwords
static bool is_log(const char *name)
{
    return (strncasecmp(name, "flight_", 7) == 0 && has_extension(name, ".bin")) ||
           (strncasecmp(name, "log_", 4) == 0 && has_extension(name, ".csv")) || strcasecmp(name, "events.txt") == 0 ||
           strcasecmp(name, "events.old") == 0;
}

static void logs_list_cb(const char *name, size_t size, void *arg)
{
    cJSON *files = (cJSON *)arg;
    if (!is_log(name))
        return;
    cJSON *file = cJSON_CreateObject();
    if (file == NULL)
        return;
    cJSON_AddStringToObject(file, "name", name);
    cJSON_AddNumberToObject(file, "size", size);
    cJSON_AddBoolToObject(file, "active", bean_flight_file_active(name));
    cJSON_AddItemToArray(files, file);
}

static esp_err_t h_logs_list(httpd_req_t *req)
{
    cJSON *root  = cJSON_CreateObject();
    cJSON *files = cJSON_AddArrayToObject(root, "files");
    if (files == NULL)
    {
        cJSON_Delete(root);
        return send_error(req, HTTPD_500_INTERNAL_SERVER_ERROR, "out of memory");
    }

    if (storage_iterate_files(logs_list_cb, files) != ESP_OK)
    {
        cJSON_Delete(root);
        return send_error(req, HTTPD_500_INTERNAL_SERVER_ERROR, "storage unavailable");
    }

    return send_json(req, root, false);
}

// CFG-06. LANDED is refused too: the flight is first closed with "ready for next flight"
static bool config_locked(void)
{
    bean_flight_status_t s;
    bean_flight_get_status(&s);
    return s.state != FLIGHT_STATE_PRELAUNCH;
}

#define CONFIG_LOCKED_TEXT "settings can only change before arming"

// Without passwords (CFG-09). ?download=1 gives a file that the page can read again (CFG-08)
static esp_err_t h_config_get(httpd_req_t *req)
{
    if (query_is(req, "download", "1"))
        httpd_resp_set_hdr(req, "Content-Disposition", "attachment; filename=\"skybean-settings.json\"");
    return send_json(req, config_without_passwords(config_store_get()), true);
}

static esp_err_t h_config_rules(httpd_req_t *req)
{
    return send_json(req, config_describe(config_store_get(), config_store_defaults()), false);
}

// Saves first, so the settings in use and the file are always the same
static esp_err_t save_and_use(config_update_t *update)
{
    if (storage_save_config(update->config) != ESP_OK)
        return ESP_FAIL;
    config_store_replace(update);
    // B32 / OTA-07: saving the settings confirms the firmware that was just updated, so
    // auto-arm follows the settings from then on. The order matters: the flag is cleared
    // before the settings are loaded, so the load sees no pending confirmation.
    bean_ota_confirm_clear();
    bean_flight_load_settings();
    return ESP_OK;
}

// Checks incoming against base and answers with every error and change. Saves unless check_only (CFG-10)
static esp_err_t update_config(httpd_req_t *req, const cJSON *base, const cJSON *incoming, bool check_only)
{
    config_update_t update;
    bool ok         = config_update(base, config_store_defaults(), incoming, false, &update);
    int errors      = cJSON_GetArraySize(update.errors);
    bool restart    = update.restart;
    const char *why = !ok && errors == 0 ? "out of memory" : NULL;
    // Again, because an automatic arming can come while the body is received (n2)
    if (ok && !check_only && config_locked())
    {
        config_update_free(&update);
        return send_conflict(req, CONFIG_LOCKED_TEXT);
    }
    if (ok && !check_only && save_and_use(&update) != ESP_OK)
        why = "the settings could not be saved, nothing changed";
    if (why != NULL)
    {
        config_update_free(&update);
        return send_error(req, HTTPD_500_INTERNAL_SERVER_ERROR, why);
    }
    ESP_LOGI(TAG, "Settings %s: %d errors", check_only ? "checked" : "received", errors);

    cJSON *root = cJSON_CreateObject();
    if (root != NULL)
    {
        cJSON_AddBoolToObject(root, "ok", ok);
        cJSON_AddBoolToObject(root, "saved", ok && !check_only);
        cJSON_AddBoolToObject(root, "restart", restart);
        cJSON_AddItemToObject(root, "errors", update.errors);
        cJSON_AddItemToObject(root, "changes", update.changes);
        cJSON_AddItemToObject(root, "notes", update.notes);
        cJSON_AddItemToObject(root, "warnings", update.warnings);
        update.errors = update.changes = update.notes = update.warnings = NULL;
    }
    config_update_free(&update);
    if (!ok)
        httpd_resp_set_status(req, "400 Bad Request");
    return send_json(req, root, false);
}

// Any part of the settings, or a whole file. ?check=1 changes nothing
static esp_err_t h_config_post(httpd_req_t *req)
{
    // SAF-11 (FSD 485): changing the craft's settings is a command, so it needs a login.
    if (!require_privilege(req))
        return ESP_OK;
    if (config_locked())
        return send_conflict(req, CONFIG_LOCKED_TEXT);
    if (req->content_len == 0 || req->content_len > CONFIG_MAX_TEXT)
        return send_error(req, HTTPD_400_BAD_REQUEST, "empty, or larger than 16 kB");

    char *body = malloc(req->content_len);
    if (body == NULL)
        return send_error(req, HTTPD_500_INTERNAL_SERVER_ERROR, "out of memory");

    if (!receive_all(req, body, WEBUI_CONFIG_BODY_MS))
    {
        free(body);
        return ESP_FAIL;
    }
    cJSON *incoming = config_parse(body, req->content_len);
    free(body);
    if (incoming == NULL)
        return send_error(req, HTTPD_400_BAD_REQUEST, "this is not a readable JSON file");
    esp_err_t ret = update_config(req, config_store_get(), incoming, query_is(req, "check", "1"));
    cJSON_Delete(incoming);
    return ret;
}

// CFG-14: as on a new device, so WiFi and passwords too
static esp_err_t h_config_reset(httpd_req_t *req)
{
    // SAF-11 (FSD 485): a reset of all settings is a command, so it needs a login.
    if (!require_privilege(req))
        return ESP_OK;
    if (config_locked())
        return send_conflict(req, CONFIG_LOCKED_TEXT);
    return update_config(req, config_store_get(), config_store_defaults(), false);
}

// CFG-12: back to conf.bak. The present settings become conf.bak, so doing it twice changes nothing
static esp_err_t h_config_restore(httpd_req_t *req)
{
    // SAF-11 (FSD 485): restoring the old settings is a command, so it needs a login.
    if (!require_privilege(req))
        return ESP_OK;
    if (config_locked())
        return send_conflict(req, CONFIG_LOCKED_TEXT);
    cJSON *previous = storage_previous_config();
    if (previous == NULL)
        return send_error(req, HTTPD_404_NOT_FOUND, "there are no previous settings");
    esp_err_t ret = update_config(req, config_store_get(), previous, query_is(req, "check", "1"));
    cJSON_Delete(previous);
    return ret;
}

static void reboot_timer_cb(void *arg)
{
    esp_restart();
}

// Gives the answer time to leave first. The caller has blocked arming with bean_flight_hold_arming()
static void restart_soon(void)
{
    const esp_timer_create_args_t timer_args = { .callback = reboot_timer_cb, .name = "webui_restart" };
    esp_timer_handle_t timer;
    // Long enough for the answer to arrive over a weak connection: at 0.5 s it was lost sometimes
    if (esp_timer_create(&timer_args, &timer) != ESP_OK || esp_timer_start_once(timer, 1500 * 1000) != ESP_OK)
        esp_restart(); // arming is blocked, so it must happen
}

// Applies saved WiFi settings in the field without a power cycle
static esp_err_t h_reboot(httpd_req_t *req)
{
    // SAF-11 (FSD 485): a reboot is a command, so it needs a login (a foreign page may not reset the craft).
    if (!require_privilege(req))
        return ESP_OK;
    if (!bean_flight_hold_arming(true)) // an automatic arming must not come in between
        return send_conflict(req, "disarm first");
    ESP_LOGI(TAG, "Reboot requested via web UI");
    esp_err_t ret = send_json_text(req, "{\"rebooting\":true}");
    restart_soon();
    return ret;
}

// V7 OTA (B31): POST /api/ota takes a signed app image, [image][64-byte ECDSA P-256 r||s signature],
// and streams it into the inactive OTA slot. The signature is checked before anything becomes
// bootable. Only before arming (the same lock as the settings), on a healthy battery. ?check=1 without a body only
// tells whether an update is possible now: the page asks that first, because a refusal in the middle of an upload closes
// the connection and the browser may not show the reason.
#define OTA_MIN_BATTERY_MV 3700
#define OTA_MAX_STALLS     10 // times WEBUI_RECV_TIMEOUT_S

static esp_err_t h_ota_upload(httpd_req_t *req)
{
    // SAF-11 (FSD 485): an update is a command, so it needs a login (and waits for the landing)
    if (!require_privilege(req))
        return ESP_OK;
    if (config_locked())
        return send_conflict(req, CONFIG_LOCKED_TEXT);
    if (bean_battery_get_voltage_mv() < OTA_MIN_BATTERY_MV)
        return send_conflict(req, "battery too low for an update, charge above 3.7 V first");
    // No check of the sensors and settings here (David, 2026-12-25): the new firmware tests them at its first start and
    // goes back to this one when they fail (OTA-05)
    if (query_is(req, "check", "1"))
        return send_json_text(req, "{\"ready\":true}");
    if (req->content_len == 0 || req->content_len <= OTA_SIG_LEN)
        return send_error(req, HTTPD_400_BAD_REQUEST, "empty upload, or too small to hold a signature");

    bean_ota_upload_t *up = NULL;
    esp_err_t err         = bean_ota_upload_begin(&up, (size_t)req->content_len);
    if (err == ESP_ERR_NOT_FOUND)
        return send_error(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no free firmware slot");
    if (err == ESP_ERR_INVALID_SIZE)
        return send_error(req, HTTPD_413_CONTENT_TOO_LARGE, "the image is too large for the firmware slot");
    if (err != ESP_OK)
        return send_error(req, HTTPD_500_INTERNAL_SERVER_ERROR, "the update could not start");

    char chunk[WEBUI_DL_CHUNK];
    int stalls = 0;
    set_body_limit(WEBUI_OTA_BODY_MS);
    while (body_received < req->content_len)
    {
        // httpd_req_recv only clamps the length to the declared content length, not to
        // our buffer: ask for at most one chunk per call, never more (a 1 MB upload would
        // otherwise overflow this stack buffer and crash the craft mid-body).
        int ret = receive(req, chunk, sizeof(chunk));
        if (ret == HTTPD_SOCK_ERR_TIMEOUT && ++stalls < OTA_MAX_STALLS && !config_locked())
            continue; // a weak connection. On the ground nothing waits for this
        if (ret <= 0)
        {
            bean_ota_upload_abort(up);
            return ESP_FAIL; // the client went away mid-upload; nothing became bootable
        }
        esp_err_t ferr = bean_ota_upload_feed(up, (const uint8_t *)chunk, (size_t)ret);
        if (ferr != ESP_OK)
        {
            bean_ota_upload_abort(up);
            return send_error(req,
                              HTTPD_400_BAD_REQUEST,
                              ferr == ESP_ERR_INVALID_ARG ? "this image is not an ESP32-S3 app image"
                                                          : "the image could not be written");
        }
        // Again, because an arm can come while the body is received (n2, OTA-03)
        if (config_locked())
        {
            bean_ota_upload_abort(up);
            return send_conflict(req, CONFIG_LOCKED_TEXT);
        }
    }

    // From here to the restart no arming, also not automatic: the device must not restart while armed (OTA-03)
    if (!bean_flight_hold_arming(true) || config_locked())
    {
        bean_flight_hold_arming(false);
        bean_ota_upload_abort(up);
        return send_conflict(req, CONFIG_LOCKED_TEXT);
    }
    esp_err_t ferr = bean_ota_upload_finish(up);
    bean_ota_upload_abort(up);
    if (ferr != ESP_OK)
        bean_flight_hold_arming(false);
    if (ferr == ESP_ERR_INVALID_ARG)
        return send_error(req, HTTPD_400_BAD_REQUEST, "the signature does not match the firmware key");
    if (ferr != ESP_OK)
        return send_error(req, HTTPD_500_INTERNAL_SERVER_ERROR, "the image did not pass verification");

    ESP_LOGI(TAG, "firmware update received (%d bytes), rebooting into it", req->content_len);
    esp_err_t ret = send_json_text(req, "{\"updated\":true,\"rebooting\":true}");
    restart_soon();
    return ret;
}

// ACT-07: a servo test from the web UI, ?slot=0 or ?slot=1. Only before arming (the servo layer allows
// the test in PRELAUNCH only). With the pin drive gated off (FSD 703, O2/O15) this reports what would
// happen, so it is safe to try while those are open.
static esp_err_t h_servo_test(httpd_req_t *req)
{
    // SAF-11 (FSD 485): moving a servo is a command, so it needs a login (a foreign page may not move it).
    if (!require_privilege(req))
        return ESP_OK;
    char query[64], slot_text[8];
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK ||
        httpd_query_key_value(query, "slot", slot_text, sizeof(slot_text)) != ESP_OK)
        return send_error(req, HTTPD_400_BAD_REQUEST, "the servo test needs ?slot=0 or ?slot=1");
    char *end = NULL;
    long slot = strtol(slot_text, &end, 10);
    if (end == slot_text || *end != '\0' || slot < 0 || slot >= SERVO_CHANNELS)
        return send_error(req, HTTPD_400_BAD_REQUEST, "the servo test needs ?slot=0 or ?slot=1");
    if (config_locked())
        return send_conflict(req, "the servo test runs before arming only");
    if (!bean_servo_test((int)slot, SERVO_PHASE_PRELAUNCH))
        return send_error(req, HTTPD_500_INTERNAL_SERVER_ERROR, "the servo test did not run");
    return send_json_text(req, "{\"tested\":true}");
}

// Rejects anything but a plain filename: no paths, no traversal, no hidden files
static esp_err_t get_validated_name(httpd_req_t *req, char *name, size_t name_size)
{
    char query[64];
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK)
        return ESP_FAIL;
    if (httpd_query_key_value(query, "name", name, name_size) != ESP_OK)
        return ESP_FAIL;
    size_t len = strlen(name);
    if (len == 0 || len >= WEBUI_MAX_LOG_NAME || name[0] == '.')
        return ESP_FAIL;
    for (size_t i = 0; i < len; i++)
    {
        char c = name[i];
        if (!isalnum((unsigned char)c) && c != '.' && c != '_' && c != '-')
            return ESP_FAIL;
    }
    return is_log(name) ? ESP_OK : ESP_FAIL;
}

static bool send_csv(const char *text, size_t length, void *arg)
{
    return httpd_resp_send_chunk((httpd_req_t *)arg, text, length) == ESP_OK;
}

static esp_err_t h_log_download(httpd_req_t *req)
{
    if (!on_ground())
        return send_conflict(req, LOG_LOCKED_TEXT);
    char name[WEBUI_MAX_LOG_NAME];
    if (get_validated_name(req, name, sizeof(name)) != ESP_OK)
        return send_error(req, HTTPD_400_BAD_REQUEST, "invalid file name");

    char path[sizeof(STORAGE_BASE_PATH) + WEBUI_MAX_LOG_NAME];
    snprintf(path, sizeof(path), "%s/%s", STORAGE_BASE_PATH, name);
    FILE *f = fopen(path, "rb");
    if (f == NULL)
        return send_error(req, HTTPD_404_NOT_FOUND, "no such log");

    // ?format=csv converts a flight to the same CSV as tools/flightlog.py (LOG-11)
    flog_csv_t *csv = NULL;
    if (query_is(req, "format", "csv") && has_extension(name, ".bin"))
    {
        uint8_t header[FLOG_HEADER_SIZE];
        flog_header_t decoded;
        if (fread(header, 1, sizeof(header), f) != sizeof(header) || !flog_decode_header(header, &decoded))
        {
            fclose(f);
            return send_error(req, HTTPD_500_INTERNAL_SERVER_ERROR, "damaged log, download the original");
        }
        rewind(f);
        csv = malloc(sizeof(*csv));
        if (csv == NULL)
        {
            fclose(f);
            return send_error(req, HTTPD_500_INTERNAL_SERVER_ERROR, "out of memory");
        }
        flog_csv_init(csv, send_csv, req);
        strcpy(strrchr(name, '.'), ".csv");
    }

    char disposition[WEBUI_MAX_LOG_NAME + 32];
    snprintf(disposition, sizeof(disposition), "attachment; filename=\"%s\"", name);

    char *buf = malloc(WEBUI_DL_CHUNK);
    if (buf == NULL)
    {
        free(csv);
        fclose(f);
        return send_error(req, HTTPD_500_INTERNAL_SERVER_ERROR, "out of memory");
    }

    set_cors(req);
    httpd_resp_set_type(req, has_extension(name, ".bin") ? "application/octet-stream" : "text/csv");
    httpd_resp_set_hdr(req, "Content-Disposition", disposition);

    esp_err_t ret = ESP_OK;
    size_t read_bytes;
    while ((read_bytes = fread(buf, 1, WEBUI_DL_CHUNK, f)) > 0)
    {
        if (csv != NULL)
            ret = flog_csv_feed(csv, (const uint8_t *)buf, read_bytes) ? ESP_OK : ESP_FAIL;
        else
            ret = httpd_resp_send_chunk(req, buf, read_bytes);
        if (ret == ESP_OK && !on_ground())
        {
            ESP_LOGW(TAG, "Download stopped, the device was armed");
            ret = ESP_FAIL; // closes the connection, so the browser sees an incomplete file
        }
        if (ret != ESP_OK) // or the client aborted
            break;
    }
    fclose(f);
    free(buf);
    if (csv != NULL && ret == ESP_OK && !flog_csv_finish(csv))
        ret = ESP_FAIL;
    free(csv);
    if (ret != ESP_OK)
        return ret;
    return httpd_resp_send_chunk(req, NULL, 0);
}

#define SUMMARY_HEIGHTS 4400 // 1100 s, longer than the landing limit of the flight logic

// WEB-03. Calculated from the file, so it also works for older flights
static esp_err_t h_log_summary(httpd_req_t *req)
{
    if (!on_ground())
        return send_conflict(req, LOG_LOCKED_TEXT);
    char name[WEBUI_MAX_LOG_NAME], path[sizeof(STORAGE_BASE_PATH) + WEBUI_MAX_LOG_NAME];
    if (get_validated_name(req, name, sizeof(name)) != ESP_OK || !has_extension(name, ".bin"))
        return send_error(req, HTTPD_400_BAD_REQUEST, "invalid file name");
    snprintf(path, sizeof(path), "%s/%s", STORAGE_BASE_PATH, name);
    FILE *f = fopen(path, "rb");
    if (f == NULL)
        return send_error(req, HTTPD_404_NOT_FOUND, "no such log");

    flog_summarizer_t *s = malloc(sizeof(*s));
    float *heights       = malloc(SUMMARY_HEIGHTS * sizeof(float));
    uint8_t *buf         = malloc(WEBUI_DL_CHUNK);
    bool memory          = s != NULL && heights != NULL && buf != NULL;
    bool ok              = memory;
    bool ground          = true;
    flog_summary_t r     = { 0 };
    if (memory)
    {
        size_t n;
        flog_summary_init(s, heights, SUMMARY_HEIGHTS);
        while (ok && (ground = on_ground()) && (n = fread(buf, 1, WEBUI_DL_CHUNK, f)) > 0)
            ok = flog_summary_feed(s, buf, n);
        ok = ok && ground && flog_summary_finish(s, &r);
    }
    fclose(f);
    free(buf);
    free(heights);
    free(s);
    if (!ground)
        return send_conflict(req, LOG_LOCKED_TEXT);
    if (!ok)
        return send_error(req, HTTPD_500_INTERNAL_SERVER_ERROR, memory ? "no flight in this file" : "out of memory");

    char json[256];
    int n =
      snprintf(json,
               sizeof(json),
               "{\"max_height_m\":%.1f,\"apogee_s\":%.1f,\"max_accel_ms2\":%.1f,\"accel_limited\":%s,\"landed\":%s",
               r.max_height,
               r.apogee_s,
               r.max_accel,
               r.accel_limited ? "true" : "false",
               r.landed ? "true" : "false");
    if (r.landed)
        n += snprintf(
          json + n, sizeof(json) - n, ",\"duration_s\":%.1f,\"landing_speed_ms\":%.1f", r.duration_s, r.landing_speed);
    snprintf(json + n, sizeof(json) - n, "}");
    return send_json_text(req, json);
}

static esp_err_t h_log_delete(httpd_req_t *req)
{
    // SAF-11 (FSD 485): deleting a log file is a command, so it needs a login.
    if (!require_privilege(req))
        return ESP_OK;
    char name[WEBUI_MAX_LOG_NAME];
    if (get_validated_name(req, name, sizeof(name)) != ESP_OK)
        return send_error(req, HTTPD_400_BAD_REQUEST, "invalid file name");

    if (bean_flight_file_active(name))
        return send_conflict(req, "log file is active");

    if (storage_delete_file(name) != ESP_OK)
        return send_error(req, HTTPD_404_NOT_FOUND, "no such log");

    return send_json_text(req, "{\"deleted\":true}");
}

esp_err_t bean_webui_http_init(bean_context_t *ctx)
{
    bean_ctx = ctx;

    httpd_config_t config    = HTTPD_DEFAULT_CONFIG();
    config.stack_size        = WEBUI_HTTPD_STACK;
    config.max_open_sockets  = WEBUI_SESSIONS;
    config.max_uri_handlers  = 20;
    config.lru_purge_enable  = false; // session_opened() does this
    config.open_fn           = session_opened;
    config.send_wait_timeout = 2; // s. A phone out of range must not hold up a disarm for long (S1)
    config.recv_wait_timeout = WEBUI_RECV_TIMEOUT_S;
    config.uri_match_fn      = httpd_uri_match_wildcard; // exact URIs still match; needed for OPTIONS /api/*

    if (server != NULL)
        return ESP_OK; // a repeated start
    ESP_RETURN_ON_ERROR(httpd_start(&server, &config), TAG, "httpd start failed");

    const httpd_uri_t uris[] = {
        { .uri = "/", .method = HTTP_GET, .handler = h_index },
        { .uri = "/api/status", .method = HTTP_GET, .handler = h_status },
        { .uri = "/api/arm", .method = HTTP_POST, .handler = h_arm },
        { .uri = "/api/armcode", .method = HTTP_GET, .handler = h_armcode },
        { .uri = "/api/disarm", .method = HTTP_POST, .handler = h_disarm },
        { .uri = "/api/logs", .method = HTTP_GET, .handler = h_logs_list },
        { .uri = "/api/logs/download", .method = HTTP_GET, .handler = h_log_download },
        { .uri = "/api/logs", .method = HTTP_DELETE, .handler = h_log_delete },
        { .uri = "/api/config", .method = HTTP_GET, .handler = h_config_get },
        { .uri = "/api/config", .method = HTTP_POST, .handler = h_config_post },
        { .uri = "/api/config/rules", .method = HTTP_GET, .handler = h_config_rules },
        { .uri = "/api/config/reset", .method = HTTP_POST, .handler = h_config_reset },
        { .uri = "/api/config/restore", .method = HTTP_POST, .handler = h_config_restore },
        { .uri = "/api/logs/summary", .method = HTTP_GET, .handler = h_log_summary },
        { .uri = "/api/reboot", .method = HTTP_POST, .handler = h_reboot },
        { .uri = "/api/servo/test", .method = HTTP_POST, .handler = h_servo_test },
        { .uri = "/api/login", .method = HTTP_POST, .handler = h_login },
        { .uri = "/api/ota", .method = HTTP_POST, .handler = h_ota_upload },
        { .uri = "/api/*", .method = HTTP_OPTIONS, .handler = h_options },
    };
    esp_err_t err = ESP_OK;
    for (size_t i = 0; i < sizeof(uris) / sizeof(uris[0]) && err == ESP_OK; i++)
    {
        httpd_uri_t uri = uris[i];
        uri.user_ctx    = (void *)uri.handler;
        uri.handler     = dispatch;
        err             = httpd_register_uri_handler(server, &uri);
    }
    if (err == ESP_OK)
        err = bean_webui_ws_register(server);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "uri register failed (%s)", esp_err_to_name(err));
        httpd_stop(server); // so a retry starts from nothing
        server = NULL;
        return err;
    }

    ESP_LOGI(TAG, "HTTP server started on port %d", config.server_port);
    return ESP_OK;
}
