#include <string.h>
#include "bean_webui_ws.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "lwip/sockets.h"

// Must cover httpd max_open_sockets (6) set in bean_webui_http.c
#define WEBUI_WS_SCAN_FDS 8

// The server task also handles a disarm, so one phone that went out of range may hold it up only briefly (S1)
#define WEBUI_WS_SEND_TIMEOUT_MS 300
// Clients have nothing to say here, so a longer message is refused (n3)
#define WEBUI_WS_MAX_FRAME 128

static const char *TAG = "BEAN_WEBUI_WS";

static httpd_handle_t server_handle = NULL;

// The newest message, for all clients. One buffer and at most one queued job: a queued job can be lost without an error
// when the server is busy (its control socket holds only a few). With memory allocated per message, that memory was lost
// too, until the device had no network any more
#define WEBUI_WS_LOST_MS 3000 // a job that did not run after this was lost
static char latest[WEBUI_WS_MAX_MESSAGE];
static size_t latest_len;
static bool job_queued;
static int64_t job_queued_ms;
static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;

// In IDF 6 the /ws uri handler is NOT invoked on handshake (only for incoming
// data frames), so clients cannot be tracked by registration. Instead httpd
// itself is the source of truth: scan its client list for handshaked sockets.
static size_t ws_client_fds(int *fds, size_t max)
{
    int all[WEBUI_WS_SCAN_FDS];
    size_t count = WEBUI_WS_SCAN_FDS;
    if (server_handle == NULL || httpd_get_client_list(server_handle, &count, all) != ESP_OK)
        return 0;

    size_t n = 0;
    for (size_t i = 0; i < count && n < max; i++)
    {
        if (httpd_ws_get_fd_info(server_handle, all[i]) == HTTPD_WS_CLIENT_WEBSOCKET)
            fds[n++] = all[i];
    }
    return n;
}

bool bean_webui_ws_has_clients(void)
{
    int fds[WEBUI_WS_SCAN_FDS];
    return ws_client_fds(fds, WEBUI_WS_SCAN_FDS) > 0;
}

// Runs in the httpd task via httpd_queue_work, the safe context for socket writes
static void ws_send_latest(void *arg)
{
    (void)arg;
    char data[WEBUI_WS_MAX_MESSAGE];
    taskENTER_CRITICAL(&lock);
    size_t len = latest_len;
    memcpy(data, latest, len);
    job_queued = false;
    taskEXIT_CRITICAL(&lock);

    int fds[WEBUI_WS_SCAN_FDS];
    size_t n = ws_client_fds(fds, WEBUI_WS_SCAN_FDS);
    for (size_t i = 0; i < n; i++)
    {
        const struct timeval timeout = { .tv_usec = WEBUI_WS_SEND_TIMEOUT_MS * 1000 };
        setsockopt(fds[i], SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));
        httpd_ws_frame_t frame = { .type = HTTPD_WS_TYPE_TEXT, .payload = (uint8_t *)data, .len = len };
        esp_err_t err          = httpd_ws_send_frame_async(server_handle, fds[i], &frame);
        if (err != ESP_OK)
        {
            // Close at once: every next message would wait for the timeout again. The page connects again by itself.
            // Not httpd_sess_trigger_close(): that can hit a new client in the same place (see session_opened)
            ESP_LOGW(TAG, "Send to fd %d failed (%s), closing it", fds[i], esp_err_to_name(err));
            shutdown(fds[i], SHUT_RDWR);
        }
    }
}

void bean_webui_ws_broadcast(const char *json, size_t len)
{
    if (len > sizeof(latest) || server_handle == NULL)
        return;
    int64_t now = esp_timer_get_time() / 1000;
    taskENTER_CRITICAL(&lock);
    memcpy(latest, json, len);
    latest_len = len;
    bool queue = !job_queued || now - job_queued_ms > WEBUI_WS_LOST_MS;
    if (queue)
    {
        job_queued    = true;
        job_queued_ms = now;
    }
    taskEXIT_CRITICAL(&lock);
    if (queue && httpd_queue_work(server_handle, ws_send_latest, NULL) != ESP_OK)
        ESP_LOGW(TAG, "Live data could not be queued, trying again later");
}

// Only called for incoming data frames; telemetry is push-only and commands go
// over REST, so drain and ignore (control frames are handled by httpd itself)
static esp_err_t ws_handler(httpd_req_t *req)
{
    httpd_ws_frame_t frame = { 0 };
    esp_err_t ret          = httpd_ws_recv_frame(req, &frame, 0);
    if (ret != ESP_OK)
        return ret;
    if (frame.len > WEBUI_WS_MAX_FRAME)
    {
        ESP_LOGW(TAG, "Message of %u bytes refused", (unsigned)frame.len);
        return ESP_ERR_INVALID_SIZE; // httpd closes the session
    }
    if (frame.len > 0)
    {
        uint8_t buf[WEBUI_WS_MAX_FRAME];
        frame.payload = buf;
        ret           = httpd_ws_recv_frame(req, &frame, sizeof(buf));
    }
    return ret;
}

esp_err_t bean_webui_ws_register(httpd_handle_t server)
{
    server_handle = server;

    const httpd_uri_t ws_uri = {
        .uri          = "/ws",
        .method       = HTTP_GET,
        .handler      = ws_handler,
        .is_websocket = true,
    };
    return httpd_register_uri_handler(server, &ws_uri);
}
