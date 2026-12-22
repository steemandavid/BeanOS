#include <string.h>
#include "bean_webui_ws.h"
#include "esp_log.h"
#include "lwip/sockets.h"

// Must cover httpd max_open_sockets (6) set in bean_webui_http.c
#define WEBUI_WS_SCAN_FDS 8

// The server task also handles a disarm, so one phone that went out of range may hold it up only briefly (S1)
#define WEBUI_WS_SEND_TIMEOUT_MS 300
// Clients have nothing to say here, so a longer message is refused (n3)
#define WEBUI_WS_MAX_FRAME 128

static const char *TAG = "BEAN_WEBUI_WS";

static httpd_handle_t server_handle = NULL;

// Sockets whose session is being closed, one bit per descriptor. Only used in the httpd task
static uint64_t closing;
#define FD_BIT(fd) (1ULL << ((fd) & 63))

typedef struct
{
    int fd;
    size_t len;
    char data[];
} ws_async_send_t;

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

// Runs after the close that was queued just before it; the descriptor can now be used again
static void ws_close_done(void *arg)
{
    closing &= ~FD_BIT((intptr_t)arg);
}

// Runs in the httpd task via httpd_queue_work, the safe context for socket writes
static void ws_async_send(void *arg)
{
    ws_async_send_t *msg = (ws_async_send_t *)arg;
    if (!(closing & FD_BIT(msg->fd)) && httpd_ws_get_fd_info(server_handle, msg->fd) == HTTPD_WS_CLIENT_WEBSOCKET)
    {
        const struct timeval timeout = { .tv_usec = WEBUI_WS_SEND_TIMEOUT_MS * 1000 };
        setsockopt(msg->fd, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));
        httpd_ws_frame_t frame = { .type = HTTPD_WS_TYPE_TEXT, .payload = (uint8_t *)msg->data, .len = msg->len };
        esp_err_t err          = httpd_ws_send_frame_async(server_handle, msg->fd, &frame);
        if (err != ESP_OK)
        {
            // Close at once: every next message would wait for the timeout again. The page connects again by itself.
            // Messages that are still in the queue for this client are skipped until the close is done
            ESP_LOGW(TAG, "Send to fd %d failed (%s), closing it", msg->fd, esp_err_to_name(err));
            closing |= FD_BIT(msg->fd);
            if (httpd_sess_trigger_close(server_handle, msg->fd) != ESP_OK ||
                httpd_queue_work(server_handle, ws_close_done, (void *)(intptr_t)msg->fd) != ESP_OK)
                closing &= ~FD_BIT(msg->fd); // the next failure tries again
        }
    }
    free(msg);
}

void bean_webui_ws_broadcast(const char *json, size_t len)
{
    int fds[WEBUI_WS_SCAN_FDS];
    size_t n = ws_client_fds(fds, WEBUI_WS_SCAN_FDS);

    for (size_t i = 0; i < n; i++)
    {
        ws_async_send_t *msg = malloc(sizeof(ws_async_send_t) + len);
        if (msg == NULL)
            return;
        msg->fd  = fds[i];
        msg->len = len;
        memcpy(msg->data, json, len);
        esp_err_t err = httpd_queue_work(server_handle, ws_async_send, msg);
        if (err != ESP_OK)
        {
            ESP_LOGW(TAG, "httpd_queue_work failed (%s), frame dropped", esp_err_to_name(err));
            free(msg);
        }
    }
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
