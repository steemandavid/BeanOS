// tel_control.c — control of the craft over the radio (FSD 13.2, B41). See tel_link.h for the messages.
//
// Every request goes to the web server of the craft itself, over the loopback address. So all rules are in one place: the
// login (SAF-11), the arm code (SAF-12) and what is refused in which phase. In a confirmed flight nothing is even read
// (TEL-09): the task then does no work next to the flight.

#include "tel_control.h"

#include "bean_flight.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "lwip/sockets.h"
#include "tel_link.h"
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CONTROL_PRIORITY 4 // below the web server (5), the recorder (6) and the telemetry (7)
#define CONTROL_STACK    5120
#define CONTROL_QUEUE    12
#define SEND_TRIES       6
#define ANSWER_MS        25000 // the results of a long log take several seconds

typedef struct
{
    uint8_t len;
    uint8_t data[LINK_FRAME];
} control_frame_t;

static const char *TAG = "BEAN_CTRL";
static QueueHandle_t received;
static uint8_t key[32];
static link_receiver_t receiver;

void tel_control_received(const uint8_t *data, size_t len)
{
    if (received == NULL || len > LINK_FRAME || data[0] != LINK_MAGIC)
        return;
    control_frame_t f = { .len = (uint8_t)len };
    memcpy(f.data, data, len);
    xQueueSend(received, &f, 0); // full: the part is missing, and the dongle hears that with the next one
}

static bool send_part(const link_msg_t *m)
{
    uint8_t frame[LINK_FRAME];
    size_t n = link_build(key, m, frame);
    for (int i = 0; i < SEND_TRIES; i++)
    {
        if (tel_send_confirmed(frame, n))
            return true;
        if (uxQueueMessagesWaiting(received) > 0)
            return false; // the dongle asks something new
        vTaskDelay(pdMS_TO_TICKS(20 * (i + 1)));
    }
    return false;
}

// The answer goes out while it comes in, so it needs no memory
typedef struct
{
    link_msg_t m;
    uint8_t data[LINK_DATA];
} answer_t;

static bool answer_byte(answer_t *a, uint8_t c)
{
    if (a->m.len == LINK_DATA)
    {
        a->m.data = a->data;
        if (a->m.part == 255 || !send_part(&a->m))
            return false;
        a->m.part++;
        a->m.len = 0;
    }
    a->data[a->m.len++] = c;
    return true;
}

static void answer_start(answer_t *a, uint32_t counter)
{
    memset(&a->m, 0, sizeof(a->m));
    a->m.type    = LINK_ANSWER;
    a->m.counter = counter;
    memcpy(a->m.nonce, receiver.nonce, LINK_NONCE);
}

static bool answer_end(answer_t *a)
{
    a->m.data  = a->data;
    a->m.flags = LINK_LAST;
    return send_part(&a->m);
}

static void refuse(uint32_t counter, int status, const char *why)
{
    char text[128];
    answer_t a;
    answer_start(&a, counter);
    int n = snprintf(text, sizeof(text), "%c%c{\"error\":\"%s\"}", status & 0xFF, status >> 8, why);
    // The status can hold a zero byte, so the length counts and not the end of the text
    for (int i = 0; i < n; i++)
        answer_byte(&a, (uint8_t)text[i]);
    answer_end(&a);
}

static bool send_all(int fd, const char *data, size_t len)
{
    while (len > 0)
    {
        int n = send(fd, data, len, 0);
        if (n <= 0)
            return false;
        data += n;
        len -= (size_t)n;
    }
    return true;
}

static int open_server(void)
{
    struct sockaddr_in to = { .sin_family = AF_INET, .sin_port = htons(80), .sin_addr.s_addr = htonl(INADDR_LOOPBACK) };
    int fd                = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0)
        return -1;
    const struct timeval wait = { .tv_usec = 100000 };
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &wait, sizeof(wait));
    const int on = 1;
    setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &on, sizeof(on));
    if (connect(fd, (struct sockaddr *)&to, sizeof(to)) == 0)
        return fd;
    close(fd);
    return -1;
}

static void carry_out(uint32_t counter)
{
    link_request_t q;
    int status;
    const char *why;
    if (!link_split(receiver.text, &q, &status, &why))
    {
        refuse(counter, status, why);
        return;
    }
    char head[420];
    int n = snprintf(
      head,
      sizeof(head),
      "%s %s HTTP/1.1\r\nHost: 127.0.0.1\r\nContent-Type: application/json\r\nContent-Length: %u\r\n%s%s%s\r\n",
      q.method,
      q.path,
      (unsigned)strlen(q.body),
      q.session[0] ? "X-Bean-Session: " : "",
      q.session,
      q.session[0] ? "\r\n" : "");
    int fd = open_server();
    if (fd < 0)
    {
        refuse(counter, 503, "the web server of the craft does not run");
        return;
    }
    static link_http_t h;
    static answer_t a;
    bool ok = n < (int)sizeof(head) && send_all(fd, head, (size_t)n) && send_all(fd, q.body, strlen(q.body));
    link_http_start(&h);
    answer_start(&a, counter);
    bool started = false, wanted = true;
    int64_t until = esp_timer_get_time() / 1000 + ANSWER_MS;
    while (ok && wanted && !link_http_done(&h))
    {
        char part[256];
        int got = recv(fd, part, sizeof(part), 0);
        if (got < 0 && (errno == EAGAIN || errno == EWOULDBLOCK))
        {
            // Something new, a disarm perhaps: nobody waits for this answer any more
            wanted = uxQueueMessagesWaiting(received) == 0;
            ok     = esp_timer_get_time() / 1000 < until;
            continue;
        }
        if (got <= 0)
            break; // closed: the end, when the server did not say how long the answer is
        for (int i = 0; i < got && wanted; i++)
        {
            bool body = link_http_feed(&h, part[i]);
            if (h.in_body && !started)
            {
                started = true;
                wanted  = answer_byte(&a, (uint8_t)(h.status & 0xFF)) && answer_byte(&a, (uint8_t)(h.status >> 8));
            }
            if (body && wanted)
                wanted = answer_byte(&a, (uint8_t)part[i]);
        }
    }
    close(fd);
    if (!wanted)
        return;
    if (!started)
        refuse(counter, 503, "no answer from the web server of the craft");
    else if (h.left <= 0)
        answer_end(&a); // otherwise a part is missing, and an answer that is not whole is no answer
}

static void handle(const control_frame_t *f)
{
    link_msg_t m;
    if (!link_parse(key, f->data, f->len, &m))
        return;
    bean_flight_status_t status;
    bean_flight_get_status(&status);
    if (bean_flight_in_flight(status.state)) // TEL-09
        return;
    if (m.type == LINK_HELLO)
    {
        link_msg_t w = { .type = LINK_WELCOME, .counter = receiver.last, .data = receiver.nonce, .len = LINK_NONCE };
        memcpy(w.nonce, m.nonce, LINK_NONCE);
        send_part(&w);
        return;
    }
    if (m.type != LINK_REQUEST)
        return;
    // Only there while a question comes in: 6 kB of the memory that the flight and WiFi need too
    if (receiver.text == NULL && (receiver.text = malloc(LINK_REQUEST_MAX + 1)) == NULL)
    {
        if (memcmp(m.nonce, receiver.nonce, LINK_NONCE) == 0 && m.counter > receiver.last)
            receiver.last = m.counter; // refused is refused, also for who sends it again later
        refuse(m.counter, 503, "the craft is out of memory");
        return;
    }
    switch (link_receive(&receiver, &m))
    {
    case LINK_READY:
        carry_out(m.counter);
        memset(receiver.text, 0, receiver.used); // it can hold a password
        break;
    case LINK_MORE:
    case LINK_IGNORE:
        if (receiver.next >= 0)
            return; // the rest of the question still comes
        break;
    case LINK_AGAIN:
    {
        link_msg_t s = { .type = LINK_STALE, .counter = m.counter };
        memcpy(s.nonce, m.nonce, LINK_NONCE);
        send_part(&s);
        break;
    }
    case LINK_TOO_LONG:
        refuse(m.counter, 413, "too long for the radio, use WiFi");
        break;
    }
    free(receiver.text);
    receiver.text = NULL;
    receiver.next = -1;
}

static void control_task(void *arg)
{
    (void)arg;
    static control_frame_t f;
    while (1)
        if (xQueueReceive(received, &f, portMAX_DELAY) == pdTRUE)
            handle(&f);
}

esp_err_t tel_control_start(const char *telemetry_key)
{
    if (received != NULL || !link_key(telemetry_key, key))
        return ESP_OK;
    esp_fill_random(receiver.nonce, sizeof(receiver.nonce)); // the radio is on, so this is really random
    receiver.next   = -1;
    QueueHandle_t q = xQueueCreate(CONTROL_QUEUE, sizeof(control_frame_t));
    if (q == NULL ||
        xTaskCreatePinnedToCore(control_task, "control", CONTROL_STACK, NULL, CONTROL_PRIORITY, NULL, 0) != pdPASS)
    {
        if (q != NULL)
            vQueueDelete(q);
        ESP_LOGE(TAG, "could not start the control over the radio");
        return ESP_ERR_NO_MEM;
    }
    received = q;
    ESP_LOGI(TAG, "control over the radio is on");
    return ESP_OK;
}
