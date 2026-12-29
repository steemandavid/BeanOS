// tel_link.c — see tel_link.h. Compiled into the craft, the dongle and the tests (tests/host/test_link.py)
#include "tel_link.h"
#include "tel_sha256.h"
#include <ctype.h>
#include <stdlib.h>
#include <string.h>

bool link_key(const char *telemetry_key, uint8_t key[32])
{
    static const char label[] = "BeanOS control";
    uint8_t text[sizeof(label) - 1 + 64];
    size_t n = telemetry_key == NULL ? 0 : strlen(telemetry_key);
    memset(key, 0, 32);
    if (n == 0 || n > 64)
        return false;
    memcpy(text, label, sizeof(label) - 1);
    memcpy(text + sizeof(label) - 1, telemetry_key, n);
    tel_sha256(text, sizeof(label) - 1 + n, key);
    return true;
}

void link_hmac(const uint8_t key[32], const uint8_t *data, size_t len, uint8_t out[32])
{
    uint8_t inner[64 + LINK_FRAME], outer[64 + 32];
    if (len > LINK_FRAME)
        len = LINK_FRAME;
    memset(inner, 0x36, 64);
    memset(outer, 0x5C, 64);
    for (int i = 0; i < 32; i++)
    {
        inner[i] ^= key[i];
        outer[i] ^= key[i];
    }
    memcpy(inner + 64, data, len);
    tel_sha256(inner, 64 + len, outer + 64);
    tel_sha256(outer, sizeof(outer), out);
}

size_t link_build(const uint8_t key[32], const link_msg_t *m, uint8_t out[LINK_FRAME])
{
    if (m->len > LINK_DATA)
        return 0;
    out[0] = LINK_MAGIC;
    out[1] = m->type;
    memcpy(out + 2, m->nonce, LINK_NONCE);
    for (int i = 0; i < 4; i++)
        out[10 + i] = (uint8_t)(m->counter >> (8 * i));
    out[14] = m->part;
    out[15] = m->flags;
    if (m->len > 0)
        memcpy(out + LINK_HEAD, m->data, m->len);
    uint8_t mac[32];
    link_hmac(key, out, LINK_HEAD + m->len, mac);
    memcpy(out + LINK_HEAD + m->len, mac, LINK_MAC_LEN);
    return LINK_HEAD + m->len + LINK_MAC_LEN;
}

bool link_parse(const uint8_t key[32], const uint8_t *frame, size_t len, link_msg_t *m)
{
    if (len < LINK_HEAD + LINK_MAC_LEN || len > LINK_FRAME || frame[0] != LINK_MAGIC)
        return false;
    uint8_t mac[32], differs = 0;
    link_hmac(key, frame, len - LINK_MAC_LEN, mac);
    for (int i = 0; i < LINK_MAC_LEN; i++) // always all bytes: the time says nothing about the right value
        differs |= mac[i] ^ frame[len - LINK_MAC_LEN + (size_t)i];
    if (differs != 0)
        return false;
    m->type = frame[1];
    memcpy(m->nonce, frame + 2, LINK_NONCE);
    m->counter = 0;
    for (int i = 0; i < 4; i++)
        m->counter |= (uint32_t)frame[10 + i] << (8 * i);
    m->part  = frame[14];
    m->flags = frame[15];
    m->data  = frame + LINK_HEAD;
    m->len   = len - LINK_HEAD - LINK_MAC_LEN;
    return true;
}

link_step_t link_receive(link_receiver_t *r, const link_msg_t *m)
{
    if (memcmp(m->nonce, r->nonce, LINK_NONCE) != 0)
        return LINK_AGAIN;
    if (m->counter <= r->last)
        return LINK_IGNORE;
    r->last = m->counter;
    if (m->part == 0)
    {
        r->next = 0;
        r->used = 0;
    }
    if (r->next < 0 || m->part != r->next)
    {
        r->next = -1;
        return LINK_AGAIN;
    }
    if (r->used + m->len > LINK_REQUEST_MAX)
    {
        r->next = -1;
        return LINK_TOO_LONG;
    }
    memcpy(r->text + r->used, m->data, m->len);
    r->used += m->len;
    r->next++;
    if ((m->flags & LINK_LAST) == 0)
        return LINK_MORE;
    r->next          = -1;
    r->text[r->used] = '\0';
    return LINK_READY;
}

static bool one_of(const char *s, const char *a, const char *b, const char *c)
{
    return strcmp(s, a) == 0 || strcmp(s, b) == 0 || strcmp(s, c) == 0;
}

bool link_split(char *text, link_request_t *out, int *status, const char **why)
{
    *status    = 400;
    *why       = "not a request";
    char *path = strchr(text, ' '), *session = path ? strchr(path, '\n') : NULL,
         *body = session ? strchr(session + 1, '\n') : NULL;
    if (body == NULL)
        return false;
    *path++ = *session++ = *body++ = '\0';
    if (!one_of(text, "GET", "POST", "DELETE") || strncmp(path, "/api/", 5) != 0 || strlen(path) > 200 ||
        strlen(session) > 64)
        return false;
    // These end up in the lines of an HTTP request
    for (const char *p = path; *p; p++)
        if (*p <= ' ' || *p >= 127)
            return false;
    for (const char *p = session; *p; p++)
        if (!isalnum((unsigned char)*p))
            return false;
    if (strncmp(path, "/api/ota", 8) == 0 || strncmp(path, "/api/logs/download", 18) == 0)
    {
        *status = 403;
        *why    = "too large for the radio, use WiFi or USB";
        return false;
    }
    *out = (link_request_t){ .method = text, .path = path, .session = session, .body = body };
    return true;
}

void link_http_start(link_http_t *h)
{
    memset(h, 0, sizeof(*h));
    h->left = -1;
}

bool link_http_feed(link_http_t *h, char c)
{
    if (h->in_body)
    {
        if (h->left == 0)
            return false;
        if (h->left > 0)
            h->left--;
        return true;
    }
    if (c == '\r')
        return false;
    if (c != '\n')
    {
        if (h->used < sizeof(h->line) - 1)
            h->line[h->used++] = (char)tolower((unsigned char)c);
        return false;
    }
    h->line[h->used] = '\0';
    if (h->used == 0)
        h->in_body = h->status != 0;
    else if (h->status == 0 && strncmp(h->line, "http/1.", 7) == 0 && h->used > 9)
        h->status = atoi(h->line + 9);
    else if (strncmp(h->line, "content-length:", 15) == 0)
        h->left = atol(h->line + 15);
    h->used = 0;
    return false;
}

bool link_http_done(const link_http_t *h)
{
    return h->in_body && h->left == 0;
}
