#include "bean_ota_verify.h"
#include <string.h>

void bean_ota_split_init(bean_ota_split_t *s, int (*commit)(const uint8_t *data, size_t len, void *arg), void *arg)
{
    memset(s, 0, sizeof(*s));
    s->commit = commit;
    s->arg    = arg;
}

// Keeps the first 16 bytes of the stream and checks the image header once they are
// all in. The check runs on the first 14 bytes that arrive (magic + chip id), the
// rest of the window only guards against a short read. Returns how many bytes of
// the stream it took.
static size_t feed_head(bean_ota_split_t *s, const uint8_t *data, size_t len)
{
    size_t copy = 0;
    if (s->head_len < sizeof(s->head))
    {
        copy = sizeof(s->head) - s->head_len;
        if (copy > len)
            copy = len;
        memcpy(s->head + s->head_len, data, copy);
        s->head_len += copy;
    }
    if (!s->head_checked && s->head_len >= 14)
    {
        s->head_checked = true;
        if (!bean_ota_header_ok(s->head, s->head_len))
        {
            s->failed = true;
            s->err    = OTA_ERR_HEADER;
        }
    }
    return copy;
}

// The rolling window holds the last OTA_SIG_LEN bytes of the stream, so the image
// is everything the window has already let out, in order. A chunk of `take` bytes
// always lets exactly `take` image bytes out:
//   take >= 64: the whole window leaves, plus the first take-64 bytes of the chunk;
//              the new window is the last 64 bytes of the chunk.
//   take <  64: the first `take` window bytes leave; the chunk joins the window.
int bean_ota_split_feed(bean_ota_split_t *s, const uint8_t *data, size_t len)
{
    if (s->failed)
        return s->err;
    if (len == 0)
        return OTA_OK;

    size_t head_take = feed_head(s, data, len);
    if (s->failed)
        return s->err;
    if (head_take > 0)
    {
        int rc = s->commit(data, head_take, s->arg); // the head bytes are image bytes too
        if (rc != 0)
        {
            s->failed = true;
            s->err    = rc;
            return rc;
        }
    }
    data += head_take; // the head bytes are consumed; the rest joins the rolling window
    len -= head_take;

    size_t off = 0;
    int rc;
    while (off < len)
    {
        if (s->tail_len < OTA_SIG_LEN)
        {
            size_t copy = OTA_SIG_LEN - s->tail_len;
            if (copy > len - off)
                copy = len - off;
            memcpy(s->tail + s->tail_len, data + off, copy);
            s->tail_len += copy;
            s->total += copy;
            off += copy;
            continue;
        }
        size_t take = len - off;
        if (take >= OTA_SIG_LEN)
        {
            rc = s->commit(s->tail, OTA_SIG_LEN, s->arg);
            if (rc == 0 && take > OTA_SIG_LEN)
                rc = s->commit(data + off, take - OTA_SIG_LEN, s->arg);
            if (rc != 0)
            {
                s->failed = true;
                s->err    = rc;
                return rc;
            }
            memcpy(s->tail, data + off + take - OTA_SIG_LEN, OTA_SIG_LEN);
        }
        else
        {
            rc = s->commit(s->tail, take, s->arg);
            if (rc != 0)
            {
                s->failed = true;
                s->err    = rc;
                return rc;
            }
            memmove(s->tail, s->tail + take, OTA_SIG_LEN - take);
            memcpy(s->tail + OTA_SIG_LEN - take, data + off, take);
        }
        s->total += take;
        off += take;
    }
    return OTA_OK;
}

int bean_ota_split_finish(bean_ota_split_t *s, const uint8_t **sig)
{
    if (s->failed)
        return s->err;
    if (s->tail_len < OTA_SIG_LEN)
    {
        s->failed = true;
        s->err    = OTA_ERR_SHORT;
        return OTA_ERR_SHORT;
    }
    *sig = s->tail;
    return OTA_OK;
}

bool bean_ota_header_ok(const uint8_t *head, size_t len)
{
    if (len < 14)
        return false;
    if (head[0] != OTA_IMG_MAGIC)
        return false;
    uint16_t chip_id = (uint16_t)(head[12] | ((uint16_t)head[13] << 8));
    return chip_id == OTA_CHIP_ID_ESP32S3;
}

int bean_ota_rs_to_der(const uint8_t rs[OTA_SIG_LEN], uint8_t *der, size_t der_cap, size_t *der_len)
{
    // Strip leading zero bytes, keep at least one; add a 0x00 when the high bit of
    // the first kept byte is set, so the INTEGER stays positive (canonical DER)
    size_t r_off = 0;
    while (r_off < OTA_SIG_LEN / 2 - 1 && rs[r_off] == 0)
        r_off++;
    size_t s_off = 0;
    while (s_off < OTA_SIG_LEN / 2 - 1 && rs[OTA_SIG_LEN / 2 + s_off] == 0)
        s_off++;
    size_t r_len = OTA_SIG_LEN / 2 - r_off;
    size_t s_len = OTA_SIG_LEN / 2 - s_off;
    size_t need =
      2 + (2 + r_len + (rs[r_off] & 0x80 ? 1 : 0)) + (2 + s_len + (rs[OTA_SIG_LEN / 2 + s_off] & 0x80 ? 1 : 0));
    if (der_cap < need)
        return -1;

    size_t o     = 0;
    der[o++]     = 0x30;
    der[o++]     = (uint8_t)(need - 2); // at most 70, so the short-form length fits in one byte
    size_t r_pad = (rs[r_off] & 0x80) ? 1 : 0; // the 0x00 prefix is content, so it counts in the INTEGER length
    der[o++]     = 0x02;
    der[o++]     = (uint8_t)(r_len + r_pad);
    if (r_pad)
        der[o++] = 0x00;
    memcpy(der + o, rs + r_off, r_len);
    o += r_len;
    size_t s_pad = (rs[OTA_SIG_LEN / 2 + s_off] & 0x80) ? 1 : 0;
    der[o++]     = 0x02;
    der[o++]     = (uint8_t)(s_len + s_pad);
    if (s_pad)
        der[o++] = 0x00;
    memcpy(der + o, rs + OTA_SIG_LEN / 2 + s_off, s_len);
    o += s_len;
    *der_len = o;
    return 0;
}