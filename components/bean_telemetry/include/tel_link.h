#pragma once
//
// tel_link.h — control of the craft over the radio (FSD 13.2, B41): the messages between the dongle and the craft.
//
// A request of the ground station goes to the web server of the craft itself, so the login, the arm code and the lock in
// flight are the same as over WiFi. This file is pure (no RTOS, no hardware): the craft, the dongle and the PC tests use
// the same code.
//
//   magic 0xB1 | type u8 | nonce 8 | counter u32 | part u8 | flags u8 | data 0..226 | MAC 8        little-endian
//
// MAC = HMAC-SHA256(SHA256("BeanOS control" + telemetry.key), everything before it), the first 8 bytes. Without
// telemetry.key there is no control over the radio.
//
// Replay: the craft makes a new random nonce at every start and takes every counter once, going up. The dongle asks for both
// with HELLO, and puts its own random number in it, so an old WELCOME is worth nothing either.

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

#define LINK_MAGIC       0xB1u
#define LINK_HEAD        16
#define LINK_MAC_LEN     8
#define LINK_FRAME       250 // one ESP-NOW frame
#define LINK_DATA        (LINK_FRAME - LINK_HEAD - LINK_MAC_LEN)
#define LINK_NONCE       8
#define LINK_LAST        0x01u // flags: the last part of this request or answer
#define LINK_REQUEST_MAX 6144 // method, path, session and body. The settings are about 1.6 kB

    enum
    {
        LINK_HELLO = 1, // dongle: nonce = its own random number
        LINK_WELCOME, // craft: the same nonce, counter = the last one used, data = the nonce of the craft
        LINK_REQUEST, // dongle: a part of "METHOD path\nsession\nbody"
        LINK_STALE, // craft: not carried out, start again with HELLO. nonce and counter of that part
        LINK_ANSWER // craft: counter = that of the last part of the request. The first 2 bytes of part 0 are the HTTP status
    };

    typedef struct
    {
        uint8_t type;
        uint8_t nonce[LINK_NONCE];
        uint32_t counter;
        uint8_t part;
        uint8_t flags;
        const uint8_t *data;
        size_t len;
    } link_msg_t;

    // The key for the MAC, another one than the LMK of ESP-NOW. false: no key, so no control
    bool link_key(const char *telemetry_key, uint8_t key[32]);

    void link_hmac(const uint8_t key[32], const uint8_t *data, size_t len, uint8_t out[32]);

    // -> length of the frame in out, 0 when the data does not fit
    size_t link_build(const uint8_t key[32], const link_msg_t *m, uint8_t out[LINK_FRAME]);

    // true: a whole frame with a good MAC. m->data points into frame
    bool link_parse(const uint8_t key[32], const uint8_t *frame, size_t len, link_msg_t *m);

    // The craft: puts the parts of a request together
    typedef struct
    {
        uint8_t nonce[LINK_NONCE];
        uint32_t last; // counter
        int next; // part, -1: no request is coming in
        char *text; // LINK_REQUEST_MAX + 1 bytes
        size_t used;
    } link_receiver_t;

    typedef enum
    {
        LINK_IGNORE, // seen before
        LINK_MORE, // a part, more to come
        LINK_READY, // text holds a whole request
        LINK_AGAIN, // answer with LINK_STALE: from before a restart, or a part is missing. Nothing is carried out
        LINK_TOO_LONG
    } link_step_t;

    link_step_t link_receive(link_receiver_t *r, const link_msg_t *m);

    // Splits "METHOD path\nsession\nbody" in place. false: not allowed over the radio, with the HTTP status and the reason
    typedef struct
    {
        const char *method, *path, *session, *body;
    } link_request_t;
    bool link_split(char *text, link_request_t *out, int *status, const char **why);

    // The answer of the web server, byte by byte. -> true when *body is set: this byte belongs to the body
    typedef struct
    {
        int status; // 0 until it is known
        bool in_body;
        long left; // bytes of the body still to come, -1: length not known
        char line[40];
        size_t used;
    } link_http_t;
    void link_http_start(link_http_t *h);
    bool link_http_feed(link_http_t *h, char c); // true: c is a byte of the body
    bool link_http_done(const link_http_t *h);

#ifdef __cplusplus
}
#endif
