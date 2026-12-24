/*
 * emesh_app.h — Chat and command plaintext formats, text helpers, replay ring.
 *
 * These are the plaintexts carried inside the emesh_secure.h envelope.
 *
 * CHAT_TEXT:    [utc_s LE4][msg_id LE2][frag = idx<<4 | (count-1)][UTF-8 text]
 * CMD_REQUEST:  [utc_s LE4][cmd_id LE2][cmd][arg_len][args]
 * CMD_RESULT:   [utc_s LE4][cmd_id LE2][status][len][data]
 */

#ifndef EMESH_APP_H
#define EMESH_APP_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define EMESH_CHAT_HEADER_SIZE   7U
#define EMESH_CHAT_MAX_FRAG_TEXT 207U    /* 214 - 7                          */
#define EMESH_CHAT_MAX_TEXT      2048U   /* whole message                    */
/*
 * The count field allows 16 fragments.  2048 bytes need 10, or 11 when
 * character boundaries leave fragments short.
 */
#define EMESH_CHAT_MAX_FRAGS     16U

#define EMESH_CMD_HEADER_SIZE    8U
#define EMESH_CMD_MAX_DATA       206U    /* 214 - 8                          */

#define EMESH_CMD_PING           1U
#define EMESH_CMD_STATUS         2U      /* -> [telemetry 5][uptime_s LE4]   */
#define EMESH_CMD_SET_INTERVAL   3U      /* [sec LE2]                        */
#define EMESH_CMD_BUZZ           4U

#define EMESH_CMD_OK             0U
#define EMESH_CMD_UNSUPPORTED    1U
#define EMESH_CMD_BAD_ARG        2U

typedef struct {
    uint32_t       utc_s;      /* 0 = sender has no clock          */
    uint16_t       msg_id;
    uint8_t        frag_idx;   /* 0 .. frag_count-1                */
    uint8_t        frag_count; /* 1 .. 16                          */
    const uint8_t *text;       /* not NUL-terminated               */
    uint8_t        text_len;   /* 1 .. 207                         */
} emesh_chat_t;

/* Request and result share a layout: code is cmd or status. */
typedef struct {
    uint32_t       utc_s;
    uint16_t       cmd_id;
    uint8_t        code;
    const uint8_t *data;
    uint8_t        data_len;
} emesh_cmd_t;

/* Encoders return the bytes written, or 0 on invalid input / no room. */
uint8_t emesh_chat_encode(const emesh_chat_t *c, uint8_t *buf, size_t cap);
uint8_t emesh_cmd_encode(const emesh_cmd_t *c, uint8_t *buf, size_t cap);

/* Decoders are strict about lengths; text/data point into buf. */
bool emesh_chat_decode(const uint8_t *buf, size_t len, emesh_chat_t *out);
bool emesh_cmd_decode(const uint8_t *buf, size_t len, emesh_cmd_t *out);

/*
 * Length of the largest prefix of s, at most n bytes, that does not cut a
 * UTF-8 character.  Invalid input with no boundary is cut at n.
 */
size_t emesh_utf8_split(const uint8_t *s, size_t len, size_t n);

/*
 * Reduce UTF-8 to printable ASCII: Latin-1 letters lose their accents, other
 * non-ASCII becomes '?', control characters become spaces.  Writes at most
 * cap-1 characters plus NUL; returns the number of characters.
 */
size_t emesh_utf8_to_ascii(const uint8_t *in, size_t len, char *out, size_t cap);

/* ── Replay ring: the last 32 (src, nonce8) accepted ────────────────────── */
#define EMESH_REPLAY_SIZE 32U

typedef struct {
    uint32_t src[EMESH_REPLAY_SIZE];
    uint8_t  nonce[EMESH_REPLAY_SIZE][8];
    uint8_t  head;
    uint8_t  count;
} emesh_replay_t;

void emesh_replay_init(emesh_replay_t *r);
bool emesh_replay_seen(const emesh_replay_t *r, uint32_t src,
                       const uint8_t nonce8[8]);
/* Record only after the frame has authenticated and been stored. */
void emesh_replay_add(emesh_replay_t *r, uint32_t src,
                      const uint8_t nonce8[8]);

#ifdef __cplusplus
}
#endif

#endif /* EMESH_APP_H */
