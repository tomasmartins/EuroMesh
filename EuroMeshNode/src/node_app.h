/*
 * node_app.h — Watch chat and remote commands.
 *
 * Pure C: radio, clock, NVS, randomness and actuators are reached through
 * node_app_ops_t.  Nothing is transmitted unless ops->can_tx() is true (the
 * watch is registered), and nothing encrypted is sent or accepted without a key.
 *
 * now_ms is a millisecond counter and may wrap.
 */

#ifndef NODE_APP_H
#define NODE_APP_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "emesh_app.h"
#include "emesh_secure.h"
#include "emesh_telemetry.h"

#ifdef __cplusplus
extern "C" {
#endif

#define NODE_APP_HISTORY        8U
#define NODE_APP_TEXT          64U    /* ASCII characters kept per entry     */
#define NODE_APP_CMD_PEERS      4U
#define NODE_APP_CHAT_TRIES     8U
#define NODE_APP_INTERVAL_MIN  15U
#define NODE_APP_INTERVAL_MAX  3600U

/* NVS names (at most 15 characters). */
#define NODE_APP_NVS_BOOT      "boot"
#define NODE_APP_NVS_CMD_UTC   "cmd_utc"

typedef struct {
    /* Send a complete frame.  reply: answers a received frame.  False = later. */
    bool     (*send)(void *ctx, const uint8_t *frame, uint8_t len, bool reply);
    bool     (*can_tx)(void *ctx);                     /* registered          */
    uint64_t (*utc_ms)(void *ctx);                     /* 0 = no valid clock  */
    uint32_t (*random)(void *ctx);
    uint16_t (*next_seq)(void *ctx);
    bool     (*nvs_get_u32)(void *ctx, const char *name, uint32_t *v);
    bool     (*nvs_put_u32)(void *ctx, const char *name, uint32_t v);
    void     (*buzz)(void *ctx);
    void     (*set_interval)(void *ctx, uint16_t seconds);
    void     (*get_status)(void *ctx, emesh_telemetry_t *t, uint32_t *uptime_s);
} node_app_ops_t;

typedef struct {
    uint32_t from;
    uint32_t utc_s;                       /* 0 = sender had no clock */
    uint8_t  frag_idx, frag_count;
    char     text[NODE_APP_TEXT + 1U];
} node_app_msg_t;

typedef enum {
    NODE_APP_OUT_NONE = 0,
    NODE_APP_OUT_SENDING,
    NODE_APP_OUT_DELIVERED,
    NODE_APP_OUT_SENT,                    /* broadcast, not confirmed */
    NODE_APP_OUT_FAILED,                  /* no ACK, or cannot encrypt */
    NODE_APP_OUT_REJECTED                 /* NAK; see out_reason */
} node_app_out_t;

typedef struct {
    uint32_t src;                         /* 0 = free */
    uint32_t utc_s;                       /* last accepted command */
    uint16_t cmd_id;
    uint8_t  frame[EMESH_FRAME_HEADER_SIZE + 64U];
    uint8_t  frame_len;
} node_app_peer_t;

typedef struct {
    uint32_t              my_id;
    const node_app_ops_t *ops;
    void                 *ctx;
    bool                  have_key;
    uint8_t               key[32];

    /* Nonce = boot counter || message counter. */
    bool                  boot_ready, nvs_failed;
    uint32_t              boot, counter;

    emesh_replay_t        replay;
    uint32_t              cmd_floor;      /* commands must be newer than this */
    node_app_peer_t       peers[NODE_APP_CMD_PEERS];

    node_app_msg_t        history[NODE_APP_HISTORY];
    uint8_t               hist_head, hist_count;
    uint32_t              received;       /* entries ever added */

    node_app_out_t        out;
    uint8_t               out_reason;
    uint32_t              out_dest;
    uint16_t              out_seq;
    uint8_t               out_sends;
    uint32_t              out_next_ms;
    uint8_t               out_frame[EMESH_FRAME_HEADER_SIZE
                                    + EMESH_FRAME_MAX_PAYLOAD];
    uint8_t               out_len;
} node_app_t;

void node_app_init(node_app_t *a, uint32_t my_id, const node_app_ops_t *ops,
                   void *ctx);

/* key NULL forgets it.  Drops any pending message and cached result. */
void node_app_set_key(node_app_t *a, const uint8_t *key);

/*
 * Queue one short message (at most EMESH_CHAT_MAX_FRAG_TEXT bytes); dest may
 * be EMESH_DEST_BROADCAST.  False if not possible now.
 */
bool node_app_send_text(node_app_t *a, uint32_t dest, const char *text,
                        uint32_t now_ms);

/*
 * A DATA frame; payload holds hdr->length bytes.  Sends ACK / NAK / RESULT
 * itself.  Returns true if a new message was added to the history.
 */
bool node_app_on_data(node_app_t *a, const emesh_frame_header_t *hdr,
                      const uint8_t *payload, uint32_t now_ms);
void node_app_on_ack(node_app_t *a, const emesh_frame_header_t *hdr,
                     const uint8_t *payload);
void node_app_tick(node_app_t *a, uint32_t now_ms);

/* i = 0 is the newest entry; NULL if there is none. */
const node_app_msg_t *node_app_message(const node_app_t *a, unsigned i);

#ifdef __cplusplus
}
#endif

#endif /* NODE_APP_H */
