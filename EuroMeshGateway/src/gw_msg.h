/*
 * gw_msg.h — Encrypted chat and command state machine (Linux side).
 *
 * Non-blocking and free of I/O: radio, clock, randomness and logs are all
 * reached through gw_msg_ops_t.  Used by the gateway and by emesh-msg daemon.
 *
 * now_ms is any monotonic millisecond counter.
 */

#ifndef GW_MSG_H
#define GW_MSG_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "emesh_app.h"
#include "emesh_secure.h"

#define GW_MSG_RX_SLOTS    4U       /* messages being reassembled at once  */
#define GW_MSG_RX_TIMEOUT  120000U  /* ms since the last fragment          */
#define GW_MSG_PEERS       8U       /* command sources remembered          */
#define GW_MSG_NAME_MAX    40U

typedef struct {
    /* Send a complete frame.  reply: answers a received frame.  False = try later. */
    bool     (*tx)(void *ctx, uint8_t *frame, uint8_t len, bool reply);
    /* ACK (nak_reason 0) or NAK a frame addressed to us. */
    void     (*send_ack)(void *ctx, const emesh_frame_header_t *req,
                         uint8_t nak_reason);
    uint64_t (*utc_ms)(void *ctx);
    bool     (*utc_valid)(void *ctx);
    bool     (*random)(void *ctx, uint8_t *buf, size_t len); /* /dev/urandom */
    uint16_t (*next_seq)(void *ctx);
    bool     (*inbox)(void *ctx, const char *line);   /* false = not stored  */
    void     (*status)(void *ctx, const char *line);
} gw_msg_ops_t;

typedef struct {
    bool     used;
    uint32_t src;
    uint16_t msg_id;
    uint8_t  count;
    uint16_t bitmap;
    uint32_t utc_s;
    float    rssi;
    float    snr;
    uint64_t last_ms;
    uint8_t  len[EMESH_CHAT_MAX_FRAGS];
    uint8_t  text[EMESH_CHAT_MAX_FRAGS][EMESH_CHAT_MAX_FRAG_TEXT];
} gw_msg_rx_t;

typedef enum { GW_MSG_OUT_IDLE, GW_MSG_OUT_CHAT, GW_MSG_OUT_CMD } gw_msg_out_t;

typedef struct {
    gw_msg_out_t kind;
    char         name[GW_MSG_NAME_MAX];
    uint32_t     dest;
    uint8_t      text[EMESH_CHAT_MAX_TEXT];
    size_t       len, off, next_off;
    uint16_t     msg_id;
    uint8_t      frag_idx, frag_count;
    uint32_t     utc_s;
    uint16_t     cmd_id;
    uint8_t      frame[EMESH_FRAME_HEADER_SIZE + EMESH_FRAME_MAX_PAYLOAD];
    uint8_t      frame_len;    /* 0 = next fragment not built yet */
    uint16_t     seq;
    uint8_t      sends;
    uint64_t     next_ms;
} gw_msg_pending_t;

typedef struct {
    bool     used;
    uint32_t src;
    uint32_t utc_s;            /* last accepted command */
    uint16_t cmd_id;
    uint8_t  frame[EMESH_FRAME_HEADER_SIZE + 64U];
    uint8_t  frame_len;
} gw_msg_peer_t;

typedef struct {
    uint32_t            my_id;
    bool                have_key;
    uint8_t             key[32];
    const gw_msg_ops_t *ops;
    void               *ctx;
    uint64_t            start_ms;
    uint32_t            last_cmd_utc;  /* last stamp we sent */
    gw_msg_pending_t    out;
    gw_msg_rx_t         rx[GW_MSG_RX_SLOTS];
    gw_msg_peer_t       peers[GW_MSG_PEERS];
    emesh_replay_t      replay;
} gw_msg_t;

/* key NULL: nothing is sent and every message is refused. */
void gw_msg_init(gw_msg_t *m, uint32_t my_id, const uint8_t *key,
                 const gw_msg_ops_t *ops, void *ctx, uint64_t now_ms);

/* True if a new outgoing message or command can be accepted. */
bool gw_msg_idle(const gw_msg_t *m);

/* dest may be EMESH_DEST_BROADCAST.  name labels the status.log line. */
bool gw_msg_send_text(gw_msg_t *m, uint32_t dest, const uint8_t *text,
                      size_t len, const char *name, uint64_t now_ms);
bool gw_msg_send_cmd(gw_msg_t *m, uint32_t dest, uint8_t cmd,
                     const uint8_t *args, uint8_t arg_len, const char *name,
                     uint64_t now_ms);

/*
 * A CHAT or COMMAND class DATA frame for us or broadcast; payload holds
 * hdr->length bytes.  Sends the ACK / NAK itself.
 */
void gw_msg_on_data(gw_msg_t *m, const emesh_frame_header_t *hdr,
                    const uint8_t *payload, float rssi, float snr,
                    uint64_t now_ms);
void gw_msg_on_ack(gw_msg_t *m, const emesh_frame_header_t *hdr,
                   const uint8_t *payload, uint64_t now_ms);
void gw_msg_tick(gw_msg_t *m, uint64_t now_ms);

#endif /* GW_MSG_H */
