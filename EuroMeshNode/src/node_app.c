/*
 * node_app.c — see node_app.h.
 */

#include "node_app.h"

#include <string.h>

#include "ack_packet.h"

#define TX_TTL           7U
#define RETRY_MS         5000UL  /* must exceed the 3 s dedup hold */
#define BCAST_REPEAT_MS  4000UL
#define JITTER_MS        2000UL
#define BUSY_RETRY_MS     100UL
#define CHAT_STALE_S      600U
#define CMD_WINDOW_S      120U

static uint32_t utc_s(node_app_t *a)
{
    return (uint32_t)(a->ops->utc_ms(a->ctx) / 1000U);
}

static bool too_far(uint32_t x, uint32_t y, uint32_t limit)
{
    return (x > y ? x - y : y - x) > limit;
}

/* The boot counter must be stored before the first nonce of a boot is used. */
static bool nonce_ready(node_app_t *a)
{
    uint32_t v;

    if (a->boot_ready || a->nvs_failed) {
        return a->boot_ready;
    }
    if (!a->ops->nvs_get_u32(a->ctx, NODE_APP_NVS_BOOT, &v)) {
        v = a->ops->random(a->ctx);
    }
    v++;
    if (!a->ops->nvs_put_u32(a->ctx, NODE_APP_NVS_BOOT, v)) {
        a->nvs_failed = true;
        return false;
    }
    a->boot       = v;
    a->boot_ready = true;
    return true;
}

/* Build an encrypted DATA frame.  Returns its length, 0 = not possible. */
static uint8_t seal_frame(node_app_t *a, uint8_t *frame, uint32_t dest,
                          uint8_t flags, uint8_t ttl, uint16_t op,
                          const uint8_t *pt, uint8_t pt_len)
{
    emesh_frame_header_t h;
    uint8_t              nonce[EMESH_SECURE_NONCE8];
    uint8_t              len;
    unsigned             i;

    if (!a->have_key || !nonce_ready(a)) {
        return 0U;
    }
    a->counter++;
    for (i = 0U; i < 4U; i++) {
        nonce[i]      = (uint8_t)(a->boot >> (8U * i));
        nonce[4U + i] = (uint8_t)(a->counter >> (8U * i));
    }
    memset(&h, 0, sizeof(h));
    h.type    = EMESH_PACKET_TYPE_DATA;
    h.flags   = flags;
    h.ttl     = ttl;
    h.src_id  = a->my_id;
    h.dest_id = dest;
    h.seq     = a->ops->next_seq(a->ctx);
    h.op      = op;
    len = emesh_secure_seal(a->key, nonce, &h, pt, pt_len,
                            frame + EMESH_FRAME_HEADER_SIZE);
    if (len == 0U) {
        return 0U;
    }
    emesh_frame_encode_header(&h, frame);
    return (uint8_t)(EMESH_FRAME_HEADER_SIZE + len);
}

/* TTL for an answer: hops travelled + 1. */
static uint8_t reply_ttl(const emesh_frame_header_t *req)
{
    return (uint8_t)(req->ttl < TX_TTL ? TX_TTL - req->ttl + 1U : 1U);
}

static void send_ack(node_app_t *a, const emesh_frame_header_t *req,
                     uint8_t reason)
{
    uint8_t              frame[EMESH_FRAME_HEADER_SIZE + 8U];
    emesh_frame_header_t h;
    emesh_ack_packet_t   ack;
    size_t               len = 0U;

    memset(&ack, 0, sizeof(ack));
    ack.acked_seq  = req->seq;
    ack.nak_reason = reason;
    ack.flags      = reason != 0U ? EMESH_ACK_FLAG_NAK : 0U;
    if (!emesh_ack_encode(&ack, frame + EMESH_FRAME_HEADER_SIZE,
                          sizeof(frame) - EMESH_FRAME_HEADER_SIZE, &len)) {
        return;
    }
    memset(&h, 0, sizeof(h));
    h.type    = EMESH_PACKET_TYPE_ACK;
    h.flags   = reason != 0U ? EMESH_FRAME_FLAG_NAK : 0U;
    h.ttl     = reply_ttl(req);
    h.src_id  = a->my_id;
    h.dest_id = req->src_id;
    h.seq     = a->ops->next_seq(a->ctx);
    h.op      = EMESH_OP(EMESH_OP_CLASS_MESH, 0x00U);
    h.length  = (uint8_t)len;
    emesh_frame_encode_header(&h, frame);
    (void)a->ops->send(a->ctx, frame,
                       (uint8_t)(EMESH_FRAME_HEADER_SIZE + len), true);
}

void node_app_init(node_app_t *a, uint32_t my_id, const node_app_ops_t *ops,
                   void *ctx)
{
    memset(a, 0, sizeof(*a));
    a->my_id = my_id;
    a->ops   = ops;
    a->ctx   = ctx;
    emesh_replay_init(&a->replay);
    if (!ops->nvs_get_u32(ctx, NODE_APP_NVS_CMD_UTC, &a->cmd_floor)) {
        a->cmd_floor = 0U;
    }
}

void node_app_set_key(node_app_t *a, const uint8_t *key)
{
    unsigned i;

    memset(a->key, 0, sizeof(a->key));
    a->have_key = key != NULL;
    if (key != NULL) {
        memcpy(a->key, key, sizeof(a->key));
    }
    a->out = NODE_APP_OUT_NONE;
    for (i = 0U; i < NODE_APP_CMD_PEERS; i++) {
        a->peers[i].frame_len = 0U;
    }
}

/* ── Outgoing ────────────────────────────────────────────────────────────── */

bool node_app_send_text(node_app_t *a, uint32_t dest, const char *text,
                        uint32_t now_ms)
{
    emesh_chat_t c;
    uint8_t      pt[EMESH_SECURE_MAX_PLAIN];
    size_t       len = strlen(text);
    uint8_t      n;

    if (!a->have_key || a->out == NODE_APP_OUT_SENDING || len == 0U
        || len > EMESH_CHAT_MAX_FRAG_TEXT || !a->ops->can_tx(a->ctx)) {
        return false;
    }
    c.utc_s      = utc_s(a);
    c.msg_id     = (uint16_t)a->ops->random(a->ctx);
    c.frag_idx   = 0U;
    c.frag_count = 1U;
    c.text       = (const uint8_t *)text;
    c.text_len   = (uint8_t)len;
    n = emesh_chat_encode(&c, pt, sizeof(pt));
    if (n == 0U) {
        return false;
    }
    a->out_len = seal_frame(a, a->out_frame, dest,
                            dest == EMESH_DEST_BROADCAST
                                ? EMESH_FRAME_FLAG_BROADCAST
                                : EMESH_FRAME_FLAG_ACK_REQUEST,
                            TX_TTL, EMESH_OP_CHAT_TEXT, pt, n);
    if (a->out_len == 0U) {
        a->out = NODE_APP_OUT_FAILED;
        return false;
    }
    {
        emesh_frame_header_t h;
        emesh_frame_decode_header(a->out_frame, &h);
        a->out_seq = h.seq;
    }
    a->out         = NODE_APP_OUT_SENDING;
    a->out_dest    = dest;
    a->out_sends   = 0U;
    a->out_next_ms = now_ms;
    return true;
}

void node_app_tick(node_app_t *a, uint32_t now_ms)
{
    bool bcast = a->out_dest == EMESH_DEST_BROADCAST;

    if (a->out != NODE_APP_OUT_SENDING
        || (int32_t)(now_ms - a->out_next_ms) < 0) {
        return;
    }
    if (a->out_sends >= (bcast ? 2U : NODE_APP_CHAT_TRIES)) {
        a->out = bcast ? NODE_APP_OUT_SENT : NODE_APP_OUT_FAILED;
        return;
    }
    if (!a->ops->can_tx(a->ctx)
        || !a->ops->send(a->ctx, a->out_frame, a->out_len, false)) {
        a->out_next_ms = now_ms + BUSY_RETRY_MS;
        return;
    }
    a->out_sends++;
    a->out_next_ms = now_ms + (bcast ? BCAST_REPEAT_MS : RETRY_MS)
                     + a->ops->random(a->ctx) % JITTER_MS;
}

void node_app_on_ack(node_app_t *a, const emesh_frame_header_t *hdr,
                     const uint8_t *payload)
{
    emesh_ack_packet_t ack;

    if (a->out != NODE_APP_OUT_SENDING || a->out_sends == 0U
        || a->out_dest == EMESH_DEST_BROADCAST || hdr->src_id != a->out_dest
        || hdr->dest_id != a->my_id
        || !emesh_ack_decode(&ack, payload, hdr->length, NULL)
        || ack.acked_seq != a->out_seq) {
        return;
    }
    if ((ack.flags & EMESH_ACK_FLAG_NAK) != 0U) {
        a->out        = NODE_APP_OUT_REJECTED;
        a->out_reason = ack.nak_reason;
    } else {
        a->out = NODE_APP_OUT_DELIVERED;
    }
}

/* ── Incoming chat ───────────────────────────────────────────────────────── */

const node_app_msg_t *node_app_message(const node_app_t *a, unsigned i)
{
    if (i >= a->hist_count) {
        return NULL;
    }
    return &a->history[(a->hist_head + NODE_APP_HISTORY - 1U - i)
                       % NODE_APP_HISTORY];
}

/* Returns the NAK reason, 0 = stored. */
static uint8_t take_chat(node_app_t *a, uint32_t src, const uint8_t *pt,
                         uint8_t pt_len)
{
    emesh_chat_t    c;
    node_app_msg_t *m;
    uint32_t        now_s;

    if (!emesh_chat_decode(pt, pt_len, &c)) {
        return EMESH_NAK_BAD_FORMAT;
    }
    now_s = utc_s(a);
    if (now_s != 0U && c.utc_s != 0U && too_far(now_s, c.utc_s, CHAT_STALE_S)) {
        return EMESH_NAK_STALE;
    }
    m = &a->history[a->hist_head];
    m->from       = src;
    m->utc_s      = c.utc_s;
    m->frag_idx   = c.frag_idx;
    m->frag_count = c.frag_count;
    (void)emesh_utf8_to_ascii(c.text, c.text_len, m->text, sizeof(m->text));
    a->hist_head = (uint8_t)((a->hist_head + 1U) % NODE_APP_HISTORY);
    if (a->hist_count < NODE_APP_HISTORY) {
        a->hist_count++;
    }
    a->received++;
    return 0U;
}

/* ── Commands ────────────────────────────────────────────────────────────── */

static node_app_peer_t *find_peer(node_app_t *a, uint32_t src)
{
    unsigned i;

    for (i = 0U; i < NODE_APP_CMD_PEERS; i++) {
        if (a->peers[i].src == src) {
            return &a->peers[i];
        }
    }
    return NULL;
}

/* A free entry, or the one with the oldest command. */
static node_app_peer_t *new_peer(node_app_t *a, uint32_t src)
{
    node_app_peer_t *p = &a->peers[0];
    unsigned         i;

    for (i = 0U; i < NODE_APP_CMD_PEERS; i++) {
        if (a->peers[i].src == 0U) {
            p = &a->peers[i];
            break;
        }
        if (a->peers[i].utc_s < p->utc_s) {
            p = &a->peers[i];
        }
    }
    /* A forgotten source must still not be able to replay. */
    if (p->src != 0U && p->utc_s > a->cmd_floor) {
        a->cmd_floor = p->utc_s;
    }
    memset(p, 0, sizeof(*p));
    p->src = src;
    return p;
}

static void take_request(node_app_t *a, const emesh_frame_header_t *hdr,
                         const uint8_t *pt, uint8_t pt_len)
{
    emesh_cmd_t      req, res;
    node_app_peer_t *p;
    uint8_t          data[EMESH_TELEM_PAYLOAD_SIZE + 4U];
    uint8_t          out[EMESH_CMD_HEADER_SIZE + sizeof(data)];
    uint32_t         now_s, last;
    uint16_t         sec = 0U;
    uint8_t          n;

    if (!emesh_cmd_decode(pt, pt_len, &req)) {
        return;
    }
    p = find_peer(a, hdr->src_id);

    /* A retry of the last request: same answer, nothing executed again. */
    if (p != NULL && p->utc_s == req.utc_s && p->cmd_id == req.cmd_id) {
        if (p->frame_len != 0U) {
            (void)a->ops->send(a->ctx, p->frame, p->frame_len, true);
        }
        return;
    }
    now_s = utc_s(a);
    last  = p != NULL ? p->utc_s : a->cmd_floor;
    if (now_s == 0U || req.utc_s == 0U
        || too_far(now_s, req.utc_s, CMD_WINDOW_S) || req.utc_s <= last) {
        return;
    }
    /* Do not act if the answer cannot be sealed or the replay time kept. */
    if (!nonce_ready(a)
        || !a->ops->nvs_put_u32(a->ctx, NODE_APP_NVS_CMD_UTC,
                                req.utc_s > a->cmd_floor ? req.utc_s
                                                         : a->cmd_floor)) {
        return;
    }

    res.utc_s    = now_s;
    res.cmd_id   = req.cmd_id;
    res.code     = EMESH_CMD_OK;
    res.data     = data;
    res.data_len = 0U;
    switch (req.code) {
    case EMESH_CMD_PING:
    case EMESH_CMD_BUZZ:
    case EMESH_CMD_STATUS:
        if (req.data_len != 0U) {
            res.code = EMESH_CMD_BAD_ARG;
        } else if (req.code == EMESH_CMD_BUZZ) {
            a->ops->buzz(a->ctx);
        } else if (req.code == EMESH_CMD_STATUS) {
            emesh_telemetry_t t = { 0, 0, 0 };
            uint32_t          up = 0U;
            unsigned          i;

            a->ops->get_status(a->ctx, &t, &up);
            emesh_telemetry_encode(&t, data);
            for (i = 0U; i < 4U; i++) {
                data[EMESH_TELEM_PAYLOAD_SIZE + i] = (uint8_t)(up >> (8U * i));
            }
            res.data_len = (uint8_t)sizeof(data);
        }
        break;
    case EMESH_CMD_SET_INTERVAL:
        if (req.data_len != 2U) {
            res.code = EMESH_CMD_BAD_ARG;
            break;
        }
        sec = (uint16_t)(req.data[0] | (req.data[1] << 8));
        if (sec < NODE_APP_INTERVAL_MIN) sec = NODE_APP_INTERVAL_MIN;
        if (sec > NODE_APP_INTERVAL_MAX) sec = NODE_APP_INTERVAL_MAX;
        a->ops->set_interval(a->ctx, sec);
        break;
    default:
        res.code = EMESH_CMD_UNSUPPORTED;
        break;
    }

    if (p == NULL) {
        p = new_peer(a, hdr->src_id);
    }
    p->utc_s  = req.utc_s;
    p->cmd_id = req.cmd_id;
    n = emesh_cmd_encode(&res, out, sizeof(out));
    p->frame_len = seal_frame(a, p->frame, hdr->src_id, 0U, reply_ttl(hdr),
                              EMESH_OP_CMD_RESULT, out, n);
    if (p->frame_len != 0U) {
        /* If it cannot go now, the requester's retry gets the cached copy. */
        (void)a->ops->send(a->ctx, p->frame, p->frame_len, true);
    }
}

/* ── Dispatch ────────────────────────────────────────────────────────────── */

bool node_app_on_data(node_app_t *a, const emesh_frame_header_t *hdr,
                      const uint8_t *payload, uint32_t now_ms)
{
    uint8_t pt[EMESH_SECURE_MAX_PLAIN];
    uint8_t pt_len = 0U;
    uint8_t reason = 0U;
    bool    mine   = hdr->dest_id == a->my_id;
    bool    added  = false;

    (void)now_ms;
    if ((!mine && hdr->dest_id != EMESH_DEST_BROADCAST)
        || hdr->type != EMESH_PACKET_TYPE_DATA || hdr->src_id == a->my_id
        || hdr->src_id == 0U || hdr->src_id == EMESH_DEST_BROADCAST) {
        return false;
    }

    if (hdr->op != EMESH_OP_CHAT_TEXT && hdr->op != EMESH_OP_CMD_REQUEST) {
        /* The watch sends no commands, so results are of no interest. */
        if (hdr->op == EMESH_OP_CMD_RESULT) {
            return false;
        }
        reason = EMESH_NAK_UNSUPPORTED;
    } else if (!a->have_key
               || !emesh_secure_open(a->key, hdr, payload, pt, &pt_len)) {
        reason = EMESH_NAK_AUTH;
    } else if (hdr->op == EMESH_OP_CMD_REQUEST) {
        /* Commands are unicast, and only run if we may answer. */
        if (mine && a->ops->can_tx(a->ctx)) {
            take_request(a, hdr, pt, pt_len);
        }
    } else if (!emesh_replay_seen(&a->replay, hdr->src_id, payload + 1)) {
        /* A repeated frame skips this and is only re-ACKed. */
        reason = take_chat(a, hdr->src_id, pt, pt_len);
        if (reason == 0U) {
            emesh_replay_add(&a->replay, hdr->src_id, payload + 1);
            added = true;
        }
    }

    if (mine && (hdr->flags & EMESH_FRAME_FLAG_ACK_REQUEST) != 0U
        && a->ops->can_tx(a->ctx)) {
        send_ack(a, hdr, reason);
    }
    return added;
}
