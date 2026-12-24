/*
 * gw_msg.c — see gw_msg.h.
 */

#include "gw_msg.h"

#include <stdio.h>
#include <string.h>

#include "ack_packet.h"
#include "emesh_telemetry.h"

#define TX_TTL           7U
#define CHAT_TRIES       8U
#define CMD_TRIES        4U
#define RETRY_MS         5000U   /* must exceed the 3 s dedup hold */
#define BCAST_REPEAT_MS  4000U
#define JITTER_MS        2000U
#define FRAG_GAP_MS      100U    /* let the peer get back into RX */
#define BUSY_RETRY_MS    100U    /* tx() said "later" */
#define CHAT_STALE_S     600
#define CMD_WINDOW_S     120
#define INBOX_LINE_MAX   (EMESH_CHAT_MAX_TEXT + 128U)

static uint32_t jitter(gw_msg_t *m)
{
    uint8_t r[2] = { 0, 0 };

    (void)m->ops->random(m->ctx, r, sizeof(r));
    return (uint32_t)(r[0] | (r[1] << 8)) % JITTER_MS;
}

/* Current UTC in seconds, 0 = no valid clock. */
static uint32_t utc_s(gw_msg_t *m)
{
    return m->ops->utc_valid(m->ctx)
           ? (uint32_t)(m->ops->utc_ms(m->ctx) / 1000U) : 0U;
}

static bool too_far(uint32_t a, uint32_t b, uint32_t limit)
{
    return (a > b ? a - b : b - a) > limit;
}

static void status(gw_msg_t *m, const char *name, const char *what)
{
    char line[160];

    (void)snprintf(line, sizeof(line), "%s %s", name, what);
    m->ops->status(m->ctx, line);
}

/* Build an encrypted DATA frame into frame.  Returns its length, 0 = failed. */
static uint8_t seal_frame(gw_msg_t *m, uint8_t *frame, uint32_t dest,
                          uint8_t flags, uint8_t ttl, uint16_t op,
                          const uint8_t *pt, uint8_t pt_len)
{
    emesh_frame_header_t h;
    uint8_t              nonce[EMESH_SECURE_NONCE8];
    uint8_t              len;

    if (!m->have_key || !m->ops->random(m->ctx, nonce, sizeof(nonce))) {
        return 0U;
    }
    memset(&h, 0, sizeof(h));
    h.type    = EMESH_PACKET_TYPE_DATA;
    h.flags   = flags;
    h.ttl     = ttl;
    h.src_id  = m->my_id;
    h.dest_id = dest;
    h.seq     = m->ops->next_seq(m->ctx);
    h.op      = op;
    len = emesh_secure_seal(m->key, nonce, &h, pt, pt_len,
                            frame + EMESH_FRAME_HEADER_SIZE);
    if (len == 0U) {
        return 0U;
    }
    emesh_frame_encode_header(&h, frame);
    return (uint8_t)(EMESH_FRAME_HEADER_SIZE + len);
}

void gw_msg_init(gw_msg_t *m, uint32_t my_id, const uint8_t *key,
                 const gw_msg_ops_t *ops, void *ctx, uint64_t now_ms)
{
    memset(m, 0, sizeof(*m));
    m->my_id    = my_id;
    m->ops      = ops;
    m->ctx      = ctx;
    m->start_ms = now_ms;
    if (key != NULL) {
        memcpy(m->key, key, sizeof(m->key));
        m->have_key = true;
    }
    emesh_replay_init(&m->replay);
}

bool gw_msg_idle(const gw_msg_t *m)
{
    return m->out.kind == GW_MSG_OUT_IDLE;
}

/* ── Outgoing ────────────────────────────────────────────────────────────── */

bool gw_msg_send_text(gw_msg_t *m, uint32_t dest, const uint8_t *text,
                      size_t len, const char *name, uint64_t now_ms)
{
    gw_msg_pending_t *o = &m->out;
    uint8_t           r[2];
    size_t            off;
    unsigned          count = 0U;

    if (!m->have_key || !gw_msg_idle(m) || len == 0U
        || len > EMESH_CHAT_MAX_TEXT
        || !m->ops->random(m->ctx, r, sizeof(r))) {
        return false;
    }
    for (off = 0U; off < len; count++) {
        off += emesh_utf8_split(text + off, len - off,
                                EMESH_CHAT_MAX_FRAG_TEXT);
    }
    if (count > EMESH_CHAT_MAX_FRAGS) {
        return false;
    }
    memset(o, 0, sizeof(*o));
    memcpy(o->text, text, len);
    (void)snprintf(o->name, sizeof(o->name), "%s", name);
    o->kind       = GW_MSG_OUT_CHAT;
    o->dest       = dest;
    o->len        = len;
    o->msg_id     = (uint16_t)(r[0] | (r[1] << 8));
    o->frag_count = (uint8_t)count;
    o->utc_s      = utc_s(m);
    o->next_ms    = now_ms;
    return true;
}

bool gw_msg_send_cmd(gw_msg_t *m, uint32_t dest, uint8_t cmd,
                     const uint8_t *args, uint8_t arg_len, const char *name,
                     uint64_t now_ms)
{
    gw_msg_pending_t *o = &m->out;
    emesh_cmd_t       c;
    uint8_t           pt[EMESH_SECURE_MAX_PLAIN];
    uint8_t           r[2];
    uint8_t           n;

    if (!m->have_key || !gw_msg_idle(m) || dest == EMESH_DEST_BROADCAST
        || !m->ops->random(m->ctx, r, sizeof(r))) {
        return false;
    }
    c.utc_s = utc_s(m);
    if (c.utc_s == 0U) {
        status(m, name, "FAILED (no valid clock)");
        return false;
    }
    /* The receiver wants a strictly increasing stamp. */
    if (c.utc_s <= m->last_cmd_utc) {
        c.utc_s = m->last_cmd_utc + 1U;
    }
    c.cmd_id   = (uint16_t)(r[0] | (r[1] << 8));
    c.code     = cmd;
    c.data     = args;
    c.data_len = arg_len;
    n = emesh_cmd_encode(&c, pt, sizeof(pt));
    if (n == 0U) {
        return false;
    }
    memset(o, 0, sizeof(*o));
    o->frame_len = seal_frame(m, o->frame, dest, 0U, TX_TTL,
                              EMESH_OP_CMD_REQUEST, pt, n);
    if (o->frame_len == 0U) {
        return false;
    }
    (void)snprintf(o->name, sizeof(o->name), "%s", name);
    o->kind    = GW_MSG_OUT_CMD;
    o->dest    = dest;
    o->cmd_id  = c.cmd_id;
    o->next_ms = now_ms;
    m->last_cmd_utc = c.utc_s;
    return true;
}

static bool build_fragment(gw_msg_t *m)
{
    gw_msg_pending_t *o = &m->out;
    emesh_chat_t      c;
    uint8_t           pt[EMESH_SECURE_MAX_PLAIN];
    uint8_t           flags, n;
    size_t            take;

    take = emesh_utf8_split(o->text + o->off, o->len - o->off,
                            EMESH_CHAT_MAX_FRAG_TEXT);
    c.utc_s      = o->utc_s;
    c.msg_id     = o->msg_id;
    c.frag_idx   = o->frag_idx;
    c.frag_count = o->frag_count;
    c.text       = o->text + o->off;
    c.text_len   = (uint8_t)take;
    n = emesh_chat_encode(&c, pt, sizeof(pt));
    if (n == 0U) {
        return false;
    }
    flags = (o->dest == EMESH_DEST_BROADCAST) ? EMESH_FRAME_FLAG_BROADCAST
                                              : EMESH_FRAME_FLAG_ACK_REQUEST;
    if (o->frag_count > 1U) {
        flags |= EMESH_FRAME_FLAG_FRAGMENTED;
        if (o->frag_idx + 1U < o->frag_count) {
            flags |= EMESH_FRAME_FLAG_MORE_FRAGS;
        }
    }
    o->frame_len = seal_frame(m, o->frame, o->dest, flags, TX_TTL,
                              EMESH_OP_CHAT_TEXT, pt, n);
    if (o->frame_len == 0U) {
        return false;
    }
    {
        emesh_frame_header_t h;
        emesh_frame_decode_header(o->frame, &h);
        o->seq = h.seq;
    }
    o->next_off = o->off + take;
    o->sends    = 0U;
    return true;
}

/* The current fragment is done: move on, or finish with final_status. */
static void advance(gw_msg_t *m, uint64_t next_ms, const char *final_status)
{
    gw_msg_pending_t *o = &m->out;

    o->off = o->next_off;
    o->frag_idx++;
    o->frame_len = 0U;
    o->next_ms   = next_ms;
    if (o->frag_idx >= o->frag_count) {
        status(m, o->name, final_status);
        o->kind = GW_MSG_OUT_IDLE;
    }
}

static void tick_out(gw_msg_t *m, uint64_t now_ms)
{
    gw_msg_pending_t *o = &m->out;
    bool              bcast = o->dest == EMESH_DEST_BROADCAST;

    if (o->kind == GW_MSG_OUT_IDLE || now_ms < o->next_ms) {
        return;
    }
    if (o->kind == GW_MSG_OUT_CHAT && o->frame_len != 0U) {
        if (bcast && o->sends >= 2U) {
            advance(m, now_ms, "sent (broadcast, not confirmed)");
            return;
        }
    }
    if (!bcast && o->sends >= (o->kind == GW_MSG_OUT_CMD ? CMD_TRIES
                                                      : CHAT_TRIES)) {
        status(m, o->name, o->kind == GW_MSG_OUT_CMD
               ? "FAILED (no result)" : "FAILED (no ACK)");
        o->kind = GW_MSG_OUT_IDLE;
        return;
    }
    if (o->kind == GW_MSG_OUT_CHAT && o->frame_len == 0U
        && !build_fragment(m)) {
        status(m, o->name, "FAILED (cannot encrypt)");
        o->kind = GW_MSG_OUT_IDLE;
        return;
    }
    if (!m->ops->tx(m->ctx, o->frame, o->frame_len, false)) {
        o->next_ms = now_ms + BUSY_RETRY_MS;
        return;
    }
    o->sends++;
    o->next_ms = now_ms + (bcast ? BCAST_REPEAT_MS : RETRY_MS) + jitter(m);
}

void gw_msg_on_ack(gw_msg_t *m, const emesh_frame_header_t *hdr,
                   const uint8_t *payload, uint64_t now_ms)
{
    static const char *const reasons[] = {
        "unspecified", "unsupported", "no key or wrong key", "busy",
        "bad format", "stale",
    };
    gw_msg_pending_t  *o = &m->out;
    emesh_ack_packet_t ack;
    char               what[64];

    if (o->kind != GW_MSG_OUT_CHAT || o->frame_len == 0U || o->sends == 0U
        || o->dest == EMESH_DEST_BROADCAST || hdr->src_id != o->dest
        || hdr->dest_id != m->my_id
        || !emesh_ack_decode(&ack, payload, hdr->length, NULL)
        || ack.acked_seq != o->seq) {
        return;
    }
    if ((ack.flags & EMESH_ACK_FLAG_NAK) != 0U) {
        (void)snprintf(what, sizeof(what), "REJECTED (%s)",
                       ack.nak_reason < 6U ? reasons[ack.nak_reason]
                                           : "unknown");
        status(m, o->name, what);
        o->kind = GW_MSG_OUT_IDLE;
        return;
    }
    advance(m, now_ms + FRAG_GAP_MS, "delivered");
}

/* ── Incoming chat ───────────────────────────────────────────────────────── */

/* Write the message (or what arrived of it) to the inbox. */
static bool log_message(gw_msg_t *m, const gw_msg_rx_t *r, bool complete)
{
    static char line[INBOX_LINE_MAX
                     + EMESH_CHAT_MAX_FRAGS * EMESH_CHAT_MAX_FRAG_TEXT];
    size_t      n, start, i;
    uint8_t     f;

    n = (size_t)snprintf(line, sizeof(line),
                         "from=%08x rssi=%.0f snr=%.1f utc=%u %s",
                         (unsigned)r->src, (double)r->rssi, (double)r->snr,
                         (unsigned)r->utc_s, complete ? "" : "[incomplete] ");
    start = n;
    for (f = 0U; f < r->count; f++) {
        if ((r->bitmap & (1U << f)) != 0U) {
            memcpy(line + n, r->text[f], r->len[f]);
            n += r->len[f];
        }
    }
    /* One message per line, and no terminal escapes. */
    for (i = start; i < n; i++) {
        unsigned char c = (unsigned char)line[i];

        if (c < 0x20U || c == 0x7FU) {
            line[i] = ' ';
        } else if (c == 0xC2U && i + 1U < n
                   && ((unsigned char)line[i + 1U] & 0xE0U) == 0x80U) {
            line[i] = ' ';          /* C1 control, U+0080..U+009F */
            line[++i] = ' ';
        }
    }
    line[n] = '\0';
    return m->ops->inbox(m->ctx, line);
}

/* Returns the NAK reason, 0 = stored. */
static uint8_t take_chat(gw_msg_t *m, const emesh_frame_header_t *hdr,
                         const uint8_t *pt, uint8_t pt_len, float rssi,
                         float snr, uint64_t now_ms)
{
    emesh_chat_t c;
    gw_msg_rx_t *r = NULL;
    uint32_t     now_s;
    size_t       total = 0U;
    uint16_t     full;
    unsigned     i;

    if (!emesh_chat_decode(pt, pt_len, &c)) {
        return EMESH_NAK_BAD_FORMAT;
    }
    now_s = utc_s(m);
    if (now_s != 0U && c.utc_s != 0U && too_far(now_s, c.utc_s, CHAT_STALE_S)) {
        return EMESH_NAK_STALE;
    }

    /* One message per source; a new one ends the unfinished old one. */
    for (i = 0U; i < GW_MSG_RX_SLOTS; i++) {
        if (m->rx[i].used && m->rx[i].src == hdr->src_id) {
            r = &m->rx[i];
            if (r->msg_id != c.msg_id) {
                (void)log_message(m, r, false);
                r->used = false;
            }
            break;
        }
    }
    for (i = 0U; r == NULL && i < GW_MSG_RX_SLOTS; i++) {
        if (!m->rx[i].used) {
            r = &m->rx[i];
        }
    }
    if (r == NULL) {
        return EMESH_NAK_BUSY;
    }
    if (!r->used) {
        memset(r, 0, sizeof(*r));
        r->used   = true;
        r->src    = hdr->src_id;
        r->msg_id = c.msg_id;
        r->count  = c.frag_count;
    } else if (r->count != c.frag_count) {
        return EMESH_NAK_BAD_FORMAT;
    }

    r->utc_s   = c.utc_s;
    r->rssi    = rssi;
    r->snr     = snr;
    r->last_ms = now_ms;
    r->len[c.frag_idx] = c.text_len;
    memcpy(r->text[c.frag_idx], c.text, c.text_len);
    r->bitmap |= (uint16_t)(1U << c.frag_idx);

    for (i = 0U; i < r->count; i++) {
        total += r->len[i];
    }
    if (total > EMESH_CHAT_MAX_TEXT) {
        r->used = false;
        return EMESH_NAK_BAD_FORMAT;
    }
    full = (uint16_t)((1UL << r->count) - 1UL);
    if (r->bitmap != full) {
        return 0U;
    }
    if (!log_message(m, r, true)) {
        r->bitmap &= (uint16_t)~(1U << c.frag_idx);
        return EMESH_NAK_BUSY;
    }
    r->used = false;
    return 0U;
}

/* ── Commands ────────────────────────────────────────────────────────────── */

static gw_msg_peer_t *find_peer(gw_msg_t *m, uint32_t src)
{
    unsigned i;

    for (i = 0U; i < GW_MSG_PEERS; i++) {
        if (m->peers[i].used && m->peers[i].src == src) {
            return &m->peers[i];
        }
    }
    return NULL;
}

/* A free entry, or the one with the oldest command. */
static gw_msg_peer_t *new_peer(gw_msg_t *m, uint32_t src)
{
    gw_msg_peer_t *p = &m->peers[0];
    unsigned       i;

    for (i = 0U; i < GW_MSG_PEERS; i++) {
        if (!m->peers[i].used) {
            p = &m->peers[i];
            break;
        }
        if (m->peers[i].utc_s < p->utc_s) {
            p = &m->peers[i];
        }
    }
    memset(p, 0, sizeof(*p));
    p->used = true;
    p->src  = src;
    return p;
}

/* Returns a NAK reason for a request that was refused. */
static uint8_t take_request(gw_msg_t *m, const emesh_frame_header_t *hdr,
                            const uint8_t *pt, uint8_t pt_len, uint64_t now_ms)
{
    emesh_cmd_t    req, res;
    gw_msg_peer_t *p;
    uint8_t        data[EMESH_TELEM_PAYLOAD_SIZE + 4U];
    uint8_t        out[EMESH_CMD_HEADER_SIZE + sizeof(data)];
    uint8_t        ttl, n;
    uint32_t       now_s;

    if (!emesh_cmd_decode(pt, pt_len, &req)) {
        return EMESH_NAK_BAD_FORMAT;
    }
    p = find_peer(m, hdr->src_id);

    /* A retry of the last request: same answer, nothing executed again. */
    if (p != NULL && p->utc_s == req.utc_s && p->cmd_id == req.cmd_id) {
        (void)m->ops->tx(m->ctx, p->frame, p->frame_len, true);
        return 0U;
    }
    now_s = utc_s(m);
    if (now_s == 0U || req.utc_s == 0U
        || too_far(now_s, req.utc_s, CMD_WINDOW_S)
        || (p != NULL && req.utc_s <= p->utc_s)) {
        status(m, "command", "refused (clock or replay)");
        return EMESH_NAK_STALE;
    }

    res.utc_s    = now_s;
    res.cmd_id   = req.cmd_id;
    res.code     = EMESH_CMD_OK;
    res.data     = data;
    res.data_len = 0U;
    if (req.code != EMESH_CMD_PING && req.code != EMESH_CMD_STATUS) {
        res.code = EMESH_CMD_UNSUPPORTED;
    } else if (req.data_len != 0U) {
        res.code = EMESH_CMD_BAD_ARG;
    } else if (req.code == EMESH_CMD_STATUS) {
        uint32_t          up = (uint32_t)((now_ms - m->start_ms) / 1000U);
        emesh_telemetry_t t = { 0, 0, 0 };   /* a gateway has no sensors */
        unsigned          i;

        emesh_telemetry_encode(&t, data);
        for (i = 0U; i < 4U; i++) {
            data[EMESH_TELEM_PAYLOAD_SIZE + i] = (uint8_t)(up >> (8U * i));
        }
        res.data_len = (uint8_t)sizeof(data);
    }

    if (p == NULL) {
        p = new_peer(m, hdr->src_id);
    }
    p->utc_s  = req.utc_s;
    p->cmd_id = req.cmd_id;
    ttl = (uint8_t)(hdr->ttl < TX_TTL ? TX_TTL - hdr->ttl + 1U : 1U);
    n = emesh_cmd_encode(&res, out, sizeof(out));
    p->frame_len = seal_frame(m, p->frame, hdr->src_id, 0U, ttl,
                              EMESH_OP_CMD_RESULT, out, n);
    if (p->frame_len != 0U) {
        /* If it cannot go now, the requester's retry gets the cached copy. */
        (void)m->ops->tx(m->ctx, p->frame, p->frame_len, true);
    }
    return 0U;
}

/* Returns false if this is not the answer we are waiting for. */
static bool take_result(gw_msg_t *m, const emesh_frame_header_t *hdr,
                        const uint8_t *pt, uint8_t pt_len)
{
    gw_msg_pending_t *o = &m->out;
    emesh_cmd_t       res;
    emesh_telemetry_t t;
    char              what[96];

    if (!emesh_cmd_decode(pt, pt_len, &res) || o->kind != GW_MSG_OUT_CMD
        || hdr->src_id != o->dest || res.cmd_id != o->cmd_id) {
        return false;
    }
    if (res.code == EMESH_CMD_OK
        && res.data_len == EMESH_TELEM_PAYLOAD_SIZE + 4U
        && emesh_telemetry_decode(res.data, res.data_len, &t)) {
        const uint8_t *u = res.data + EMESH_TELEM_PAYLOAD_SIZE;
        uint32_t       up = (uint32_t)u[0] | ((uint32_t)u[1] << 8)
                          | ((uint32_t)u[2] << 16) | ((uint32_t)u[3] << 24);

        (void)snprintf(what, sizeof(what),
                       "OK flags=0x%02x batt=%umV temp=%.2fC uptime=%lus",
                       t.flags, t.batt_mv, (double)t.temp_cdeg / 100.0,
                       (unsigned long)up);
    } else {
        (void)snprintf(what, sizeof(what), "%s",
                       res.code == EMESH_CMD_OK ? "OK"
                       : res.code == EMESH_CMD_BAD_ARG ? "BAD_ARG"
                                                       : "UNSUPPORTED");
    }
    status(m, o->name, what);
    o->kind = GW_MSG_OUT_IDLE;
    return true;
}

/* ── Dispatch ────────────────────────────────────────────────────────────── */

void gw_msg_on_data(gw_msg_t *m, const emesh_frame_header_t *hdr,
                    const uint8_t *payload, float rssi, float snr,
                    uint64_t now_ms)
{
    uint8_t pt[EMESH_SECURE_MAX_PLAIN];
    uint8_t pt_len = 0U;
    uint8_t reason = 0U;
    bool    mine   = hdr->dest_id == m->my_id;
    bool    want_ack;

    if ((!mine && hdr->dest_id != EMESH_DEST_BROADCAST)
        || hdr->type != EMESH_PACKET_TYPE_DATA || hdr->src_id == m->my_id) {
        return;
    }
    want_ack = mine && (hdr->flags & EMESH_FRAME_FLAG_ACK_REQUEST) != 0U;

    if (hdr->op != EMESH_OP_CHAT_TEXT && hdr->op != EMESH_OP_CMD_REQUEST
        && hdr->op != EMESH_OP_CMD_RESULT) {
        reason = EMESH_NAK_UNSUPPORTED;
    } else if (!m->have_key
               || !emesh_secure_open(m->key, hdr, payload, pt, &pt_len)) {
        reason = EMESH_NAK_AUTH;
    } else if (hdr->op == EMESH_OP_CMD_REQUEST) {
        /* Commands are unicast; they have their own replay rule. */
        if (mine) {
            reason = take_request(m, hdr, pt, pt_len, now_ms);
        }
    } else if (!emesh_replay_seen(&m->replay, hdr->src_id, payload + 1)) {
        /* A replayed or repeated frame skips this and is only re-ACKed. */
        if (hdr->op == EMESH_OP_CHAT_TEXT) {
            reason = take_chat(m, hdr, pt, pt_len, rssi, snr, now_ms);
        } else if (!mine || !take_result(m, hdr, pt, pt_len)) {
            return;
        }
        if (reason == 0U) {
            emesh_replay_add(&m->replay, hdr->src_id, payload + 1);
        }
    }

    if (want_ack) {
        m->ops->send_ack(m->ctx, hdr, reason);
    }
}

void gw_msg_tick(gw_msg_t *m, uint64_t now_ms)
{
    unsigned i;

    for (i = 0U; i < GW_MSG_RX_SLOTS; i++) {
        gw_msg_rx_t *r = &m->rx[i];

        if (r->used && now_ms - r->last_ms >= GW_MSG_RX_TIMEOUT) {
            (void)log_message(m, r, false);
            r->used = false;
        }
    }
    tick_out(m, now_ms);
}
