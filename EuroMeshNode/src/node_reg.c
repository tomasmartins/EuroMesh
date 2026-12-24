#include <stddef.h>
#include <string.h>

#include "node_reg.h"

/* Candidates older than this are forgotten, so a wrapped clock cannot
 * make them look fresh again. */
#define CANDIDATE_MAX_AGE_MS 60000UL

static bool is_excluded(const node_reg_t *r, uint32_t id, uint32_t now_ms)
{
    for (unsigned i = 0; i < NODE_REG_EXCLUDED; i++) {
        if (r->excl[i].used && r->excl[i].id == id &&
            now_ms - r->excl[i].since_ms < NODE_REG_EXCLUDE_MS) {
            return true;
        }
    }
    return false;
}

static void exclude(node_reg_t *r, uint32_t id, uint32_t now_ms)
{
    node_reg_excluded_t *slot = &r->excl[0];

    /* Same gateway, else a free entry, else the oldest. */
    for (unsigned i = 0; i < NODE_REG_EXCLUDED; i++) {
        node_reg_excluded_t *e = &r->excl[i];
        if (e->used && e->id == id) {
            slot = e;
            break;
        }
        if (slot->used &&
            (!e->used || now_ms - e->since_ms > now_ms - slot->since_ms)) {
            slot = e;
        }
    }
    slot->id       = id;
    slot->since_ms = now_ms;
    slot->used     = true;
}

static node_reg_candidate_t *find_candidate(node_reg_t *r, uint32_t id)
{
    for (unsigned i = 0; i < NODE_REG_CANDIDATES; i++) {
        if (r->cand[i].used && r->cand[i].id == id) {
            return &r->cand[i];
        }
    }
    return NULL;
}

static void store_candidate(node_reg_t *r, uint32_t id, int8_t rssi,
                            uint32_t uptime_s, bool has_uptime,
                            uint32_t now_ms)
{
    node_reg_candidate_t *c = find_candidate(r, id);

    if (c == NULL) {
        c = &r->cand[0];
        for (unsigned i = 1; i < NODE_REG_CANDIDATES && c->used; i++) {
            if (!r->cand[i].used ||
                now_ms - r->cand[i].heard_ms > now_ms - c->heard_ms) {
                c = &r->cand[i];
            }
        }
    }
    c->id         = id;
    c->rssi       = rssi;
    c->uptime_s   = uptime_s;
    c->has_uptime = has_uptime;
    c->heard_ms   = now_ms;
    c->used       = true;
}

/* Strongest gateway heard recently and not excluded, or NULL. */
static const node_reg_candidate_t *best_candidate(const node_reg_t *r,
                                                  uint32_t now_ms)
{
    const node_reg_candidate_t *best = NULL;

    for (unsigned i = 0; i < NODE_REG_CANDIDATES; i++) {
        const node_reg_candidate_t *c = &r->cand[i];
        if (!c->used || now_ms - c->heard_ms > NODE_REG_FRESH_MS ||
            is_excluded(r, c->id, now_ms)) {
            continue;
        }
        if (best == NULL || c->rssi > best->rssi) {
            best = c;
        }
    }
    return best;
}

static void end_window(node_reg_t *r)
{
    r->state = r->joined ? NODE_REG_REGISTERED : NODE_REG_WAIT_BEACON;
}

/* Schedule another try in this window, or give up until the next beacon. */
static void schedule_retry(node_reg_t *r, uint32_t now_ms, uint32_t rnd)
{
    uint32_t at = now_ms + NODE_REG_RETRY_MIN_MS
                  + rnd % (NODE_REG_RETRY_JITTER_MS + 1UL);

    if (r->tries >= NODE_REG_MAX_TRIES ||
        at - r->window_ms > NODE_REG_LAST_TX_MS) {
        end_window(r);
        return;
    }
    r->tx_at_ms = at;
    r->state    = NODE_REG_ARMED;
}

void node_reg_init(node_reg_t *r, uint32_t my_id)
{
    memset(r, 0, sizeof(*r));
    r->my_id = my_id;
}

void node_reg_join(node_reg_t *r, uint32_t now_ms)
{
    (void)now_ms;
    if (r->state == NODE_REG_IDLE) {
        r->state = NODE_REG_WAIT_BEACON;
    }
}

void node_reg_on_beacon(node_reg_t *r, uint32_t src, int8_t rssi,
                        uint8_t stratum, bool reg_open, uint32_t uptime_s,
                        bool has_uptime, uint32_t now_ms, uint32_t rnd)
{
    bool usable = reg_open && stratum != EMESH_STRATUM_UNKNOWN;
    bool from_parent = r->joined && src == r->parent_id;

    if (src == 0U || src == EMESH_DEST_BROADCAST || src == r->my_id) {
        return;
    }

    if (from_parent) {
        r->parent_heard_ms = now_ms;
        if (has_uptime) {
            if (r->parent_has_uptime && uptime_s < r->parent_uptime_s) {
                r->refresh_due = true;   /* parent restarted, forgot us */
            }
            r->parent_uptime_s   = uptime_s;
            r->parent_has_uptime = true;
        }
    }

    if (!usable) {
        return;
    }
    store_candidate(r, src, rssi, uptime_s, has_uptime, now_ms);

    if (is_excluded(r, src, now_ms)) {
        return;
    }

    if (r->state == NODE_REG_WAIT_BEACON) {
        r->target_id = 0U;               /* chosen when the TX is due */
    } else if (r->state == NODE_REG_REGISTERED && from_parent &&
               (r->refresh_due ||
                now_ms - r->registered_ms >= NODE_REG_REFRESH_MS)) {
        r->target_id = src;
    } else {
        return;
    }

    r->window_ms = now_ms;
    r->tx_at_ms  = now_ms + NODE_REG_TX_DELAY_MS
                   + rnd % (NODE_REG_TX_JITTER_MS + 1UL);
    r->tries     = 0U;
    r->state     = NODE_REG_ARMED;
}

node_reg_event_t node_reg_on_response(node_reg_t *r,
                                      const emesh_frame_header_t *hdr,
                                      const uint8_t *payload, uint8_t len,
                                      uint32_t now_ms)
{
    const node_reg_candidate_t *c;

    /* Only the answer to a SUBSCRIPTION we sent in this window counts. */
    if (r->state == NODE_REG_IDLE || r->tries == 0U ||
        now_ms - r->sent_ms > NODE_REG_WINDOW_MS ||
        hdr->type != EMESH_PACKET_TYPE_REG_RESPONSE ||
        hdr->src_id != r->target_id || hdr->dest_id != r->my_id ||
        len < NODE_REG_RESP_PAYLOAD_SIZE ||
        payload[0] != EMESH_PACKET_TYPE_REG_RESPONSE) {
        return NODE_REG_EV_NONE;
    }
    r->tries = 0U;                       /* consume: ignore duplicates */

    if (payload[1] != NODE_REG_STATUS_OK) {
        exclude(r, hdr->src_id, now_ms);
        if (hdr->src_id == r->parent_id) {
            r->joined = false;
        }
        end_window(r);
        return NODE_REG_EV_REFUSED;
    }

    c = find_candidate(r, hdr->src_id);
    r->joined            = true;
    r->refresh_due       = false;
    r->parent_id         = hdr->src_id;
    r->parent_heard_ms   = now_ms;
    r->parent_has_uptime = (c != NULL) && c->has_uptime;
    r->parent_uptime_s   = r->parent_has_uptime ? c->uptime_s : 0U;
    r->registered_ms     = now_ms;
    r->state             = NODE_REG_REGISTERED;
    return NODE_REG_EV_JOINED;
}

static uint8_t build_subscription(node_reg_t *r, int8_t rssi,
                                  uint16_t *seq_counter, uint8_t *out)
{
    emesh_frame_header_t hdr;
    uint8_t             *p = out + EMESH_FRAME_HEADER_SIZE;

    memset(&hdr, 0, sizeof(hdr));
    hdr.type    = EMESH_PACKET_TYPE_SUBSCRIPTION;
    hdr.ttl     = EMESH_FRAME_DEFAULT_TTL;
    hdr.src_id  = r->my_id;
    hdr.dest_id = r->target_id;
    hdr.seq     = ++(*seq_counter);
    hdr.op      = EMESH_OP_MESH_REGISTER;
    hdr.length  = NODE_REG_SUB_PAYLOAD_SIZE;
    emesh_frame_encode_header(&hdr, out);

    p[0] = EMESH_PACKET_TYPE_SUBSCRIPTION;
    p[1] = EMESH_NODE_TIER_NODE | EMESH_NODE_FLAG_MOBILE;
    p[2] = 0U;                           /* requested slots */
    p[3] = (uint8_t)rssi;
    p[4] = (uint8_t)hdr.seq;
    p[5] = (uint8_t)(hdr.seq >> 8);
    return NODE_REG_FRAME_SIZE;
}

uint8_t node_reg_poll(node_reg_t *r, uint32_t now_ms, uint32_t rnd,
                      uint16_t *seq_counter, uint8_t *out)
{
    const node_reg_candidate_t *c;

    for (unsigned i = 0; i < NODE_REG_CANDIDATES; i++) {
        if (r->cand[i].used &&
            now_ms - r->cand[i].heard_ms > CANDIDATE_MAX_AGE_MS) {
            r->cand[i].used = false;
        }
    }
    for (unsigned i = 0; i < NODE_REG_EXCLUDED; i++) {
        if (r->excl[i].used &&
            now_ms - r->excl[i].since_ms >= NODE_REG_EXCLUDE_MS) {
            r->excl[i].used = false;
        }
    }

    if (r->state == NODE_REG_IDLE) {
        return 0U;
    }

    if (r->joined && now_ms - r->parent_heard_ms >= NODE_REG_LOST_MS) {
        r->joined = false;
        r->tries  = 0U;
        r->state  = NODE_REG_WAIT_BEACON;
        return 0U;
    }

    if (r->state == NODE_REG_WAIT_RESPONSE &&
        now_ms - r->sent_ms >= NODE_REG_RESP_WAIT_MS) {
        schedule_retry(r, now_ms, rnd);
        return 0U;
    }

    /* Signed difference: true once tx_at_ms has passed, across a wrap. */
    if (r->state != NODE_REG_ARMED || (int32_t)(now_ms - r->tx_at_ms) < 0) {
        return 0U;
    }
    if (now_ms - r->window_ms > NODE_REG_LAST_TX_MS) {
        end_window(r);                   /* polled too late */
        return 0U;
    }

    if (r->target_id == 0U) {
        c = best_candidate(r, now_ms);
        if (c != NULL) {
            r->target_id = c->id;
        }
    } else {
        c = find_candidate(r, r->target_id);
        if (c != NULL && is_excluded(r, c->id, now_ms)) {
            c = NULL;
        }
    }
    if (c == NULL) {
        end_window(r);
        return 0U;
    }

    r->tries++;
    r->sent_ms = now_ms;
    r->state   = NODE_REG_WAIT_RESPONSE;
    return build_subscription(r, c->rssi, seq_counter, out);
}
