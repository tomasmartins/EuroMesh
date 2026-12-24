#include "routing.h"
#include "emesh_packet_types.h"

#include <stddef.h>
#include <string.h>

void route_init(route_table_t *t)
{
    memset(t, 0, sizeof(*t));
}

void route_on_adv(route_table_t *t, uint32_t from,
                  const nb_adv_payload_t *adv, uint32_t now_ms)
{
    uint8_t i;
    uint8_t j;

    for (i = 0U; i < adv->entry_count && i < NB_ADV_MAX_ENTRIES; ++i) {
        uint32_t     dest = adv->entries[i].node_id;
        route_hop_t *slot = NULL;
        uint32_t     oldest = 0U;

        if (dest == 0U) {
            continue;
        }
        /* Same pair, else a free slot, else the oldest. */
        for (j = 0U; j < ROUTE_TABLE_SIZE; ++j) {
            route_hop_t *h = &t->hops[j];

            if (h->dest == dest && h->via == from) {
                slot = h;
                break;
            }
            if (h->dest == 0U) {
                if (slot == NULL || slot->dest != 0U) {
                    slot   = h;
                    oldest = UINT32_MAX;
                }
            } else if (slot == NULL || (now_ms - h->t_ms) > oldest) {
                slot   = h;
                oldest = now_ms - h->t_ms;
            }
        }
        slot->dest = dest;
        slot->via  = from;
        slot->rssi = adv->entries[i].rssi_dbm;
        slot->t_ms = now_ms;
    }
}

static bool hop_fresh(const route_hop_t *h, uint32_t now_ms)
{
    return h->dest != 0U && h->rssi >= ROUTE_MIN_RSSI_DBM
           && (now_ms - h->t_ms) < ROUTE_MAX_AGE_MS;
}

static route_decision_t after(uint16_t min_ms, uint16_t max_ms, uint32_t rnd)
{
    route_decision_t d;

    d.forward  = true;
    d.delay_ms = (uint16_t)(min_ms + rnd % (uint32_t)(max_ms - min_ms + 1U));
    return d;
}

route_decision_t route_decide(const route_table_t *t,
                              const emesh_frame_header_t *hdr,
                              uint32_t my_id, bool dest_is_neighbour,
                              uint32_t now_ms, uint32_t rnd)
{
    const route_decision_t drop = { false, 0U };
    bool    broadcast = hdr->dest_id == EMESH_DEST_BROADCAST;
    bool    advertised = false;
    uint8_t i;

    if (hdr->ttl <= 1U || hdr->src_id == my_id || hdr->dest_id == my_id) {
        return drop;
    }
    switch (hdr->type) {
    case EMESH_PACKET_TYPE_DATA:
        break;
    case EMESH_PACKET_TYPE_ACK:
        if (broadcast) {
            return drop;
        }
        break;
    case EMESH_PACKET_TYPE_LOCATION_ADV:
    case EMESH_PACKET_TYPE_NEIGHBOUR_ADV:
        if (!broadcast) {
            return drop;
        }
        break;
    default:
        return drop;   /* registration, time and beacons are single hop */
    }

    if (broadcast) {
        return after(300U, 600U, rnd);
    }
    for (i = 0U; i < ROUTE_TABLE_SIZE; ++i) {
        const route_hop_t *h = &t->hops[i];

        if (!hop_fresh(h, now_ms)) {
            continue;
        }
        /* The destination itself hears the source: stay out of the way. */
        if (h->via == hdr->dest_id && h->dest == hdr->src_id) {
            return drop;
        }
        if (h->dest == hdr->dest_id) {
            advertised = true;
        }
    }
    if (dest_is_neighbour) {
        return after(20U, 120U, rnd);
    }
    return advertised ? after(150U, 300U, rnd) : after(300U, 600U, rnd);
}

void route_queue_init(route_queue_t *q)
{
    memset(q, 0, sizeof(*q));
}

bool route_queue_push(route_queue_t *q, const emesh_frame_header_t *hdr,
                      const uint8_t *payload, uint8_t payload_len,
                      uint32_t due_ms)
{
    uint8_t i;

    if (payload_len > EMESH_FRAME_MAX_PAYLOAD || payload_len != hdr->length) {
        return false;
    }
    for (i = 0U; i < ROUTE_QUEUE_SIZE; ++i) {
        route_fwd_t *f = &q->slots[i];

        if (!f->used) {
            f->used   = true;
            f->due_ms = due_ms;
            f->hdr    = *hdr;
            memcpy(f->payload, payload, payload_len);
            return true;
        }
    }
    return false;
}

void route_queue_overheard(route_queue_t *q, const emesh_frame_header_t *hdr)
{
    uint8_t i;

    for (i = 0U; i < ROUTE_QUEUE_SIZE; ++i) {
        route_fwd_t *f = &q->slots[i];

        if (f->used && f->hdr.src_id == hdr->src_id
                && f->hdr.type == hdr->type && f->hdr.seq == hdr->seq
                && hdr->ttl < f->hdr.ttl) {
            f->used = false;
        }
    }
}

route_fwd_t *route_queue_due(route_queue_t *q, uint32_t now_ms)
{
    route_fwd_t *best = NULL;
    uint8_t      i;

    for (i = 0U; i < ROUTE_QUEUE_SIZE; ++i) {
        route_fwd_t *f = &q->slots[i];

        if (f->used && (int32_t)(now_ms - f->due_ms) >= 0
                && (best == NULL
                    || (int32_t)(f->due_ms - best->due_ms) < 0)) {
            best = f;
        }
    }
    return best;
}
