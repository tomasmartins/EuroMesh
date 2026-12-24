#include <string.h>

#include "emesh_node_caps.h"
#include "emesh_packet_types.h"
#include "gw_heard.h"

/* TTL of a frame nobody has forwarded. */
#define DIRECT_TTL   7U
#define EMA_ALPHA    0.25f

static bool fresh(uint64_t t_ms, uint64_t now_ms)
{
    return (now_ms - t_ms) < GW_HEARD_AGE_MS;
}

static bool valid_id(const gw_heard_t *h, uint32_t id)
{
    return id != 0U && id != EMESH_DEST_BROADCAST && id != h->my_id;
}

static int own_index(const gw_heard_t *h, uint32_t id)
{
    unsigned i;

    for (i = 0U; i < GW_HEARD_MAX; i++) {
        if (h->own[i].id == id) {
            return (int)i;
        }
    }
    return -1;
}

void gw_heard_init(gw_heard_t *h, uint32_t my_id)
{
    memset(h, 0, sizeof(*h));
    h->my_id = my_id;
}

void gw_heard_observe(gw_heard_t *h, const emesh_frame_header_t *hdr,
                      float rssi_dbm, float snr_db, uint64_t now_ms)
{
    gw_heard_entry_t *e;
    int               i;

    if (!valid_id(h, hdr->src_id)
        || (hdr->ttl != DIRECT_TTL && hdr->type != EMESH_PACKET_TYPE_BEACON)) {
        return;
    }

    i = own_index(h, hdr->src_id);
    if (i >= 0 && fresh(h->own[i].t_ms, now_ms)) {
        e = &h->own[i];
        e->rssi_dbm += EMA_ALPHA * (rssi_dbm - e->rssi_dbm);
        e->snr_db   += EMA_ALPHA * (snr_db - e->snr_db);
        e->t_ms      = now_ms;
        return;
    }

    if (i < 0) {
        unsigned k;

        i = 0; /* an empty entry, else the oldest */
        for (k = 0U; k < GW_HEARD_MAX; k++) {
            if (h->own[k].id == 0U) {
                i = (int)k;
                break;
            }
            if (h->own[k].t_ms < h->own[i].t_ms) {
                i = (int)k;
            }
        }
        h->own[i].tier    = EMESH_NODE_TIER_NODE;
        h->own[i].stratum = 255U;
    }
    e           = &h->own[i];
    e->id       = hdr->src_id;
    e->rssi_dbm = rssi_dbm;
    e->snr_db   = snr_db;
    e->t_ms     = now_ms;
}

void gw_heard_set_info(gw_heard_t *h, uint32_t id, uint8_t tier,
                       uint8_t stratum)
{
    int i = valid_id(h, id) ? own_index(h, id) : -1;

    if (i < 0) {
        return;
    }
    if (h->own[i].tier != EMESH_NODE_TIER_GATEWAY) {
        h->own[i].tier = tier;
    }
    if (stratum != 255U) {
        h->own[i].stratum = stratum;
    }
}

/* The reporter's row, a new one if needed (empty, else least recently used). */
static gw_heard_reporter_t *reporter_row(gw_heard_t *h, uint32_t id)
{
    unsigned i, pick = 0U;

    for (i = 0U; i < GW_HEARD_REPORTERS; i++) {
        if (h->rep[i].id == id) {
            return &h->rep[i];
        }
    }
    for (i = 0U; i < GW_HEARD_REPORTERS; i++) {
        if (h->rep[i].id == 0U) {
            pick = i;
            break;
        }
        if (h->rep[i].used_ms < h->rep[pick].used_ms) {
            pick = i;
        }
    }
    memset(&h->rep[pick], 0, sizeof(h->rep[pick]));
    h->rep[pick].id = id;
    return &h->rep[pick];
}

void gw_heard_report(gw_heard_t *h, uint32_t reporter,
                     const nb_adv_payload_t *adv, uint64_t now_ms)
{
    gw_heard_reporter_t *r;

    if (!valid_id(h, reporter) || adv->entry_count > NB_ADV_MAX_ENTRIES) {
        return;
    }
    r             = reporter_row(h, reporter);
    r->report     = *adv;
    r->has_report = true;
    r->report_ms  = now_ms;
    r->used_ms    = now_ms;
}

void gw_heard_set_position(gw_heard_t *h, uint32_t id, double lat_deg,
                           double lon_deg, uint64_t now_ms)
{
    gw_heard_reporter_t *r;

    if (!valid_id(h, id)
        || !(lat_deg >= -90.0 && lat_deg <= 90.0)
        || !(lon_deg >= -180.0 && lon_deg <= 180.0)) {
        return;
    }
    r          = reporter_row(h, id);
    r->has_pos = true;
    r->lat_deg = lat_deg;
    r->lon_deg = lon_deg;
    r->used_ms = now_ms;
}

const gw_heard_entry_t *gw_heard_find(const gw_heard_t *h, uint32_t id,
                                      uint64_t now_ms)
{
    int i = valid_id(h, id) ? own_index(h, id) : -1;

    return (i >= 0 && fresh(h->own[i].t_ms, now_ms)) ? &h->own[i] : NULL;
}

static int8_t to_int8(float v)
{
    if (v <= -128.0f) {
        return INT8_MIN;
    }
    if (v >= 127.0f) {
        return INT8_MAX;
    }
    return (int8_t)(v < 0.0f ? v - 0.5f : v + 0.5f);
}

uint8_t gw_heard_build_adv(const gw_heard_t *h, uint64_t now_ms,
                           nb_adv_payload_t *out)
{
    bool    used[GW_HEARD_MAX] = { false };
    uint8_t n = 0U;

    memset(out, 0, sizeof(*out));
    while (n < NB_ADV_MAX_ENTRIES) {
        int      best = -1;
        bool     best_gw = true;
        unsigned i;

        for (i = 0U; i < GW_HEARD_MAX; i++) {
            const gw_heard_entry_t *e = &h->own[i];
            bool is_gw = e->tier == EMESH_NODE_TIER_GATEWAY;

            if (used[i] || e->id == 0U || !fresh(e->t_ms, now_ms)) {
                continue;
            }
            if (best < 0 || (best_gw && !is_gw)
                || (best_gw == is_gw && e->t_ms > h->own[best].t_ms)) {
                best    = (int)i;
                best_gw = is_gw;
            }
        }
        if (best < 0) {
            break;
        }
        used[best] = true;
        out->entries[n].node_id  = h->own[best].id;
        out->entries[n].rssi_dbm = to_int8(h->own[best].rssi_dbm);
        out->entries[n].snr_db   = to_int8(h->own[best].snr_db);
        out->entries[n].tier     = h->own[best].tier;
        out->entries[n].stratum  = h->own[best].stratum;
        n++;
    }
    out->entry_count = n;
    return n;
}

/* A station is a gateway if anyone says so. */
static bool is_gateway(const gw_heard_t *h, uint32_t id, uint64_t now_ms)
{
    int      i = own_index(h, id);
    unsigned r, k;

    if (i >= 0 && h->own[i].tier == EMESH_NODE_TIER_GATEWAY) {
        return true;
    }
    for (r = 0U; r < GW_HEARD_REPORTERS; r++) {
        const gw_heard_reporter_t *rep = &h->rep[r];

        if (!rep->has_report || !fresh(rep->report_ms, now_ms)) {
            continue;
        }
        for (k = 0U; k < rep->report.entry_count; k++) {
            if (rep->report.entries[k].node_id == id
                && rep->report.entries[k].tier == EMESH_NODE_TIER_GATEWAY) {
                return true;
            }
        }
    }
    return false;
}

static void add_target(const gw_heard_t *h, uint32_t id, uint64_t now_ms,
                       uint32_t *ids, uint8_t max, uint8_t *n)
{
    uint8_t i;

    if (!valid_id(h, id) || *n >= max || is_gateway(h, id, now_ms)) {
        return;
    }
    for (i = 0U; i < *n; i++) {
        if (ids[i] == id) {
            return;
        }
    }
    ids[(*n)++] = id;
}

uint8_t gw_heard_targets(const gw_heard_t *h, uint64_t now_ms,
                         uint32_t *ids, uint8_t max)
{
    uint8_t  n = 0U;
    unsigned i, k;

    for (i = 0U; i < GW_HEARD_MAX; i++) {
        if (h->own[i].id != 0U && fresh(h->own[i].t_ms, now_ms)) {
            add_target(h, h->own[i].id, now_ms, ids, max, &n);
        }
    }
    for (i = 0U; i < GW_HEARD_REPORTERS; i++) {
        const gw_heard_reporter_t *rep = &h->rep[i];

        if (!rep->has_report || !fresh(rep->report_ms, now_ms)) {
            continue;
        }
        for (k = 0U; k < rep->report.entry_count; k++) {
            add_target(h, rep->report.entries[k].node_id, now_ms,
                       ids, max, &n);
        }
    }
    return n;
}

uint8_t gw_heard_reports(const gw_heard_t *h, uint32_t id, uint64_t now_ms,
                         gw_heard_obs_t *out, uint8_t max)
{
    uint8_t  n = 0U;
    unsigned i, k;

    for (i = 0U; i < GW_HEARD_REPORTERS && n < max; i++) {
        const gw_heard_reporter_t *rep = &h->rep[i];

        if (!rep->has_report || !fresh(rep->report_ms, now_ms)
            || rep->id == id) {
            continue;
        }
        for (k = 0U; k < rep->report.entry_count; k++) {
            if (rep->report.entries[k].node_id == id) {
                out[n].reporter = rep->id;
                out[n].rssi_dbm = rep->report.entries[k].rssi_dbm;
                out[n].has_pos  = rep->has_pos;
                out[n].lat_deg  = rep->lat_deg;
                out[n].lon_deg  = rep->lon_deg;
                n++;
                break;
            }
        }
    }
    return n;
}
