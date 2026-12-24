/*
 * gw_heard.h — Who hears whom: our own direct observations plus the reports
 * other stations send in NEIGHBOUR_ADV.  No I/O and no clock: time is passed
 * in (monotonic ms).
 */

#ifndef GW_HEARD_H
#define GW_HEARD_H

#include <stdbool.h>
#include <stdint.h>

#include "emesh_frame.h"
#include "neighbour_adv.h"

#define GW_HEARD_MAX         16U
#define GW_HEARD_REPORTERS    8U
#define GW_HEARD_AGE_MS  600000U  /* 10 minutes */

typedef struct {
    uint32_t id;       /* 0 = empty */
    float    rssi_dbm; /* smoothed  */
    float    snr_db;
    uint8_t  tier;
    uint8_t  stratum;  /* 255 = unknown */
    uint64_t t_ms;
} gw_heard_entry_t;

typedef struct {
    uint32_t         id;        /* 0 = empty */
    uint64_t         used_ms;   /* last report or position, for eviction */
    bool             has_report;
    uint64_t         report_ms;
    nb_adv_payload_t report;
    bool             has_pos;
    double           lat_deg;
    double           lon_deg;
} gw_heard_reporter_t;

typedef struct {
    uint32_t            my_id;
    gw_heard_entry_t    own[GW_HEARD_MAX];
    gw_heard_reporter_t rep[GW_HEARD_REPORTERS];
} gw_heard_t;

/* One other station's observation of a node. */
typedef struct {
    uint32_t reporter;
    int8_t   rssi_dbm;
    bool     has_pos;
    double   lat_deg;
    double   lon_deg;
} gw_heard_obs_t;

void gw_heard_init(gw_heard_t *h, uint32_t my_id);

/* Record a received frame.  Forwarded frames and our own are ignored. */
void gw_heard_observe(gw_heard_t *h, const emesh_frame_header_t *hdr,
                      float rssi_dbm, float snr_db, uint64_t now_ms);

/* What we know about a station already heard.  A gateway stays a gateway. */
void gw_heard_set_info(gw_heard_t *h, uint32_t id, uint8_t tier,
                       uint8_t stratum);

/* A NEIGHBOUR_ADV replaces the previous one of the same reporter. */
void gw_heard_report(gw_heard_t *h, uint32_t reporter,
                     const nb_adv_payload_t *adv, uint64_t now_ms);

/* Position from a LOCATION_ADV.  Out of range values are ignored. */
void gw_heard_set_position(gw_heard_t *h, uint32_t id, double lat_deg,
                           double lon_deg, uint64_t now_ms);

/* Our own fresh observation of id, or NULL. */
const gw_heard_entry_t *gw_heard_find(const gw_heard_t *h, uint32_t id,
                                      uint64_t now_ms);

/* Our NEIGHBOUR_ADV: non-gateways first, most recent first. */
uint8_t gw_heard_build_adv(const gw_heard_t *h, uint64_t now_ms,
                           nb_adv_payload_t *out);

/* Fresh non-gateway nodes heard by us or reported by others. */
uint8_t gw_heard_targets(const gw_heard_t *h, uint64_t now_ms,
                         uint32_t *ids, uint8_t max);

/* Fresh reports about node id. */
uint8_t gw_heard_reports(const gw_heard_t *h, uint32_t id, uint64_t now_ms,
                         gw_heard_obs_t *out, uint8_t max);

#endif /* GW_HEARD_H */
