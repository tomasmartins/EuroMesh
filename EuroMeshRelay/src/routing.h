/*
 * routing.h — Managed flooding steered by neighbour advertisements.
 *
 * No next hop is carried in the header.  What neighbours say they hear only
 * decides whether, and how soon, a frame is re-flooded.  Pure logic: no radio,
 * no clock; time and randomness are passed in.
 */

#ifndef ROUTING_H
#define ROUTING_H

#include <stdbool.h>
#include <stdint.h>

#include "emesh_frame.h"
#include "neighbour_adv.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ROUTE_TABLE_SIZE       16U
#define ROUTE_QUEUE_SIZE        4U
#define ROUTE_MIN_RSSI_DBM   (-110)
#define ROUTE_MAX_AGE_MS    600000U   /* 10 min */

/* "via advertised that it hears dest at rssi". */
typedef struct {
    uint32_t dest;       /* 0 = free slot */
    uint32_t via;
    uint32_t t_ms;
    int8_t   rssi;
} route_hop_t;

typedef struct {
    route_hop_t hops[ROUTE_TABLE_SIZE];
} route_table_t;

typedef struct {
    bool     forward;
    uint16_t delay_ms;
} route_decision_t;

typedef struct {
    bool                 used;
    uint32_t             due_ms;
    emesh_frame_header_t hdr;   /* as received: ttl not yet decremented */
    uint8_t              payload[EMESH_FRAME_MAX_PAYLOAD];
} route_fwd_t;

typedef struct {
    route_fwd_t slots[ROUTE_QUEUE_SIZE];
} route_queue_t;

void route_init(route_table_t *t);

void route_on_adv(route_table_t *t, uint32_t from,
                  const nb_adv_payload_t *adv, uint32_t now_ms);

/* dest_is_neighbour: we hear the destination ourselves.  rnd: any random. */
route_decision_t route_decide(const route_table_t *t,
                              const emesh_frame_header_t *hdr,
                              uint32_t my_id, bool dest_is_neighbour,
                              uint32_t now_ms, uint32_t rnd);

void route_queue_init(route_queue_t *q);

/* Hold a frame until due_ms; payload_len must equal hdr->length.  False if
 * the queue is full or the frame too long. */
bool route_queue_push(route_queue_t *q, const emesh_frame_header_t *hdr,
                      const uint8_t *payload, uint8_t payload_len,
                      uint32_t due_ms);

/* Someone else re-flooded it (lower ttl than ours): drop our copy. */
void route_queue_overheard(route_queue_t *q, const emesh_frame_header_t *hdr);

/* A queued frame that is due, or NULL.  The caller clears ->used. */
route_fwd_t *route_queue_due(route_queue_t *q, uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* ROUTING_H */
