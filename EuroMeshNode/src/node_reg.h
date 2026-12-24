/*
 * node_reg.h — Watch registration state machine.
 *
 * Pure C: time and random numbers are passed in, nothing touches the radio.
 * node_reg_poll() is the only source of frames, and it produces none until
 * node_reg_join() has been called (the user tapped JOIN).
 *
 * Timing, relative to the first REG_OPEN beacon of a window:
 *   first SUBSCRIPTION at +1500..3500 ms, response wait 1500 ms,
 *   retry after another 500..1500 ms, at most 3 tries, none after +8500 ms.
 *
 * All times are millisecond counters and may wrap.
 */

#ifndef NODE_REG_H
#define NODE_REG_H

#include <stdbool.h>
#include <stdint.h>

#include "emesh_frame.h"
#include "emesh_packet_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define NODE_REG_SUB_PAYLOAD_SIZE   6U
#define NODE_REG_RESP_PAYLOAD_SIZE  8U
#define NODE_REG_FRAME_SIZE  (EMESH_FRAME_HEADER_SIZE + NODE_REG_SUB_PAYLOAD_SIZE)

/* REG_RESPONSE status codes (gw_registration.h). */
#define NODE_REG_STATUS_OK          0x00U

#define NODE_REG_TX_DELAY_MS        1500UL    /* beacon -> earliest TX        */
#define NODE_REG_TX_JITTER_MS       2000UL
#define NODE_REG_RESP_WAIT_MS       1500UL
#define NODE_REG_RETRY_MIN_MS        500UL
#define NODE_REG_RETRY_JITTER_MS    1000UL
#define NODE_REG_MAX_TRIES             3U
#define NODE_REG_LAST_TX_MS         8500UL
#define NODE_REG_WINDOW_MS         10000UL
#define NODE_REG_FRESH_MS           5000UL    /* candidate beacon age         */
#define NODE_REG_REFRESH_MS      1200000UL    /* 20 min                       */
#define NODE_REG_LOST_MS          200000UL    /* parent silent                */
#define NODE_REG_EXCLUDE_MS       300000UL    /* after FULL / REJECTED        */

#define NODE_REG_CANDIDATES            4U
#define NODE_REG_EXCLUDED              4U

typedef enum {
    NODE_REG_IDLE = 0,        /* JOIN not tapped: never transmits  */
    NODE_REG_WAIT_BEACON,
    NODE_REG_ARMED,           /* SUBSCRIPTION scheduled            */
    NODE_REG_WAIT_RESPONSE,
    NODE_REG_REGISTERED
} node_reg_state_t;

typedef enum {
    NODE_REG_EV_NONE = 0,
    NODE_REG_EV_JOINED,       /* registered or refreshed           */
    NODE_REG_EV_REFUSED       /* FULL / REJECTED                   */
} node_reg_event_t;

typedef struct {
    uint32_t id;
    uint32_t heard_ms;
    uint32_t uptime_s;
    int8_t   rssi;
    bool     has_uptime;
    bool     used;
} node_reg_candidate_t;

typedef struct {
    uint32_t id;
    uint32_t since_ms;
    bool     used;
} node_reg_excluded_t;

typedef struct {
    uint32_t             my_id;
    node_reg_state_t     state;
    bool                 joined;          /* stays true during a refresh   */
    bool                 refresh_due;     /* parent restarted              */

    uint32_t             parent_id;
    uint32_t             parent_heard_ms;
    uint32_t             parent_uptime_s;
    bool                 parent_has_uptime;
    uint32_t             registered_ms;

    /* Current registration window. */
    uint32_t             window_ms;       /* first REG_OPEN beacon         */
    uint32_t             tx_at_ms;
    uint32_t             sent_ms;
    uint32_t             target_id;       /* 0 = not chosen yet            */
    uint8_t              tries;

    node_reg_candidate_t cand[NODE_REG_CANDIDATES];
    node_reg_excluded_t  excl[NODE_REG_EXCLUDED];
} node_reg_t;

void node_reg_init(node_reg_t *r, uint32_t my_id);

/* The user tapped JOIN.  Registration starts at the next beacon. */
void node_reg_join(node_reg_t *r, uint32_t now_ms);

/* Feed every received beacon.  has_uptime: uptime_s is meaningful. */
void node_reg_on_beacon(node_reg_t *r, uint32_t src, int8_t rssi,
                        uint8_t stratum, bool reg_open, uint32_t uptime_s,
                        bool has_uptime, uint32_t now_ms, uint32_t rnd);

/* Feed every received REG_RESPONSE; len is the number of payload bytes. */
node_reg_event_t node_reg_on_response(node_reg_t *r,
                                      const emesh_frame_header_t *hdr,
                                      const uint8_t *payload, uint8_t len,
                                      uint32_t now_ms);

/*
 * Run the timers.  Returns the length of a frame to transmit now (written to
 * out, at least NODE_REG_FRAME_SIZE bytes), or 0.
 */
uint8_t node_reg_poll(node_reg_t *r, uint32_t now_ms, uint32_t rnd,
                      uint16_t *seq_counter, uint8_t *out);

static inline bool node_reg_is_registered(const node_reg_t *r)
{
    return r->joined;
}

/* True while a SUBSCRIPTION is scheduled or its answer is awaited. */
static inline bool node_reg_busy(const node_reg_t *r)
{
    return r->state == NODE_REG_ARMED || r->state == NODE_REG_WAIT_RESPONSE;
}

#ifdef __cplusplus
}
#endif

#endif /* NODE_REG_H */
