/*
 * main.c — EuroMesh Relay firmware entry point.
 *
 * Super-frame structure (TDMA_SUPERFRAME_PERIOD_MS = 60 s):
 *
 *   ┌──────────────┬──────────────┬──────────────────────────────────────────┐
 *   │  Slot 0      │  Slot 1      │   Inter-frame (remainder of super-frame) │
 *   │  BEACON      │  REGISTRATION│   CSMA/CAD — no schedule                 │
 *   │  500 ms      │  500 ms      │                                          │
 *   └──────────────┴──────────────┴──────────────────────────────────────────┘
 *
 * Slot 0: This relay broadcasts a beacon carrying UTC, PPS, stratum and a
 *         net_flags byte that signals whether the registration window is open.
 *
 * Slot 1: Unregistered downstream nodes contend via CSMA/CAD.  The relay
 *         keeps receiving and unicasts a REG_RESPONSE to each SUBSCRIPTION
 *         addressed to it.
 *
 * Upstream registration: a beacon from an eligible parent arms a SUBSCRIPTION
 * 1.5-3.5 s later, sent by reg_ctx_poll().
 *
 * Receive loop dispatch:
 *   BEACON       → time_sync + nb_table_update + reg_ctx_tick
 *   REG_RESPONSE → reg_ctx_handle_response (upstream registration)
 *   SUBSCRIPTION → reg_relay_handle_request
 *   ACK          → retry_on_ack, or forward
 *   TIME_REQ     → build + unicast TIME_RESP (relay acts as time server)
 *   TIME_RESP    → time_twoway_compute + time_sync_apply_twoway
 *   DATA         → NAK UNSUPPORTED if for us, else forward (routing.c)
 *   NEIGHBOUR_ADV→ routing table, forward
 *   LOCATION_ADV → forward
 */

#include "stm32f4xx_hal.h"

#include "ack_packet.h"
#include "beacon_packet.h"
#include "csma_mac.h"
#include "dedup.h"
#include "emesh_frame.h"
#include "emesh_node_caps.h"
#include "emesh_packet_types.h"
#include "gps_pps.h"
#include "neighbour_adv.h"
#include "neighbour_table.h"
#include "nodes.h"
#include "registration.h"
#include "retry.h"
#include "routing.h"
#include "sx1276.h"
#include "tdma.h"
#include "time_sync.h"
#include "time_twoway.h"

#include <string.h>

/* ── Hardware pin mapping ─────────────────────────────────────────────────── */
#define SX1276_NSS_PORT   GPIOB
#define SX1276_NSS_PIN    GPIO_PIN_6
#define SX1276_RST_PORT   GPIOB
#define SX1276_RST_PIN    GPIO_PIN_7
#define SX1276_DIO0_PORT  GPIOB
#define SX1276_DIO0_PIN   GPIO_PIN_8

/* ── Role configuration ───────────────────────────────────────────────────── */
/*
 * Adjust MY_CAPABILITY for the hardware variant:
 *   EMESH_NODE_TIER_RELAY                           — relay, no GPS
 *   EMESH_NODE_TIER_RELAY   | EMESH_NODE_FLAG_GPS   — relay with GPS (default)
 *   EMESH_NODE_TIER_GATEWAY | EMESH_NODE_FLAG_GPS   — full gateway
 */
#define MY_CAPABILITY  (EMESH_NODE_TIER_RELAY | EMESH_NODE_FLAG_GPS)

/* ── Relay operational mode ───────────────────────────────────────────────── */
/*
 * Three-state machine governing how the relay sources its clock and whether
 * it treats itself as the network root:
 *
 *   SEARCHING  — Boot state.  The relay listens for a gateway beacon for up to
 *                STANDALONE_SEARCH_TIMEOUT_MS before declaring itself root.
 *                If a gateway is heard and registration completes within the
 *                window, the relay jumps directly to SYNCED.
 *
 *   STANDALONE — No gateway was found (or the gateway has gone silent).  The
 *                relay self-seeds its clock from the monotonic tick (stratum 1)
 *                and beacons as the network root so that downstream nodes
 *                always have a valid time reference.
 *
 *   SYNCED     — An upstream gateway is present and registered.  The relay
 *                uses the gateway's time (stratum = gateway_stratum + 1).
 *                If no upstream beacon is heard for GATEWAY_LOST_TIMEOUT_MS
 *                the relay reverts to STANDALONE to keep the network alive.
 */
typedef enum {
    RELAY_MODE_SEARCHING  = 0,
    RELAY_MODE_STANDALONE = 1,
    RELAY_MODE_SYNCED     = 2,
} relay_mode_t;

/*
 * Wait two super-frames (120 s) before promoting to standalone root.
 * This gives the gateway time to transmit at least two beacons on boot.
 */
#define STANDALONE_SEARCH_TIMEOUT_MS  (2U * TDMA_SUPERFRAME_PERIOD_MS)   /* 120 s */

/*
 * Declare the gateway lost after three consecutive missed super-frames (180 s).
 * Two missed beacons are tolerated before falling back to standalone.
 */
#define GATEWAY_LOST_TIMEOUT_MS       (3U * TDMA_SUPERFRAME_PERIOD_MS)   /* 180 s */

/* Age-out periods — expressed as multiples of the super-frame period. */
#define NODE_MAX_AGE_MS  (25U * TDMA_SUPERFRAME_PERIOD_MS)  /* 25 min */
#define NB_MAX_AGE_MS    (5U * TDMA_SUPERFRAME_PERIOD_MS)   /* 5 min */

/*
 * Guard time (ms) before the beacon slot: stop inter-frame TX this early to
 * ensure the beacon goes out on time.
 */
#define BEACON_GUARD_MS  100U

#define NB_ADV_PERIOD_MS     240000U
#define REPLY_DELAY_MS       40U     /* let the other radio get back to RX */
#define TIME_REQ_TIMEOUT_MS  10000U

/* Sentinel: no pending upstream TIME_REQ. */
#define TIME_REQ_SEQ_NONE  0U

/* ── Static peripheral handles ────────────────────────────────────────────── */
static SPI_HandleTypeDef hspi1;

/* ── GPS / PPS time source ────────────────────────────────────────────────── */
static gps_pps_t g_gps;

/* ── Static mesh state ────────────────────────────────────────────────────── */
static sx1276_t      g_radio;
static csma_mac_t    g_mac;
static time_sync_t   g_time_sync;

/* Relay-side: downstream node registry. */
static reg_relay_t   g_relay;

/* Node-side: upstream registration state (this relay → gateway). */
static reg_ctx_t     g_upstream_ctx;

/* Protocol support. */
static dedup_table_t g_dedup;
static nb_table_t    g_nb_table;
static retry_table_t g_retry;
static route_table_t g_routes;
static route_queue_t g_fwd_queue;

/* Pending two-way time-sync exchange. */
static uint16_t g_time_req_seq   = TIME_REQ_SEQ_NONE;
static uint64_t g_time_req_t1_ms = 0U;   /* our UTC when TIME_REQ was sent */

static uint32_t g_time_req_sent_ms = 0U;

/* One sequence counter for every frame this relay originates. */
static uint16_t g_tx_seq = 0U;

static uint32_t g_last_beacon_ms = 0U;
static uint32_t g_last_nb_adv_ms = 0U;

/* ── Relay mode state ─────────────────────────────────────────────────────── */
static relay_mode_t g_relay_mode             = RELAY_MODE_SEARCHING;
static uint32_t     g_boot_tick_ms           = 0U;
static uint32_t     g_last_upstream_heard_ms = 0U;

/* ── Forward declarations ─────────────────────────────────────────────────── */
static void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_SPI1_Init(void);
static void Error_Handler(void);

static void relay_mode_update(uint32_t now_ms);
static void handle_rx_frame(uint32_t my_id,
                            const emesh_frame_header_t *hdr,
                            const uint8_t *payload, uint8_t payload_len,
                            const sx1276_rx_metadata_t *meta,
                            uint32_t now_ms);
static bool try_receive_frame(uint32_t my_id, uint32_t now_ms);
static void try_send_time_req(uint32_t my_id, uint32_t now_ms);
static uint16_t next_seq(void);

/* ── Internal helpers ─────────────────────────────────────────────────────── */

static uint16_t next_seq(void)
{
    if (++g_tx_seq == TIME_REQ_SEQ_NONE) {
        ++g_tx_seq;
    }
    return g_tx_seq;
}

static uint32_t relay_rand(void)
{
    g_mac.prng_state = g_mac.prng_state * 1664525U + 1013904223U;
    return g_mac.prng_state >> 8;
}

/* True if a frame of this size may start now without hitting the beacons. */
static bool phase_clear(uint8_t payload_len)
{
    return !g_time_sync.utc_valid
           || emesh_phase_ok(time_sync_now_utc_ms(&g_time_sync),
                             emesh_airtime_us((uint8_t)(payload_len
                                              + EMESH_FRAME_HEADER_SIZE)));
}

/*
 * A parent is a root (stratum 0) or a node that itself has an upstream, so
 * that two standalone relays never adopt each other.
 */
static bool is_eligible_parent(const beacon_payload_t *bp)
{
    bool has_upstream = (bp->telem_flags & BEACON_TELEM_FLAG_RSSI) != 0U
                        && bp->upstream_rssi_dbm != (int8_t)-128;

    if (bp->stratum != EMESH_STRATUM_GPS
            && (bp->stratum == EMESH_STRATUM_UNKNOWN || !has_upstream)) {
        return false;
    }
    return g_relay_mode != RELAY_MODE_SYNCED
           || bp->stratum < g_time_sync.stratum;
}

/* NAK a DATA frame addressed to us: there is no application here. */
static void send_nak(uint32_t my_id, const emesh_frame_header_t *hdr)
{
    emesh_ack_packet_t   ack = {0};
    emesh_frame_header_t ack_hdr = {0};
    uint8_t              buf[8];
    size_t               len = 0U;

    ack.flags      = EMESH_ACK_FLAG_NAK;
    ack.acked_seq  = hdr->seq;
    ack.nak_reason = EMESH_NAK_UNSUPPORTED;
    if (!emesh_ack_encode(&ack, buf, sizeof(buf), &len)) {
        return;
    }
    ack_hdr.type    = EMESH_PACKET_TYPE_ACK;
    ack_hdr.flags   = EMESH_FRAME_FLAG_NAK;
    /* hops travelled + 1 */
    ack_hdr.ttl     = (hdr->ttl >= 1U && hdr->ttl <= EMESH_FRAME_DEFAULT_TTL)
                      ? (uint8_t)(EMESH_FRAME_DEFAULT_TTL + 1U - hdr->ttl)
                      : EMESH_FRAME_DEFAULT_TTL;
    ack_hdr.src_id  = my_id;
    ack_hdr.dest_id = hdr->src_id;
    ack_hdr.seq     = next_seq();
    ack_hdr.op      = EMESH_OP(EMESH_OP_CLASS_MESH, 0x00U);
    ack_hdr.length  = (uint8_t)len;
    HAL_Delay(REPLY_DELAY_MS);
    (void)csma_mac_send(&g_mac, &ack_hdr, buf, (uint8_t)len);
}

/* Queue a frame for re-flooding if routing.c says so. */
static void try_forward(uint32_t my_id,
                        const emesh_frame_header_t *hdr,
                        const uint8_t *payload, uint8_t payload_len,
                        uint32_t now_ms)
{
    route_decision_t d;

    d = route_decide(&g_routes, hdr, my_id,
                     nb_table_find(&g_nb_table, hdr->dest_id) != NULL,
                     now_ms, relay_rand());
    if (d.forward) {
        (void)route_queue_push(&g_fwd_queue, hdr, payload, payload_len,
                               now_ms + d.delay_ms);
    }
}

/* Send at most one queued forward that is due. */
static void forward_due(uint32_t now_ms)
{
    route_fwd_t         *f = route_queue_due(&g_fwd_queue, now_ms);
    emesh_frame_header_t fwd;

    if (f == NULL) {
        return;
    }
    if (f->hdr.type != EMESH_PACKET_TYPE_ACK && !phase_clear(f->hdr.length)) {
        return;   /* wait for the beacon window to pass */
    }
    fwd = f->hdr;
    fwd.ttl--;
    (void)csma_mac_send(&g_mac, &fwd, f->payload, fwd.length);
    f->used = false;
}

static void try_send_nb_adv(uint32_t my_id, uint32_t now_ms)
{
    nb_adv_payload_t     adv;
    emesh_frame_header_t hdr;
    uint8_t              payload[NB_ADV_MAX_PAYLOAD];
    uint8_t              len;
    uint8_t              i;

    if ((now_ms - g_last_nb_adv_ms) < NB_ADV_PERIOD_MS) {
        return;
    }
    memset(&adv, 0, sizeof(adv));
    for (i = 0U; i < g_nb_table.count && i < NB_ADV_MAX_ENTRIES; ++i) {
        const nb_entry_t *e = &g_nb_table.entries[i];

        adv.entries[i].node_id  = e->node_id;
        adv.entries[i].rssi_dbm = (int8_t)(e->rssi_dbm < -128 ? -128
                                  : e->rssi_dbm > 127 ? 127 : e->rssi_dbm);
        adv.entries[i].snr_db   = e->snr_db;
        adv.entries[i].tier     = e->tier;
        adv.entries[i].stratum  = e->stratum;
    }
    adv.entry_count = i;
    len = nb_adv_encode(&adv, payload, sizeof(payload));
    if (i == 0U || len == 0U) {
        g_last_nb_adv_ms = now_ms;
        return;
    }
    if (!phase_clear(len)) {
        return;
    }

    memset(&hdr, 0, sizeof(hdr));
    hdr.type    = EMESH_PACKET_TYPE_NEIGHBOUR_ADV;
    hdr.flags   = EMESH_FRAME_FLAG_BROADCAST;
    hdr.ttl     = 1U;
    hdr.src_id  = my_id;
    hdr.dest_id = EMESH_DEST_BROADCAST;
    hdr.seq     = next_seq();
    hdr.op      = EMESH_OP_MESH_NB_ADV;
    hdr.length  = len;
    (void)csma_mac_send(&g_mac, &hdr, payload, len);
    g_last_nb_adv_ms = now_ms;
}

/*
 * Broadcast a beacon frame carrying the current time-sync state.
 * reg_window_open is forwarded in net_flags so that nodes know they can
 * submit a SUBSCRIPTION request in the following slot.
 */
static void build_and_send_beacon(uint32_t my_id, bool reg_window_open)
{
    beacon_payload_t     beacon;
    uint8_t              payload[BEACON_PAYLOAD_SIZE];
    uint8_t              payload_len;
    emesh_frame_header_t hdr;
    uint32_t             now_ms = HAL_GetTick();

    beacon_payload_from_sync(&g_time_sync, now_ms, reg_window_open, &beacon);

    /*
     * Populate telemetry block.
     * uptime_s: seconds since boot (HAL_GetTick() is in ms).
     * upstream_rssi: RSSI of the last gateway/parent beacon (stored in
     *   g_upstream_ctx.best_rssi_dbm after each successful beacon RX).
     * node_count: number of downstream nodes registered with this relay.
     * tx_power: nominal TX power configured for the SX1276 (in dBm).
     */
    beacon.telem_flags       = BEACON_TELEM_FLAG_TX_PWR
                             | BEACON_TELEM_FLAG_RSSI
                             | BEACON_TELEM_FLAG_NODES
                             | BEACON_TELEM_FLAG_UPTIME;
    beacon.tx_power_dbm      = 15;                      /* SX1276 PA_BOOST   */
    beacon.upstream_rssi_dbm = (g_relay_mode == RELAY_MODE_SYNCED)
                                ? g_upstream_ctx.best_rssi_dbm
                                : (int8_t)0x80; /* INT8_MIN — no upstream     */
    beacon.node_count        = g_relay.count;
    beacon.uptime_s          = (uint32_t)((now_ms - g_boot_tick_ms) / 1000U);

    payload_len = beacon_payload_encode(&beacon, payload, sizeof(payload));
    if (payload_len == 0U) {
        return;
    }

    memset(&hdr, 0, sizeof(hdr));
    hdr.type    = EMESH_PACKET_TYPE_BEACON;
    hdr.flags   = EMESH_FRAME_FLAG_BROADCAST;
    hdr.ttl     = 1U;
    hdr.src_id  = my_id;
    hdr.dest_id = EMESH_DEST_BROADCAST;
    hdr.seq     = next_seq();
    hdr.op      = EMESH_OP_MESH_BEACON;
    hdr.length  = payload_len;

    (void)csma_mac_send(&g_mac, &hdr, payload, payload_len);
}

/*
 * Build and unicast a TIME_RESP in reply to an incoming TIME_REQ.
 * t2 and t3 are our UTC clock readings at RX and TX respectively.
 * The node's T1 is stored locally by the node; we carry T1=0 and the node
 * substitutes its own stored value when it processes the response.
 */
static void handle_time_req(uint32_t my_id,
                            const emesh_frame_header_t *req_hdr,
                            const uint8_t *req_payload,
                            uint8_t req_payload_len)
{
    time_req_t           req;
    time_resp_t          resp;
    uint8_t              resp_payload[TIME_RESP_PAYLOAD_SIZE];
    emesh_frame_header_t resp_hdr;
    uint8_t              resp_len;

    if (!time_req_decode(req_payload, req_payload_len, &req)) {
        return;
    }
    /* Only answer if we have a synchronised clock. */
    if (!g_time_sync.utc_valid) {
        return;
    }

    HAL_Delay(REPLY_DELAY_MS);
    resp.req_seq = req.req_seq;
    resp.t1_ms   = 0U;                               /* filled in by node */
    resp.t2_ms   = time_sync_now_utc_ms(&g_time_sync); /* UTC at ~RX      */
    resp.t3_ms   = time_sync_now_utc_ms(&g_time_sync); /* UTC at ~TX      */

    resp_len = time_resp_encode(&resp, resp_payload, sizeof(resp_payload));
    if (resp_len == 0U) {
        return;
    }

    memset(&resp_hdr, 0, sizeof(resp_hdr));
    resp_hdr.type    = EMESH_PACKET_TYPE_TIME_RESP;
    resp_hdr.flags   = 0U;
    resp_hdr.ttl     = 1U;
    resp_hdr.src_id  = my_id;
    resp_hdr.dest_id = req_hdr->src_id;
    resp_hdr.seq     = next_seq();
    resp_hdr.op      = EMESH_OP_MESH_TIME_RESP;
    resp_hdr.length  = resp_len;

    (void)csma_mac_send(&g_mac, &resp_hdr, resp_payload, resp_len);
}

/*
 * Send a TIME_REQ toward the best upstream relay/gateway if a two-way
 * resync is due and no exchange is already in flight.
 */
static void try_send_time_req(uint32_t my_id, uint32_t now_ms)
{
    time_req_t           req;
    uint8_t              payload[TIME_REQ_PAYLOAD_SIZE];
    uint8_t              payload_len;
    emesh_frame_header_t hdr;

    if (g_time_req_seq != TIME_REQ_SEQ_NONE) {
        if ((now_ms - g_time_req_sent_ms) < TIME_REQ_TIMEOUT_MS) {
            return; /* exchange already in progress */
        }
        g_time_req_seq = TIME_REQ_SEQ_NONE;   /* lost */
    }
    /* Only our registered parent is a time source. */
    if (g_relay_mode != RELAY_MODE_SYNCED
            || !time_sync_needs_resync(&g_time_sync, now_ms)
            || (now_ms - g_time_req_sent_ms) < TIME_REQ_TIMEOUT_MS) {
        return;
    }

    req.req_seq = next_seq();
    payload_len = time_req_encode(&req, payload, sizeof(payload));
    if (payload_len == 0U) {
        return;
    }

    memset(&hdr, 0, sizeof(hdr));
    hdr.type    = EMESH_PACKET_TYPE_TIME_REQ;
    hdr.flags   = 0U;
    hdr.ttl     = 1U;
    hdr.src_id  = my_id;
    hdr.dest_id = g_upstream_ctx.parent_id;
    hdr.seq     = req.req_seq;
    hdr.op      = EMESH_OP_MESH_TIME_REQ;
    hdr.length  = payload_len;

    g_time_req_sent_ms = now_ms;
    g_time_req_t1_ms   = time_sync_now_utc_ms(&g_time_sync);
    if (csma_mac_send(&g_mac, &hdr, payload, payload_len) == HAL_OK) {
        g_time_req_seq = req.req_seq;
    }
}

/*
 * Drive the relay operational mode state machine.
 * Call once at the top of every super-frame iteration.
 */
static void relay_mode_update(uint32_t now_ms)
{
    switch (g_relay_mode) {

    case RELAY_MODE_SEARCHING:
        /*
         * Fast-path: if a gateway was already heard and registration
         * completed inside the search window, go straight to SYNCED.
         */
        if (reg_ctx_is_registered(&g_upstream_ctx) && g_time_sync.utc_valid) {
            g_relay_mode             = RELAY_MODE_SYNCED;
            g_last_upstream_heard_ms = now_ms;
            break;
        }
        /*
         * Search timeout: no gateway heard within the window.
         * If GPS is locked, apply a GPS sample now and enter STANDALONE with
         * real UTC at stratum 1.  Otherwise fall back to a monotonic-tick
         * seed so downstream nodes still receive a valid (though not UTC-
         * accurate) time reference.
         */
        if ((now_ms - g_boot_tick_ms) >= STANDALONE_SEARCH_TIMEOUT_MS) {
            if (gps_pps_is_locked(&g_gps, now_ms)) {
                gps_pps_apply_to_sync(&g_gps, &g_time_sync, now_ms);
            } else {
                time_sync_apply_sample(&g_time_sync,
                                       (uint64_t)now_ms, /* uptime-based epoch */
                                       0U,               /* no PPS             */
                                       EMESH_STRATUM_GPS, /* src 0 → stratum 1 */
                                       now_ms);
            }
            g_relay_mode = RELAY_MODE_STANDALONE;
        }
        break;

    case RELAY_MODE_STANDALONE:
        /*
         * Gateway appeared and upstream registration completed.
         * Transition to SYNCED; the time_sync is already updated because
         * time_sync_handle_beacon accepted the lower-stratum beacon.
         */
        if (reg_ctx_is_registered(&g_upstream_ctx)) {
            g_relay_mode             = RELAY_MODE_SYNCED;
            g_last_upstream_heard_ms = now_ms;
        }
        break;

    case RELAY_MODE_SYNCED:
        /*
         * Gateway has gone silent for too long.  Revert to STANDALONE so
         * downstream nodes continue receiving valid beacons.  The clock
         * remains valid from the last gateway sync; drift will increase
         * gradually until a gateway re-appears.
         */
        if ((now_ms - g_last_upstream_heard_ms) >= GATEWAY_LOST_TIMEOUT_MS) {
            g_relay_mode = RELAY_MODE_STANDALONE;
            /* Forget the registration and take the root slot again. */
            reg_ctx_init(&g_upstream_ctx, MY_CAPABILITY);
            g_relay.my_beacon_slot  = TDMA_GATEWAY_SLOT_INDEX;
            g_relay.next_relay_slot = TDMA_GATEWAY_SLOT_INDEX + 1U;
        }
        break;
    }

    if (g_relay_mode == RELAY_MODE_SYNCED
            && g_upstream_ctx.beacon_slot < TDMA_MAX_BEACON_SLOTS
            && g_relay.my_beacon_slot != g_upstream_ctx.beacon_slot) {
        g_relay.my_beacon_slot  = g_upstream_ctx.beacon_slot;
        g_relay.next_relay_slot = (uint8_t)(g_upstream_ctx.beacon_slot + 1U);
    }
    if (g_time_sync.utc_valid) {
        g_relay.local_stratum = g_time_sync.stratum;
    }
}

/*
 * Dispatch a decoded inbound frame to the correct protocol handler.
 */
static void handle_rx_frame(uint32_t my_id,
                            const emesh_frame_header_t *hdr,
                            const uint8_t *payload, uint8_t payload_len,
                            const sx1276_rx_metadata_t *meta,
                            uint32_t now_ms)
{
    bool direct;

    if (hdr->src_id == 0U || hdr->src_id == my_id) {
        return;   /* nothing to learn from an echo of ourselves */
    }

    /* ── Passive neighbour update — only frames heard from the sender ────── */
    direct = hdr->type == EMESH_PACKET_TYPE_BEACON
             || hdr->type == EMESH_PACKET_TYPE_SUBSCRIPTION
             || hdr->type == EMESH_PACKET_TYPE_REG_RESPONSE
             || hdr->type == EMESH_PACKET_TYPE_TIME_REQ
             || hdr->type == EMESH_PACKET_TYPE_TIME_RESP
             || hdr->ttl == EMESH_FRAME_DEFAULT_TTL;
    if (direct) {
        nb_table_update(&g_nb_table,
                        hdr->src_id,
                        meta->rssi_dbm,
                        meta->snr_db,
                        0U,                   /* tier: unknown here */
                        EMESH_STRATUM_UNKNOWN,
                        now_ms);
    }
    reg_relay_touch(&g_relay, hdr->src_id, now_ms);
    route_queue_overheard(&g_fwd_queue, hdr);

    /* ── Deduplication — beacons are always processed ────────────────────── */
    if (hdr->type != EMESH_PACKET_TYPE_BEACON
            && dedup_is_duplicate(&g_dedup, hdr->src_id, hdr->type,
                                  hdr->seq, now_ms)) {
        /* A repeated request means our answer was lost: answer again. */
        if (hdr->type == EMESH_PACKET_TYPE_DATA && hdr->dest_id == my_id
                && (hdr->flags & EMESH_FRAME_FLAG_ACK_REQUEST) != 0U) {
            send_nak(my_id, hdr);
        }
        return;
    }

    switch (hdr->type) {

    /* ── BEACON ────────────────────────────────────────────────────────────── */
    case EMESH_PACKET_TYPE_BEACON: {
        bool             sync_req = (hdr->flags & EMESH_FRAME_FLAG_TIME_SYNC) != 0U;
        beacon_payload_t bp;
        int8_t           rssi;
        bool             eligible;

        if (!beacon_payload_decode(payload, payload_len, &bp)) {
            break;
        }
        nb_table_update(&g_nb_table,
                        hdr->src_id,
                        meta->rssi_dbm,
                        meta->snr_db,
                        EMESH_NODE_TIER_RELAY, /* beacon senders are >= relay */
                        bp.stratum,
                        now_ms);

        rssi     = (int8_t)(meta->rssi_dbm < -127 ? -127
                            : meta->rssi_dbm > 127 ? 127 : meta->rssi_dbm);
        eligible = is_eligible_parent(&bp);

        if (g_relay_mode == RELAY_MODE_SYNCED
                && hdr->src_id == g_upstream_ctx.parent_id) {
            g_last_upstream_heard_ms     = now_ms;
            g_upstream_ctx.best_rssi_dbm = rssi;
        }
        if (!eligible) {
            break;   /* neither its time nor its service is wanted */
        }

        /* payload[0] = type byte; time_sync_handle_beacon wants payload[1..]. */
        time_sync_handle_beacon(&g_time_sync, &payload[1],
                                (uint8_t)(payload_len - 1U), sync_req);

        reg_ctx_tick(&g_upstream_ctx,
                     (bp.net_flags & BEACON_NET_FLAG_REG_OPEN) != 0U,
                     now_ms + 1500U + relay_rand() % 2000U,
                     rssi,
                     hdr->src_id,
                     bp.stratum);
        break;
    }

    /* ── ACK / NAK ────────────────────────────────────────────────────────── */
    case EMESH_PACKET_TYPE_ACK: {
        emesh_ack_packet_t ack;

        if (hdr->dest_id != my_id) {
            try_forward(my_id, hdr, payload, payload_len, now_ms);
            break;
        }
        /* A NAK also ends the retries. */
        if (emesh_ack_decode(&ack, payload, payload_len, NULL)) {
            (void)retry_on_ack(&g_retry, hdr->src_id, ack.acked_seq);
        }
        break;
    }

    /* ── REG_RESPONSE (upstream relay accepted our subscription) ─────────── */
    case EMESH_PACKET_TYPE_REG_RESPONSE:
        if (emesh_frame_is_for_me(hdr, my_id)) {
            (void)reg_ctx_handle_response(&g_upstream_ctx, hdr,
                                          payload, payload_len, now_ms);
        }
        break;

    /* ── SUBSCRIPTION (downstream node registering, arrived outside window) ─ */
    case EMESH_PACKET_TYPE_SUBSCRIPTION:
        reg_relay_handle_request(&g_relay, &g_mac, my_id,
                                 hdr, payload, payload_len,
                                 meta->rssi_dbm, now_ms);
        break;

    /* ── TIME_REQ (node wants two-way sync; we are the time server) ─────── */
    case EMESH_PACKET_TYPE_TIME_REQ:
        if (emesh_frame_is_for_me(hdr, my_id)) {
            handle_time_req(my_id, hdr, payload, payload_len);
        }
        break;

    /* ── TIME_RESP (upstream replied to our TIME_REQ) ───────────────────── */
    case EMESH_PACKET_TYPE_TIME_RESP: {
        time_resp_t          resp;
        time_twoway_result_t result;
        uint64_t             t4_ms;
        uint8_t              src_stratum;

        if (!emesh_frame_is_for_me(hdr, my_id)) {
            break;
        }
        if (!time_resp_decode(payload, payload_len, &resp)) {
            break;
        }
        if (resp.req_seq != g_time_req_seq) {
            break; /* stale or spurious response */
        }

        t4_ms = time_sync_now_utc_ms(&g_time_sync);

        /* Restore the node's own T1 (the relay leaves this zero). */
        resp.t1_ms = g_time_req_t1_ms;

        time_twoway_compute(&resp, t4_ms, &result);

        /* Apply: our stratum is parent_stratum + 1; clamp to UNKNOWN. */
        src_stratum = g_time_sync.stratum > 0U
                      ? (uint8_t)(g_time_sync.stratum - 1U)
                      : 0U;
        time_sync_apply_twoway(&g_time_sync,
                               result.offset_ms, result.rtt_ms,
                               src_stratum, now_ms);

        g_time_req_seq   = TIME_REQ_SEQ_NONE;
        g_time_req_t1_ms = 0U;
        break;
    }

    /* ── DATA (application payload) ──────────────────────────────────────── */
    case EMESH_PACKET_TYPE_DATA:
        if (hdr->dest_id != my_id) {
            try_forward(my_id, hdr, payload, payload_len, now_ms);
        } else if ((hdr->flags & EMESH_FRAME_FLAG_ACK_REQUEST) != 0U) {
            send_nak(my_id, hdr);
        }
        break;

    /* ── NEIGHBOUR_ADV (peer advertises its link-quality view) ──────────── */
    case EMESH_PACKET_TYPE_NEIGHBOUR_ADV: {
        nb_adv_payload_t adv;

        if (nb_adv_decode(payload, payload_len, &adv)) {
            route_on_adv(&g_routes, hdr->src_id, &adv, now_ms);
            try_forward(my_id, hdr, payload, payload_len, now_ms);
        }
        break;
    }

    case EMESH_PACKET_TYPE_LOCATION_ADV:
        try_forward(my_id, hdr, payload, payload_len, now_ms);
        break;

    default:
        break;
    }
}

/*
 * Attempt to receive one frame.
 * Returns true if a frame was received and dispatched, false otherwise.
 */
static bool try_receive_frame(uint32_t my_id, uint32_t now_ms)
{
    uint8_t              rx_buf[EMESH_FRAME_FIFO_SIZE];
    uint8_t              rx_len = 0U;
    sx1276_rx_metadata_t meta   = {0};
    emesh_frame_header_t hdr;
    uint8_t              payload_len;

    if (sx1276_receive_bytes(&g_radio, rx_buf, sizeof(rx_buf),
                             &rx_len, &meta) != HAL_OK) {
        return false;
    }
    if (!meta.crc_ok || rx_len < EMESH_FRAME_HEADER_SIZE) {
        return false;
    }

    emesh_frame_decode_header(rx_buf, &hdr);
    if (hdr.length > rx_len - EMESH_FRAME_HEADER_SIZE) {
        return false;   /* truncated */
    }
    payload_len = hdr.length;

    handle_rx_frame(my_id, &hdr,
                    &rx_buf[EMESH_FRAME_HEADER_SIZE], payload_len,
                    &meta, now_ms);
    return true;
}

/* ── Entry point ──────────────────────────────────────────────────────────── */

int main(void)
{
    uint32_t my_id;

    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_SPI1_Init();

    /* Derive a unique 32-bit node ID from the STM32 UID registers. */
    my_id = emesh_get_node_id();

    /* ── Radio ─────────────────────────────────────────────────────────────── */
    g_radio.hspi       = &hspi1;
    g_radio.nss_port   = SX1276_NSS_PORT;
    g_radio.nss_pin    = SX1276_NSS_PIN;
    g_radio.reset_port = SX1276_RST_PORT;
    g_radio.reset_pin  = SX1276_RST_PIN;
    g_radio.dio0_port  = SX1276_DIO0_PORT;
    g_radio.dio0_pin   = SX1276_DIO0_PIN;

    sx1276_init(&g_radio);
    {
        sx1276_lora_config_t radio_cfg = {
            .frequency_hz         = 869525000U, /* 869.525 MHz EU ISM       */
            .bandwidth_bits       = 0x02U,      /* 125 kHz                  */
            .spreading_factor     = 0x07U,      /* SF7                      */
            .coding_rate_bits     = 0x01U,      /* CR 4/5                   */
            .tx_power_dbm         = 15,
            .implicit_header_mode = false,
            .use_pa_boost         = true,
        };
        sx1276_configure_lora(&g_radio, &radio_cfg);
    }

    /* ── MAC ───────────────────────────────────────────────────────────────── */
    csma_mac_init(&g_mac, &g_radio,
                  /* backoff_min_ms = */ 20U,
                  /* backoff_max_ms = */ 200U,
                  /* max_attempts   = */ 5U);
    /* Relays powered up together must not share a jitter sequence. */
    g_mac.prng_state ^= my_id;

    /* Random start: a restart must not reuse numbers others still remember. */
    g_tx_seq = (uint16_t)(relay_rand() ^ HAL_GetTick());

    g_relay_mode             = RELAY_MODE_SEARCHING;
    g_time_req_seq           = TIME_REQ_SEQ_NONE;
    g_time_req_sent_ms       = HAL_GetTick() - TIME_REQ_TIMEOUT_MS;
    g_last_upstream_heard_ms = 0U;

    /* ── Protocol modules ─────────────────────────────────────────────────── */
    time_sync_init(&g_time_sync, TIME_SYNC_TIMEOUT_MS, TIME_SYNC_MAX_SKEW_MS);

    /*
     * In standalone mode the relay acts as the root (gateway-equivalent) and
     * occupies TDMA slot 0.  Once it registers with a gateway the gateway
     * will assign a different slot via REG_RESPONSE; the slot is stored in
     * g_upstream_ctx and applied by relay_mode_update() while SYNCED.
     */
    reg_relay_init(&g_relay,
                   /* pan_id          = */ (uint16_t)(my_id & 0xFFFFU),
                   /* local_stratum   = */ EMESH_STRATUM_UNKNOWN,
                   /* nb_adv_interval = */ 30U,
                   /* my_beacon_slot  = */ TDMA_GATEWAY_SLOT_INDEX,
                   /* tx_seq          = */ &g_tx_seq);

    reg_ctx_init(&g_upstream_ctx, MY_CAPABILITY);

    dedup_init(&g_dedup);
    nb_table_init(&g_nb_table);
    retry_init(&g_retry);
    route_init(&g_routes);
    route_queue_init(&g_fwd_queue);

    /* ── GPS / PPS ─────────────────────────────────────────────────────────── */
    /*
     * Only initialise the GPS hardware if this build includes GPS capability.
     * The EMESH_NODE_FLAG_GPS bit in MY_CAPABILITY acts as the compile-time
     * gate so boards without GPS hardware compile cleanly.
     */
#if (MY_CAPABILITY & EMESH_NODE_FLAG_GPS)
    gps_pps_init(&g_gps);
#endif

    g_boot_tick_ms   = HAL_GetTick();
    g_last_beacon_ms = g_boot_tick_ms;
    g_last_nb_adv_ms = g_boot_tick_ms;

    /* ═══════════════════════════════════════════════════════════════════════
     * Main loop: receive all the time, beacon once per super-frame
     * ═══════════════════════════════════════════════════════════════════════ */
    while (1) {
        uint32_t now_ms;
        uint32_t beacon_at_ms;
        uint32_t failed_dest = 0U;

        now_ms = HAL_GetTick();
        relay_mode_update(now_ms);

        /* Super-frames follow the UTC minute once we have a clock. */
        beacon_at_ms = g_time_sync.utc_valid
            ? tdma_next_beacon_utc_ms(now_ms,
                                      time_sync_now_utc_ms(&g_time_sync),
                                      g_relay.my_beacon_slot, g_last_beacon_ms)
            : g_last_beacon_ms + TDMA_SUPERFRAME_PERIOD_MS;

        if ((int32_t)(beacon_at_ms - now_ms) <= 0) {
            build_and_send_beacon(my_id, /* reg_window_open = */ true);
            g_last_beacon_ms = now_ms;

            /* Rest of the beacon slots plus the registration slot. */
            nodes_relay_open_reg_window(&g_relay, &g_mac, &g_radio, my_id,
                                        TDMA_BEACON_WINDOW_MS + TDMA_REG_SLOT_MS,
                                        handle_rx_frame);

            now_ms = HAL_GetTick();
            nodes_relay_expire(&g_relay, now_ms, NODE_MAX_AGE_MS);
            nb_table_expire(&g_nb_table, now_ms, NB_MAX_AGE_MS);
            continue;
        }

        /* Start nothing new just before our beacon, but keep listening: the
         * parent's slot is right before ours. */
        if ((beacon_at_ms - now_ms) > BEACON_GUARD_MS) {
            /* Drive the ACK/retry state machine. */
            retry_tick(&g_retry, &g_mac, now_ms, &failed_dest);
            reg_ctx_poll(&g_upstream_ctx, &g_mac, my_id, &g_tx_seq, now_ms);
            try_send_time_req(my_id, now_ms);
            try_send_nb_adv(my_id, now_ms);
            forward_due(now_ms);
        }

#if (MY_CAPABILITY & EMESH_NODE_FLAG_GPS)
        /* Keep the clock disciplined by the PPS edge when GPS is locked. */
        gps_pps_apply_to_sync(&g_gps, &g_time_sync, now_ms);
#endif

        /* Receive and dispatch one frame (non-blocking). */
        (void)try_receive_frame(my_id, HAL_GetTick());
    }

    /* Unreachable. */
}

/* ── GPS / PPS ISR handlers ───────────────────────────────────────────────── */

/*
 * USART3 global interrupt — forwards the received byte to the GPS parser.
 * HAL_UART_RxCpltCallback is called by HAL_UART_IRQHandler when a byte
 * arrives on any UART.  We guard on the instance.
 */
void USART3_IRQHandler(void)
{
    HAL_UART_IRQHandler(&g_gps.huart);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == GPS_UART_INSTANCE) {
        gps_pps_feed_byte(&g_gps, g_gps.rx_byte);
    }
}

/*
 * EXTI line 0 interrupt — records the HAL_GetTick() at the PPS rising edge.
 */
void EXTI0_IRQHandler(void)
{
    HAL_GPIO_EXTI_IRQHandler(GPS_PPS_PIN);
}

void HAL_GPIO_EXTI_Callback(uint16_t gpio_pin)
{
    if (gpio_pin == GPS_PPS_PIN) {
        gps_pps_on_pps_edge(&g_gps, HAL_GetTick());
    }
}

/* ── STM32 HAL initialisation ─────────────────────────────────────────────── */

static void Error_Handler(void)
{
    __disable_irq();
    while (1) { }
}

static void SystemClock_Config(void)
{
    RCC_OscInitTypeDef osc_init = {0};
    RCC_ClkInitTypeDef clk_init = {0};

    __HAL_RCC_PWR_CLK_ENABLE();

    osc_init.OscillatorType      = RCC_OSCILLATORTYPE_HSI;
    osc_init.HSIState            = RCC_HSI_ON;
    osc_init.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    osc_init.PLL.PLLState        = RCC_PLL_ON;
    osc_init.PLL.PLLSource       = RCC_PLLSOURCE_HSI;
    osc_init.PLL.PLLM            = 16;
    osc_init.PLL.PLLN            = 336;
    osc_init.PLL.PLLP            = RCC_PLLP_DIV4;
    osc_init.PLL.PLLQ            = 7;
    if (HAL_RCC_OscConfig(&osc_init) != HAL_OK) {
        Error_Handler();
    }

    clk_init.ClockType      = RCC_CLOCKTYPE_SYSCLK
                            | RCC_CLOCKTYPE_PCLK1
                            | RCC_CLOCKTYPE_PCLK2;
    clk_init.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    clk_init.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    clk_init.APB1CLKDivider = RCC_HCLK_DIV2;
    clk_init.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&clk_init, FLASH_LATENCY_2) != HAL_OK) {
        Error_Handler();
    }
}

static void MX_SPI1_Init(void)
{
    __HAL_RCC_SPI1_CLK_ENABLE();

    hspi1.Instance               = SPI1;
    hspi1.Init.Mode              = SPI_MODE_MASTER;
    hspi1.Init.Direction         = SPI_DIRECTION_2LINES;
    hspi1.Init.DataSize          = SPI_DATASIZE_8BIT;
    hspi1.Init.CLKPolarity       = SPI_POLARITY_LOW;
    hspi1.Init.CLKPhase          = SPI_PHASE_1EDGE;
    hspi1.Init.NSS               = SPI_NSS_SOFT;
    hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16;
    hspi1.Init.FirstBit          = SPI_FIRSTBIT_MSB;
    hspi1.Init.TIMode            = SPI_TIMODE_DISABLE;
    hspi1.Init.CRCCalculation    = SPI_CRCCALCULATION_DISABLE;
    hspi1.Init.CRCPolynomial     = 7;
    if (HAL_SPI_Init(&hspi1) != HAL_OK) {
        Error_Handler();
    }
}

static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef gpio_init = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    /* SPI1: PA5 = SCK, PA6 = MISO, PA7 = MOSI */
    gpio_init.Pin       = GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7;
    gpio_init.Mode      = GPIO_MODE_AF_PP;
    gpio_init.Pull      = GPIO_NOPULL;
    gpio_init.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio_init.Alternate = GPIO_AF5_SPI1;
    HAL_GPIO_Init(GPIOA, &gpio_init);

    /* NSS and RESET: output push-pull */
    gpio_init.Pin   = SX1276_NSS_PIN | SX1276_RST_PIN;
    gpio_init.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio_init.Pull  = GPIO_NOPULL;
    gpio_init.Speed = GPIO_SPEED_FREQ_LOW;
    gpio_init.Alternate = 0U;
    HAL_GPIO_Init(GPIOB, &gpio_init);

    /* DIO0: input (PacketDone / CAD-done interrupt line) */
    gpio_init.Pin  = SX1276_DIO0_PIN;
    gpio_init.Mode = GPIO_MODE_INPUT;
    gpio_init.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOB, &gpio_init);

    /* Deassert NSS and RESET at startup. */
    HAL_GPIO_WritePin(SX1276_NSS_PORT,  SX1276_NSS_PIN,  GPIO_PIN_SET);
    HAL_GPIO_WritePin(SX1276_RST_PORT,  SX1276_RST_PIN,  GPIO_PIN_SET);
}
