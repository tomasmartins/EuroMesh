/*
 * gateway_main.c — EuroMesh gateway application (Raspberry Pi + SX1301).
 *
 * Responsibilities
 * ────────────────
 * 1. Beacon TX on a UTC-aligned schedule.
 *    - Each gateway has a BEACON_SLOT (0, 1, 2, …).  Slot 0 fires at the
 *      start of each 60 s epoch boundary; slot N fires N×100 ms later.
 *    - This prevents two gateways that share LoRa coverage from transmitting
 *      at the same instant when both are NTP-disciplined.
 *    - Stratum: 0 (authoritative GPS/NTP reference).
 *    - Registration window open for the first REG_WINDOW_S of each period.
 *
 * 2. RX dispatch loop (runs between beacons):
 *    - SUBSCRIPTION  → accepted only during reg window; update node table,
 *                       send REG_RESPONSE.
 *    - TIME_REQ      → record T2, reply with TIME_RESP (T1=0, T2, T3).
 *    - BEACON        → if from another gateway, update the LoRa peer table
 *                       and detect beacon-slot collisions.
 *    - All others    → logged and discarded.
 *
 * 3. Node table expiry: nodes not seen for REG_NODE_EXPIRY_S are evicted.
 *
 * 4. Peer gateway table expiry: gateways silent for GW_PEER_TIMEOUT_S are
 *    removed.
 *
 * Beacon slot selection
 * ─────────────────────
 * The gateway listens for at least 5 minutes, then takes a slot it has not
 * heard in use.  EUROMESH_BEACON_SLOT (0-7) is only a preference.  When a
 * collision with a peer is detected the gateway shifts to the next free slot
 * automatically and logs a warning.
 *
 * Time model
 * ──────────
 * The gateway is stratum 0, the network root: gw_upstream only accepts
 * stratum 0, so changing this would split old and new gateways.
 *
 * GPS capability (EMESH_NODE_FLAG_GPS) is advertised only when --gps-time is
 * given, i.e. the operator asserts that the OS clock is GPS-disciplined.
 * TIME_SYNC_FLAG_UTC_VALID is set only when adjtimex() does not return
 * TIME_ERROR and STA_UNSYNC is clear.  A warning is logged whenever either
 * flag changes.  Without the flags, nodes show "0 root" and ignore UTC.
 * Reading a GPS receiver directly is not implemented; with a receiver,
 * chrony + PPS needs no gateway code beyond --gps-time.
 *
 * SIGINT / SIGTERM
 * ────────────────
 * The main loop exits cleanly on SIGINT or SIGTERM, stopping the SX1301.
 */

#include <errno.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/timex.h>
#include <time.h>
#include <unistd.h>

#include "ack_packet.h"
#include "beacon_packet.h"
#include "dedup.h"
#include "emesh_airtime.h"
#include "emesh_frame.h"
#include "emesh_node_caps.h"
#include "emesh_packet_types.h"
#include "emesh_telemetry.h"
#include "gw_heard.h"
#include "gw_locate.h"
#include "gw_lora_peers.h"
#include "gw_msg.h"
#include "gw_registration.h"
#include "gw_upstream.h"
#include "lgw_hal.h"
#include "location_adv.h"
#include "msg_spool.h"
#include "neighbour_adv.h"
#include "time_sync.h"       /* TIME_SYNC_FLAG_* constants only */
#include "time_twoway.h"

/* ═══════════════════════════════════════════════════════════════════════════
 * Configuration
 * ═══════════════════════════════════════════════════════════════════════════ */

/* Beacon period (seconds). */
#define BEACON_INTERVAL_S    60U

/*
 * Registration window: the beacon includes BEACON_NET_FLAG_REG_OPEN for the
 * first REG_WINDOW_S seconds of each beacon interval.  Relays and nodes
 * must transmit their SUBSCRIPTION request within this window.
 * SUBSCRIPTION frames received outside this window are discarded.
 */
#define REG_WINDOW_S         10U

/* Evict nodes silent for longer than this. */
#define REG_NODE_EXPIRY_S  3600U

/* Maximum registered nodes. */
#define REG_MAX_NODES        16U

/* Gateway PAN identifier. */
#define GATEWAY_PAN_ID     0x4555U  /* ASCII 'EU' */

/*
 * Neighbour advertisement interval: how often we send ours, and the value
 * given to registered nodes.
 */
#define GATEWAY_NB_ADV_S    240U

/* Enough to reach stations behind two relays. */
#define GATEWAY_NB_ADV_TTL    3U

/* Frame TTL for gateway-originated frames. */
#define GATEWAY_TTL           7U

/* RX poll interval when idle (microseconds). */
#define RX_POLL_INTERVAL_US   5000U  /* 5 ms */

/* Pause before a reply so that the other radio is back in RX. */
#define GW_REPLY_DELAY_US     40000U

/* How often the message outbox is looked at. */
#define GW_OUTBOX_POLL_MS       500U

/*
 * TDMA slot duration (ms).  Must match TDMA_SLOT_MS in the relay firmware
 * (EuroMeshRelay/src/tdma.h).  Each gateway occupies one beacon slot; slot 0
 * is the default.  Additional gateways should use slot 1, 2, etc.
 */
#define TDMA_SLOT_MS          100U

/* Total beacon slots — must match TDMA_MAX_BEACON_SLOTS in relay tdma.h. */
#define TDMA_MAX_BEACON_SLOTS   8U

/*
 * Collision window (ms): if a peer gateway's beacon is received within this
 * interval of our own beacon we consider the slots to be colliding.
 */
#define GW_COLLISION_WINDOW_MS  (TDMA_SLOT_MS / 2U)  /* 50 ms */

/* Peer gateway timeout: remove if not heard for this many seconds. */
#define GW_PEER_TIMEOUT_S     1920U  /* 32 minutes */

/* ═══════════════════════════════════════════════════════════════════════════
 * Node registry
 * ═══════════════════════════════════════════════════════════════════════════ */

/*
 * TDMA slot allocation.
 * Gateway occupies its own beacon slot.  Registering relays are assigned
 * relay slots starting at TDMA_RELAY_SLOT_BASE.
 * Leaf nodes (EMESH_NODE_TIER_NODE) receive TDMA_NO_SLOT_ASSIGNED (0xFF).
 */
#define TDMA_NO_SLOT_ASSIGNED    0xFFU
#define TDMA_GATEWAY_SLOT        0U
#define TDMA_RELAY_SLOT_BASE     1U   /* relay slots start here */

typedef struct {
    uint32_t node_id;
    uint8_t  capability;
    uint8_t  beacon_slot;     /* TDMA beacon slot, 0xFF = none */
    uint8_t  hop_count;       /* 1 = direct, 2+ = via relay(s) */
    uint8_t  _pad;
    float    last_rssi_dbm;   /* RSSI of last received frame (dBm)            */
    time_t   first_seen;
    time_t   last_seen;
    time_t   last_reg;        /* timestamp of last SUBSCRIPTION */
    /*
     * Geographic location.
     * loc_valid is set when the node itself broadcasts a LOCATION_ADV.
     * last_rssi_dbm is always updated and used by the gateway to contribute
     * an RSSI observation for RSSI-based trilateration (see location_adv.h).
     */
    bool     loc_valid;
    bool     loc_gps;         /* true = live GPS; false = manual / inferred   */
    double   lat_deg;
    double   lon_deg;
    float    alt_m;
    time_t   loc_updated;
    /* Last received telemetry (zeroed until first TELEMETRY DATA frame). */
    bool     telem_valid;
    uint8_t  telem_flags;
    uint16_t telem_batt_mv;
    int16_t  telem_temp_cdeg;
    time_t   telem_updated;
} gw_node_entry_t;

static gw_node_entry_t g_nodes[REG_MAX_NODES];
static uint8_t         g_node_count      = 0U;
/* Monotonic time (ms) a foreign beacon was last heard in each slot; 0 = never. */
static uint64_t g_slot_heard_ms[TDMA_MAX_BEACON_SLOTS];

/* The active beacon slot for this gateway, chosen once listening is over. */
static uint8_t g_my_beacon_slot = 0U;

static uint64_t mono_now_ms(void);
static uint64_t utc_now_ms(void);

/* Frames already handled (DATA and advertisements). */
static dedup_table_t g_dedup;

/* What we and others hear, and the range model used on it. */
static gw_heard_t g_heard;
static double     g_rssi_ref    = GW_LOCATE_REF_DBM;
static double     g_path_loss_n = GW_LOCATE_PATH_N;

/* A slot is busy if a beacon was heard in it during the listening period. */
static bool slot_busy(uint8_t slot)
{
    return g_slot_heard_ms[slot] != 0U
        && (mono_now_ms() - g_slot_heard_ms[slot]) < GW_UPSTREAM_SCAN_TIMEOUT_MS;
}

/* The preferred slot if free, else a random free one, else the preferred. */
static uint8_t pick_free_slot(int preferred)
{
    uint8_t free_slots[TDMA_MAX_BEACON_SLOTS];
    uint8_t n = 0U;
    uint8_t slot;

    if (preferred >= 0 && !slot_busy((uint8_t)preferred)) {
        return (uint8_t)preferred;
    }
    for (slot = 0U; slot < TDMA_MAX_BEACON_SLOTS; slot++) {
        if (!slot_busy(slot)) {
            free_slots[n++] = slot;
        }
    }
    if (n == 0U) {
        return (uint8_t)(preferred >= 0 ? preferred : 0);
    }
    return free_slots[(unsigned int)rand() % n];
}

/*
 * Allocate the lowest available relay/gateway beacon slot by scanning the
 * existing node table.  This correctly reclaims slots freed by expiry or
 * swap-remove without needing a separate counter.
 * Returns TDMA_NO_SLOT_ASSIGNED (0xFF) if all slots are taken.
 */
static uint8_t alloc_relay_slot(void)
{
    uint8_t slot;
    uint8_t i;
    bool    in_use;

    for (slot = TDMA_RELAY_SLOT_BASE; slot < TDMA_MAX_BEACON_SLOTS; slot++) {
        in_use = (slot == g_my_beacon_slot) || slot_busy(slot);
        for (i = 0U; i < g_node_count; i++) {
            if (g_nodes[i].beacon_slot == slot) {
                in_use = true;
                break;
            }
        }
        if (!in_use) {
            return slot;
        }
    }
    return TDMA_NO_SLOT_ASSIGNED; /* all slots taken */
}

/* ── Look-up ─────────────────────────────────────────────────────────────── */

static uint8_t node_find(uint32_t node_id)
{
    uint8_t i;
    for (i = 0U; i < g_node_count; i++) {
        if (g_nodes[i].node_id == node_id) {
            return i;
        }
    }
    return REG_MAX_NODES; /* not found */
}

/* ── Expiry ──────────────────────────────────────────────────────────────── */

/*
 * Any frame from a registered node keeps it alive.  The RSSI is only kept for
 * direct frames: a relayed frame carries the relay's signal strength.
 */
static void node_touch(const emesh_frame_header_t *hdr, float rssi_dbm)
{
    uint8_t idx = node_find(hdr->src_id);

    if (idx >= g_node_count) {
        return;
    }
    g_nodes[idx].last_seen = time(NULL);
    if (hdr->ttl == GATEWAY_TTL || hdr->type == EMESH_PACKET_TYPE_BEACON) {
        g_nodes[idx].last_rssi_dbm = rssi_dbm;
    }
}

static void node_expire(void)
{
    time_t now = time(NULL);
    uint8_t i  = 0U;

    while (i < g_node_count) {
        if ((now - g_nodes[i].last_seen) > (time_t)REG_NODE_EXPIRY_S) {
            printf("[GW] Evicted node 0x%08X (silent for %lds)\n",
                   g_nodes[i].node_id,
                   (long)(now - g_nodes[i].last_seen));
            g_node_count--;
            g_nodes[i] = g_nodes[g_node_count]; /* swap-remove */
            /* re-check swapped entry in same slot */
        } else {
            i++;
        }
    }
}

/* ═══════════════════════════════════════════════════════════════════════════
 * Beacon slot state
 * ═══════════════════════════════════════════════════════════════════════════ */

/*
 * g_my_beacon_slot (declared above) is picked from the free slots after
 * listening, or assigned by the upstream gateway.  It may be bumped
 * automatically when a collision with a peer gateway is detected.
 */

/* UTC time (ms) of our last transmitted beacon. */
static uint64_t g_last_beacon_utc_ms = 0U;

/* ═══════════════════════════════════════════════════════════════════════════
 * Platform time helpers
 * ═══════════════════════════════════════════════════════════════════════════ */

/* UTC milliseconds since the Unix epoch (CLOCK_REALTIME). */
static uint64_t utc_now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    return (uint64_t)ts.tv_sec * 1000ULL
         + (uint64_t)(ts.tv_nsec / 1000000L);
}

/* Monotonic millisecond counter — for interval timing that must not jump. */
static uint64_t mono_now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000ULL
         + (uint64_t)(ts.tv_nsec / 1000000L);
}

/*
 * Compute the next UTC time (ms) at which this gateway should transmit its
 * beacon, given its assigned beacon slot.
 *
 * All gateways align to the same 60 s epoch boundaries derived from
 * CLOCK_REALTIME (NTP-disciplined wall clock).  Slot N fires N×TDMA_SLOT_MS
 * milliseconds after each boundary.  This guarantees non-overlapping
 * transmissions for gateways that share LoRa coverage, as long as their
 * clocks are within a few milliseconds of each other (typical for NTP).
 */
static uint64_t next_beacon_utc_ms(uint8_t slot)
{
    uint64_t now        = utc_now_ms();
    uint64_t period_ms  = (uint64_t)BEACON_INTERVAL_S * 1000ULL;
    uint64_t offset_ms  = (uint64_t)slot * (uint64_t)TDMA_SLOT_MS;

    /* Align to the current period boundary. */
    uint64_t boundary   = (now / period_ms) * period_ms;
    uint64_t candidate  = boundary + offset_ms;

    /* If the candidate is in the past (or right now), advance one period. */
    if (candidate <= now) {
        candidate += period_ms;
    }

    return candidate;
}

/* ═══════════════════════════════════════════════════════════════════════════
 * Sequence counter and random seed
 * ═══════════════════════════════════════════════════════════════════════════ */

/* One counter for every frame this gateway originates. */
static uint16_t g_tx_seq = 0U;

static uint16_t next_seq(void)
{
    return ++g_tx_seq;
}

/*
 * Random start values: with a stable node ID, a restart must not reuse the
 * sequence numbers that others still remember as duplicates.
 */
static void seed_random(void)
{
    uint32_t seed[2];
    FILE    *f = fopen("/dev/urandom", "rb");

    if (f == NULL || fread(seed, sizeof(seed), 1U, f) != 1U) {
        seed[0] = (uint32_t)time(NULL) ^ (uint32_t)getpid();
        seed[1] = (uint32_t)mono_now_ms();
    }
    if (f != NULL) {
        fclose(f);
    }
    srand((unsigned int)seed[0]);
    g_tx_seq = (uint16_t)seed[1];
}

/* ═══════════════════════════════════════════════════════════════════════════
 * Clock validity
 * ═══════════════════════════════════════════════════════════════════════════ */

/* True if the kernel says the UTC clock is synchronised. */
static bool utc_valid(void)
{
    static int   last = -1;
    struct timex tx;
    bool         valid;

    memset(&tx, 0, sizeof(tx)); /* modes = 0: read only */
    valid = adjtimex(&tx) != TIME_ERROR && (tx.status & STA_UNSYNC) == 0;

    if (last != (int)valid) {
        if (!valid) {
            fprintf(stderr, "[GW] WARNING: system clock is not synchronised — "
                            "beacons do not claim valid UTC\n");
        } else if (last >= 0) {
            fprintf(stderr, "[GW] System clock is synchronised again\n");
        }
        last = (int)valid;
    }
    return valid;
}

/* ═══════════════════════════════════════════════════════════════════════════
 * Transmit gate — the only place that keys the radio
 * ═══════════════════════════════════════════════════════════════════════════ */

typedef enum {
    GW_TX_BEACON,
    GW_TX_SUBSCRIPTION,
    GW_TX_REPLY,        /* REG_RESPONSE, TIME_RESP, ACK, RESULT */
    GW_TX_ORIGINATED,   /* everything we send on our own accord */
} gw_tx_kind_t;

/* Set once the listening period is over and we hold a slot. */
static bool           g_gw_ready = false;
static emesh_bucket_t g_airtime;

/*
 * Send a complete frame.  Returns false if it was not sent: not ready yet, no
 * airtime budget, too close to the beacon window (try later), or radio error.
 * buf is not const: TIME_RESP gets its T3 stamped just before sending.
 */
static bool gw_tx(uint8_t *buf, uint8_t len, gw_tx_kind_t kind)
{
    uint32_t us  = emesh_airtime_us(len);
    uint32_t now = (uint32_t)mono_now_ms();

    /* A gateway sends nothing but its SUBSCRIPTION before it is ready. */
    if (!g_gw_ready && kind != GW_TX_SUBSCRIPTION) {
        return false;
    }

    if (kind == GW_TX_ORIGINATED && utc_valid()
        && !emesh_phase_ok(utc_now_ms(), us)) {
        return false;
    }

    if (kind == GW_TX_ORIGINATED
        || (kind == GW_TX_REPLY
            && buf[0] != EMESH_PACKET_TYPE_REG_RESPONSE)) {
        if (!emesh_bucket_try(&g_airtime, us, now)) {
            return false;
        }
    } else {
        emesh_bucket_charge(&g_airtime, us, now);
    }

    if (kind == GW_TX_REPLY) {
        (void)usleep(GW_REPLY_DELAY_US);

        if (buf[0] == EMESH_PACKET_TYPE_TIME_RESP) {
            /* The frame type byte is followed by the payload's type byte. */
            uint8_t    *payload = buf + EMESH_FRAME_HEADER_SIZE;
            time_resp_t resp;

            if (time_resp_decode(payload, TIME_RESP_PAYLOAD_SIZE, &resp)) {
                resp.t3_ms = utc_now_ms();
                (void)time_resp_encode(&resp, payload, TIME_RESP_PAYLOAD_SIZE);
            }
        }
    }

    return lgw_hal_transmit(buf, len);
}

/*
 * Answer a frame addressed to us: ACK if nak_reason is 0, otherwise NAK.
 */
static void gw_send_ack(uint32_t my_id, const emesh_frame_header_t *req,
                        uint8_t nak_reason)
{
    uint8_t              frame[EMESH_FRAME_HEADER_SIZE + 8U];
    emesh_frame_header_t hdr;
    emesh_ack_packet_t   ack;
    size_t               len = 0U;

    memset(&ack, 0, sizeof(ack));
    ack.acked_seq  = req->seq;
    ack.nak_reason = nak_reason;
    ack.flags      = (nak_reason != 0U) ? EMESH_ACK_FLAG_NAK : 0U;
    if (!emesh_ack_encode(&ack, frame + EMESH_FRAME_HEADER_SIZE,
                          sizeof(frame) - EMESH_FRAME_HEADER_SIZE, &len)) {
        return;
    }

    memset(&hdr, 0, sizeof(hdr));
    hdr.type    = EMESH_PACKET_TYPE_ACK;
    hdr.flags   = (nak_reason != 0U) ? EMESH_FRAME_FLAG_NAK : 0U;
    /* hops travelled + 1 */
    hdr.ttl     = (uint8_t)((req->ttl < GATEWAY_TTL)
                            ? (GATEWAY_TTL - req->ttl + 1U) : 1U);
    hdr.src_id  = my_id;
    hdr.dest_id = req->src_id;
    hdr.seq     = next_seq();
    hdr.op      = EMESH_OP(EMESH_OP_CLASS_MESH, 0x00U);
    hdr.length  = (uint8_t)len;
    emesh_frame_encode_header(&hdr, frame);

    if (gw_tx(frame, (uint8_t)(EMESH_FRAME_HEADER_SIZE + len), GW_TX_REPLY)) {
        printf("[GW] %s → 0x%08X  seq=%u  reason=%u\n",
               (nak_reason != 0U) ? "NAK" : "ACK",
               req->src_id, req->seq, nak_reason);
    }
}

/* ═══════════════════════════════════════════════════════════════════════════
 * Messages and commands (gw_msg.c); files shared with emesh-msg
 * ═══════════════════════════════════════════════════════════════════════════ */

static msg_spool_t g_spool;
static gw_msg_t    g_msg;
static uint32_t    g_msg_id; /* our node ID, for gw_send_ack() */

static bool msg_tx(void *ctx, uint8_t *frame, uint8_t len, bool reply)
{
    (void)ctx;
    return gw_tx(frame, len, reply ? GW_TX_REPLY : GW_TX_ORIGINATED);
}

static void msg_send_ack(void *ctx, const emesh_frame_header_t *req,
                         uint8_t nak_reason)
{
    (void)ctx;
    gw_send_ack(g_msg_id, req, nak_reason);
}

static uint64_t msg_utc_ms(void *ctx) { (void)ctx; return utc_now_ms(); }
static bool msg_utc_valid(void *ctx) { (void)ctx; return utc_valid(); }
static uint16_t msg_next_seq(void *ctx) { (void)ctx; return next_seq(); }

static bool msg_random(void *ctx, uint8_t *buf, size_t len)
{
    (void)ctx;
    return msg_spool_random(buf, len);
}

static bool msg_inbox(void *ctx, const char *line)
{
    (void)ctx;
    if (!msg_spool_log(&g_spool, "inbox.log", line)) {
        return false;
    }
    printf("[GW] Message stored in inbox.log\n");
    return true;
}

static void msg_status(void *ctx, const char *line)
{
    (void)ctx;
    printf("[GW] Message: %s\n", line);
    (void)msg_spool_log(&g_spool, "status.log", line);
}

static const gw_msg_ops_t g_msg_ops = {
    msg_tx, msg_send_ack, msg_utc_ms, msg_utc_valid, msg_random, msg_next_seq,
    msg_inbox, msg_status,
};

/*
 * Lock the radio and load the key.  Returns false only if someone else holds
 * the radio; any other problem just leaves messaging off.
 */
static bool msg_start(uint32_t my_id)
{
    uint8_t key[32];
    uint8_t id[4];
    bool    have_key = false;

    g_msg_id = my_id;
    if (!msg_spool_init(&g_spool)) {
        fprintf(stderr, "[GW] No message directory — messaging is off\n");
    } else {
        /* The descriptor stays open, and locked, until we exit. */
        int fd = msg_spool_lock(&g_spool);

        if (fd == -1) {
            fprintf(stderr, "[GW] %s/radio.lock is held — stop "
                            "\"emesh-msg daemon\" first\n", g_spool.dir);
            return false;
        }
        if (fd < 0) {
            fprintf(stderr, "[GW] WARNING: cannot create radio.lock\n");
        }
        switch (msg_spool_load_key(&g_spool, key)) {
        case MSG_KEY_OK:
            have_key = true;
            emesh_key_fingerprint(key, id);
            printf("[GW] Message key loaded  id=%02x%02x%02x%02x\n",
                   id[0], id[1], id[2], id[3]);
            break;
        case MSG_KEY_ABSENT:
            printf("[GW] No message key — queued messages wait "
                   "(emesh-msg keygen, then restart)\n");
            break;
        case MSG_KEY_UNSAFE:
            fprintf(stderr, "[GW] Key file is readable by others — refused "
                            "(chmod 600)\n");
            break;
        default:
            fprintf(stderr, "[GW] Key file is unreadable or malformed\n");
            break;
        }
    }
    gw_msg_init(&g_msg, my_id, have_key ? key : NULL, &g_msg_ops, NULL,
                mono_now_ms());
    memset(key, 0, sizeof(key));
    return true;
}

/* ═══════════════════════════════════════════════════════════════════════════
 * Gateway location (optional; set via --lat / --lon / --alt CLI args)
 * ═══════════════════════════════════════════════════════════════════════════ */

typedef struct {
    bool   valid;
    double lat_deg;
    double lon_deg;
    float  alt_m;
} gw_location_t;

static gw_location_t g_location = { false, 0.0, 0.0, 0.0f };

/* ═══════════════════════════════════════════════════════════════════════════
 * Beacon TX
 * ═══════════════════════════════════════════════════════════════════════════ */

static void send_beacon(uint32_t my_id, uint64_t boot_mono_ms)
{
    uint8_t              frame[EMESH_FRAME_HEADER_SIZE + BEACON_PAYLOAD_SIZE];
    emesh_frame_header_t hdr;
    beacon_payload_t     bp;
    uint64_t             now_ms_utc;
    uint64_t             now_ms_mono;

    memset(&hdr, 0, sizeof(hdr));
    memset(&bp,  0, sizeof(bp));

    now_ms_utc  = utc_now_ms();
    now_ms_mono = mono_now_ms();

    /*
     * The beacon always carries BEACON_NET_FLAG_REG_OPEN because it is only
     * ever transmitted at the start of the registration window.  Nodes know
     * the window duration (REG_WINDOW_S) and stop sending SUBSCRIPTION frames
     * after that.
     */
    bp.sync_flags   = utc_valid() ? TIME_SYNC_FLAG_UTC_VALID : 0U;
    bp.utc_epoch_ms = now_ms_utc;
    bp.pps_tick_ms  = 0U;
    bp.stratum      = gw_upstream_stratum();
    bp.net_flags    = BEACON_NET_FLAG_REG_OPEN;

    bp.telem_flags  = BEACON_TELEM_FLAG_TX_PWR
                    | BEACON_TELEM_FLAG_NODES
                    | BEACON_TELEM_FLAG_UPTIME;
    bp.tx_power_dbm = 14;

    if (gw_upstream_state() == GW_UP_REGISTERED) {
        bp.telem_flags      |= BEACON_TELEM_FLAG_RSSI;
        bp.upstream_rssi_dbm = (int8_t)gw_upstream_peer_rssi();
    } else {
        bp.upstream_rssi_dbm = (int8_t)0x80; /* no upstream (root)            */
    }

    bp.node_count = g_node_count;
    bp.uptime_s   = (uint32_t)((now_ms_mono - boot_mono_ms) / 1000ULL);

    hdr.type    = EMESH_PACKET_TYPE_BEACON;
    hdr.flags   = EMESH_FRAME_FLAG_BROADCAST;
    hdr.ttl     = GATEWAY_TTL;
    hdr.src_id  = my_id;
    hdr.dest_id = EMESH_DEST_BROADCAST;
    hdr.seq     = next_seq();
    hdr.op      = EMESH_OP_MESH_BEACON;
    hdr.length  = BEACON_PAYLOAD_SIZE;

    emesh_frame_encode_header(&hdr, frame);
    (void)beacon_payload_encode(&bp, frame + EMESH_FRAME_HEADER_SIZE,
                                BEACON_PAYLOAD_SIZE);

    if (gw_tx(frame, (uint8_t)(EMESH_FRAME_HEADER_SIZE + BEACON_PAYLOAD_SIZE),
              GW_TX_BEACON)) {
        g_last_beacon_utc_ms = now_ms_utc;
        printf("[GW] Beacon TX  seq=%-4u  slot=%u  utc=%llu ms  "
               "nodes=%u  uptime=%us  peers=%u\n",
               hdr.seq,
               g_my_beacon_slot,
               (unsigned long long)bp.utc_epoch_ms,
               g_node_count,
               bp.uptime_s,
               gw_lora_peers_count());
    } else {
        fprintf(stderr, "[GW] Beacon TX FAILED\n");
    }
}

/* ═══════════════════════════════════════════════════════════════════════════
 * Location advertisement TX
 * ═══════════════════════════════════════════════════════════════════════════ */

/* Returns false if the frame could not go out now and should be retried. */
static bool send_location_adv(uint32_t my_id)
{
    uint8_t              frame[EMESH_FRAME_HEADER_SIZE + LOCATION_ADV_PAYLOAD_SIZE];
    emesh_frame_header_t hdr;
    location_adv_t       loc;

    if (!g_location.valid) {
        return true; /* no location configured — nothing to broadcast */
    }

    loc.lat_deg   = g_location.lat_deg;
    loc.lon_deg   = g_location.lon_deg;
    loc.alt_m     = g_location.alt_m;
    loc.gps_valid = false;                        /* manual config, not GPS  */
    loc.alt_valid = (g_location.alt_m != 0.0f);

    memset(&hdr, 0, sizeof(hdr));
    hdr.type    = EMESH_PACKET_TYPE_LOCATION_ADV;
    hdr.flags   = EMESH_FRAME_FLAG_BROADCAST;
    hdr.ttl     = GATEWAY_TTL;
    hdr.src_id  = my_id;
    hdr.dest_id = EMESH_DEST_BROADCAST;
    hdr.seq     = (uint16_t)(g_tx_seq + 1U); /* used up only if sent */
    hdr.op      = EMESH_OP_MESH_LOCATION_ADV;
    hdr.length  = LOCATION_ADV_PAYLOAD_SIZE;

    emesh_frame_encode_header(&hdr, frame);
    if (location_adv_encode(&loc, frame + EMESH_FRAME_HEADER_SIZE,
                             LOCATION_ADV_PAYLOAD_SIZE) == 0U) {
        return true;
    }

    if (!gw_tx(frame, (uint8_t)(EMESH_FRAME_HEADER_SIZE
                                + LOCATION_ADV_PAYLOAD_SIZE),
               GW_TX_ORIGINATED)) {
        return false;
    }
    (void)next_seq();
    printf("[GW] Location ADV TX  lat=%.6f  lon=%.6f  alt=%.1f m\n",
           loc.lat_deg, loc.lon_deg, (double)loc.alt_m);
    return true;
}

/* ═══════════════════════════════════════════════════════════════════════════
 * Neighbour advertisement TX and position estimates
 * ═══════════════════════════════════════════════════════════════════════════ */

/* True if sent.  Nothing heard, or refused by gw_tx(): try again later. */
static bool send_neighbour_adv(uint32_t my_id, uint64_t now_mono)
{
    uint8_t              frame[EMESH_FRAME_HEADER_SIZE + NB_ADV_MAX_PAYLOAD];
    emesh_frame_header_t hdr;
    nb_adv_payload_t     adv;
    uint8_t              len;

    if (gw_heard_build_adv(&g_heard, now_mono, &adv) == 0U) {
        return false;
    }
    len = nb_adv_encode(&adv, frame + EMESH_FRAME_HEADER_SIZE,
                        NB_ADV_MAX_PAYLOAD);
    if (len == 0U) {
        return false;
    }

    memset(&hdr, 0, sizeof(hdr));
    hdr.type    = EMESH_PACKET_TYPE_NEIGHBOUR_ADV;
    hdr.flags   = EMESH_FRAME_FLAG_BROADCAST;
    hdr.ttl     = GATEWAY_NB_ADV_TTL;
    hdr.src_id  = my_id;
    hdr.dest_id = EMESH_DEST_BROADCAST;
    hdr.seq     = (uint16_t)(g_tx_seq + 1U); /* used up only if sent */
    hdr.op      = EMESH_OP_MESH_NB_ADV;
    hdr.length  = len;
    emesh_frame_encode_header(&hdr, frame);

    if (!gw_tx(frame, (uint8_t)(EMESH_FRAME_HEADER_SIZE + len),
               GW_TX_ORIGINATED)) {
        return false;
    }
    (void)next_seq();
    printf("[GW] Neighbour ADV TX  entries=%u\n", adv.entry_count);
    return true;
}

/* Log where the nodes we know about probably are.  Never sent over the air. */
static void log_estimates(uint32_t my_id, uint64_t now_mono)
{
    uint32_t ids[GW_HEARD_MAX];
    uint8_t  n = gw_heard_targets(&g_heard, now_mono, ids, GW_HEARD_MAX);
    uint8_t  t;

    for (t = 0U; t < n; t++) {
        const gw_heard_entry_t *own = gw_heard_find(&g_heard, ids[t], now_mono);
        gw_heard_obs_t          obs[GW_HEARD_REPORTERS];
        gw_anchor_t             anchors[GW_LOCATE_MAX_ANCHORS];
        uint32_t                anchor_id[GW_LOCATE_MAX_ANCHORS];
        gw_estimate_t           est;
        uint8_t                 n_obs, n_anchors = 0U, i;

        n_obs = gw_heard_reports(&g_heard, ids[t], now_mono, obs,
                                 GW_HEARD_REPORTERS);
        if (own != NULL && g_location.valid) {
            anchors[0].lat_deg = g_location.lat_deg;
            anchors[0].lon_deg = g_location.lon_deg;
            anchors[0].dist_m  = gw_locate_distance(own->rssi_dbm, g_rssi_ref,
                                                    g_path_loss_n);
            anchor_id[0]       = my_id;
            n_anchors          = 1U;
        }
        for (i = 0U; i < n_obs; i++) {
            if (obs[i].has_pos) {
                anchors[n_anchors].lat_deg = obs[i].lat_deg;
                anchors[n_anchors].lon_deg = obs[i].lon_deg;
                anchors[n_anchors].dist_m  =
                    gw_locate_distance(obs[i].rssi_dbm, g_rssi_ref,
                                       g_path_loss_n);
                anchor_id[n_anchors] = obs[i].reporter;
                n_anchors++;
            }
        }

        if (!gw_locate_solve(anchors, n_anchors, &est)) {
            /* No position known: distance only. */
            if (own != NULL) {
                printf("[GW] Estimate 0x%08X: about %.0f m from 0x%08X "
                       "(no anchor position)\n", ids[t],
                       gw_locate_distance(own->rssi_dbm, g_rssi_ref,
                                          g_path_loss_n), my_id);
            }
            for (i = 0U; i < n_obs; i++) {
                printf("[GW] Estimate 0x%08X: about %.0f m from 0x%08X "
                       "(no anchor position)\n", ids[t],
                       gw_locate_distance(obs[i].rssi_dbm, g_rssi_ref,
                                          g_path_loss_n), obs[i].reporter);
            }
        } else if (est.quality == GW_LOC_WITHIN) {
            printf("[GW] Estimate 0x%08X: within %.0f m of 0x%08X\n",
                   ids[t], est.radius_m, anchor_id[0]);
        } else {
            printf("[GW] Estimate 0x%08X: %s  lat=%.6f  lon=%.6f  "
                   "radius=%.0f m  anchors=%u\n",
                   ids[t], (est.quality == GW_LOC_FIX) ? "fix" : "area",
                   est.lat_deg, est.lon_deg, est.radius_m, n_anchors);
        }
    }
}

/* ═══════════════════════════════════════════════════════════════════════════
 * SUBSCRIPTION handler
 * ═══════════════════════════════════════════════════════════════════════════ */

static void handle_subscription(uint32_t my_id,
                                 const emesh_frame_header_t *req_hdr,
                                 const uint8_t *payload,
                                 uint8_t payload_len,
                                 float rssi_dbm)
{
    sub_request_t        req;
    reg_response_t       resp;
    uint8_t              resp_payload[REG_RESPONSE_PAYLOAD_SIZE];
    uint8_t              resp_frame[EMESH_FRAME_HEADER_SIZE
                                    + REG_RESPONSE_PAYLOAD_SIZE];
    emesh_frame_header_t resp_hdr;
    uint8_t              idx;
    bool                 is_new;
    time_t               now = time(NULL);

    /*
     * Infer hop count from TTL decrement.
     *   GATEWAY_TTL = 7: node or relay sets TTL = 7 on first transmission.
     *   Each relay that forwards decrements TTL by 1.
     *   hop_count = GATEWAY_TTL - received_ttl  (minimum 0 = direct)
     *
     * Response TTL must be large enough to traverse the same number of hops
     * in the reverse direction: resp_ttl = hop_count + 1.
     */
    uint8_t hop_count = (req_hdr->ttl < (uint8_t)GATEWAY_TTL)
                        ? (uint8_t)(GATEWAY_TTL - req_hdr->ttl)
                        : 0U;
    uint8_t resp_ttl  = (uint8_t)(hop_count + 1U);

    if (!sub_request_decode(payload, payload_len, &req)) {
        fprintf(stderr, "[GW] Malformed SUBSCRIPTION from 0x%08X\n",
                req_hdr->src_id);
        return;
    }

    gw_heard_set_info(&g_heard, req_hdr->src_id,
                      (uint8_t)EMESH_NODE_TIER(req.capability), 255U);

    idx    = node_find(req_hdr->src_id);
    is_new = (idx == REG_MAX_NODES);

    memset(&resp, 0, sizeof(resp));
    resp.pan_id            = GATEWAY_PAN_ID;
    resp.stratum           = gw_upstream_stratum(); /* child is one higher   */
    resp.nb_adv_interval_s = GATEWAY_NB_ADV_S;

    if (is_new) {
        if (g_node_count >= REG_MAX_NODES) {
            resp.status      = REG_STATUS_FULL;
            resp.beacon_slot = TDMA_NO_SLOT_ASSIGNED;
            printf("[GW] SUBSCRIPTION from 0x%08X REJECTED (table full)\n",
                   req_hdr->src_id);
        } else {
            idx                        = g_node_count;
            g_nodes[idx].node_id       = req_hdr->src_id;
            g_nodes[idx].capability    = req.capability;
            g_nodes[idx].hop_count     = (uint8_t)(hop_count + 1U); /* total hops */
            g_nodes[idx].last_rssi_dbm = rssi_dbm;
            g_nodes[idx].first_seen    = now;
            g_nodes[idx].last_seen     = now;
            g_nodes[idx].last_reg      = now;

            /*
             * Assign a TDMA beacon slot to relay- and gateway-tier nodes.
             * alloc_relay_slot() scans current entries so slots freed by
             * node expiry are immediately reusable.
             * Leaf nodes do not beacon and receive TDMA_NO_SLOT_ASSIGNED.
             */
            {
                uint8_t tier = EMESH_NODE_TIER(req.capability);
                if (tier == EMESH_NODE_TIER_RELAY
                    || tier == EMESH_NODE_TIER_GATEWAY) {
                    g_nodes[idx].beacon_slot = alloc_relay_slot();
                } else {
                    g_nodes[idx].beacon_slot = TDMA_NO_SLOT_ASSIGNED;
                }
            }

            g_node_count++;
            resp.status      = REG_STATUS_OK;
            resp.beacon_slot = g_nodes[idx].beacon_slot;
            printf("[GW] Registered   node 0x%08X  cap=0x%02X  "
                   "rssi=%.0f dBm  slot=%u  hops=%u  (total=%u)\n",
                   req_hdr->src_id, req.capability, rssi_dbm,
                   g_nodes[idx].beacon_slot, g_nodes[idx].hop_count,
                   g_node_count);
        }
    } else {
        g_nodes[idx].capability    = req.capability;
        g_nodes[idx].hop_count     = (uint8_t)(hop_count + 1U);
        g_nodes[idx].last_rssi_dbm = rssi_dbm;
        g_nodes[idx].last_seen     = now;
        g_nodes[idx].last_reg      = now;
        resp.status      = REG_STATUS_OK;
        resp.beacon_slot = g_nodes[idx].beacon_slot; /* keep existing slot  */
        printf("[GW] Re-registered node 0x%08X  cap=0x%02X  "
               "rssi=%.0f dBm  slot=%u  hops=%u\n",
               req_hdr->src_id, req.capability, rssi_dbm,
               g_nodes[idx].beacon_slot, g_nodes[idx].hop_count);
    }

    /* Build and send REG_RESPONSE. */
    if (reg_response_encode(&resp, resp_payload, sizeof(resp_payload)) == 0U) {
        return;
    }

    memset(&resp_hdr, 0, sizeof(resp_hdr));
    resp_hdr.type    = EMESH_PACKET_TYPE_REG_RESPONSE;
    resp_hdr.flags   = 0U;
    resp_hdr.ttl     = resp_ttl;     /* enough TTL to reach multi-hop nodes   */
    resp_hdr.src_id  = my_id;
    resp_hdr.dest_id = req_hdr->src_id;
    resp_hdr.seq     = next_seq();
    resp_hdr.op      = EMESH_OP_MESH_REGISTER;
    resp_hdr.length  = REG_RESPONSE_PAYLOAD_SIZE;

    emesh_frame_encode_header(&resp_hdr, resp_frame);
    memcpy(resp_frame + EMESH_FRAME_HEADER_SIZE,
           resp_payload, REG_RESPONSE_PAYLOAD_SIZE);

    (void)gw_tx(resp_frame, (uint8_t)(EMESH_FRAME_HEADER_SIZE
                                      + REG_RESPONSE_PAYLOAD_SIZE),
                GW_TX_REPLY);
}

/* ═══════════════════════════════════════════════════════════════════════════
 * TIME_REQ handler
 * ═══════════════════════════════════════════════════════════════════════════ */

static void handle_time_req(uint32_t my_id,
                             const emesh_frame_header_t *req_hdr,
                             const uint8_t *payload,
                             uint8_t payload_len,
                             uint64_t t2_ms)
{
    time_req_t           req;
    time_resp_t          resp;
    uint8_t              resp_payload[TIME_RESP_PAYLOAD_SIZE];
    uint8_t              resp_frame[EMESH_FRAME_HEADER_SIZE
                                    + TIME_RESP_PAYLOAD_SIZE];
    emesh_frame_header_t resp_hdr;

    if (!time_req_decode(payload, payload_len, &req)) {
        fprintf(stderr, "[GW] Malformed TIME_REQ from 0x%08X\n",
                req_hdr->src_id);
        return;
    }

    resp.req_seq = req.req_seq;
    resp.t1_ms   = 0U;         /* filled in by the requesting node             */
    resp.t2_ms   = t2_ms;
    resp.t3_ms   = utc_now_ms(); /* stamped again by gw_tx() */

    if (time_resp_encode(&resp, resp_payload, sizeof(resp_payload)) == 0U) {
        return;
    }

    memset(&resp_hdr, 0, sizeof(resp_hdr));
    resp_hdr.type    = EMESH_PACKET_TYPE_TIME_RESP;
    resp_hdr.flags   = 0U;
    resp_hdr.ttl     = (uint8_t)((req_hdr->ttl < GATEWAY_TTL)
                                   ? (GATEWAY_TTL - req_hdr->ttl + 1U)
                                   : 1U);
    resp_hdr.src_id  = my_id;
    resp_hdr.dest_id = req_hdr->src_id;
    resp_hdr.seq     = next_seq();
    resp_hdr.op      = EMESH_OP_MESH_TIME_RESP;
    resp_hdr.length  = TIME_RESP_PAYLOAD_SIZE;

    emesh_frame_encode_header(&resp_hdr, resp_frame);
    memcpy(resp_frame + EMESH_FRAME_HEADER_SIZE,
           resp_payload, TIME_RESP_PAYLOAD_SIZE);

    if (!gw_tx(resp_frame, (uint8_t)(EMESH_FRAME_HEADER_SIZE
                                     + TIME_RESP_PAYLOAD_SIZE),
               GW_TX_REPLY)) {
        return;
    }

    printf("[GW] TIME_RESP  → 0x%08X  t2=%llu ms\n",
           req_hdr->src_id,
           (unsigned long long)resp.t2_ms);
}

/* ═══════════════════════════════════════════════════════════════════════════
 * DATA frame handler
 * ═══════════════════════════════════════════════════════════════════════════ */

/* Returns the NAK reason to answer an ACK_REQUEST with, 0 = ACK. */
static uint8_t handle_data(const emesh_frame_header_t *hdr,
                           const uint8_t *payload, uint8_t payload_len,
                           float rssi_dbm)
{
    uint8_t  op_class = (uint8_t)(hdr->op >> 8);

    printf("[GW] DATA from 0x%08X  rssi=%.0f dBm"
           "  op=0x%04X  seq=%u  len=%u\n",
           hdr->src_id, rssi_dbm, hdr->op, hdr->seq, payload_len);

    if (op_class == EMESH_OP_CLASS_TELEMETRY) {
        emesh_telemetry_t t;
        if (!emesh_telemetry_decode(payload, payload_len, &t)) {
            fprintf(stderr, "[GW]   TELEMETRY payload too short (%u bytes)\n",
                    payload_len);
            return EMESH_NAK_BAD_FORMAT;
        }

        /* Update node table if the sender is registered. */
        uint8_t nidx = node_find(hdr->src_id);
        if (nidx < g_node_count) {
            g_nodes[nidx].telem_valid    = true;
            g_nodes[nidx].telem_flags    = t.flags;
            g_nodes[nidx].telem_batt_mv  = t.batt_mv;
            g_nodes[nidx].telem_temp_cdeg = t.temp_cdeg;
            g_nodes[nidx].telem_updated  = time(NULL);
        }

        printf("[GW]   TELEMETRY:");
        if (t.flags & EMESH_TELEM_FLAG_BATT) {
            printf("  batt=%u mV (%.2fV)%s",
                   t.batt_mv, (double)t.batt_mv / 1000.0,
                   (t.flags & EMESH_TELEM_FLAG_CHARGING) ? " CHG" : "");
        }
        if (t.flags & EMESH_TELEM_FLAG_TEMP) {
            printf("  temp=%.2f C", (double)t.temp_cdeg / 100.0);
        }
        printf("\n");
        return 0U;
    }

    if (payload_len == 0U) {
        printf("[GW]   (empty payload)\n");
        return EMESH_NAK_UNSUPPORTED;
    }

    /* For non-telemetry DATA frames: detect printable ASCII. */
    {
        uint8_t i;
        bool    is_text = true;
        for (i = 0U; i < payload_len; i++) {
            uint8_t c = payload[i];
            if (c == 0U && i == (uint8_t)(payload_len - 1U)) break;
            if (c < 0x20U || c > 0x7EU) { is_text = false; break; }
        }
        if (is_text) {
            char tmp[256];
            uint8_t copy_len = payload_len < 255U ? payload_len : 255U;
            memcpy(tmp, payload, copy_len);
            tmp[copy_len] = '\0';
            printf("[GW]   payload: \"%s\"\n", tmp);
        } else {
            uint8_t i2;
            printf("[GW]   payload hex:");
            for (i2 = 0U; i2 < payload_len; i2++) printf(" %02X", payload[i2]);
            printf("\n");
        }
    }
    return EMESH_NAK_UNSUPPORTED;
}

/* ═══════════════════════════════════════════════════════════════════════════
 * RX dispatch
 * ═══════════════════════════════════════════════════════════════════════════ */

static void dispatch_frame(uint32_t my_id,
                            const uint8_t *raw, uint8_t raw_len,
                            const lgw_rx_meta_t *meta,
                            bool reg_window_open,
                            uint64_t now_mono)
{
    emesh_frame_header_t hdr;
    const uint8_t       *payload;
    uint8_t              payload_len;
    uint64_t             t2_ms;

    if (raw_len < EMESH_FRAME_HEADER_SIZE) {
        return;
    }

    emesh_frame_decode_header(raw, &hdr);

    payload     = raw + EMESH_FRAME_HEADER_SIZE;
    payload_len = (uint8_t)(raw_len - EMESH_FRAME_HEADER_SIZE);

    if (payload_len < hdr.length) {
        return; /* truncated payload */
    }
    if (hdr.src_id == my_id) {
        return; /* our own frame, relayed back */
    }

    node_touch(&hdr, meta->rssi_dbm);
    gw_heard_observe(&g_heard, &hdr, meta->rssi_dbm, meta->snr_db, now_mono);

    /*
     * Beacons from peer gateways are broadcast frames — process them even
     * though they are not addressed to us.  All other non-broadcast frames
     * that are not addressed to this gateway are ignored.
     */
    if (hdr.type != EMESH_PACKET_TYPE_BEACON
        && !emesh_frame_is_for_me(&hdr, my_id)) {
        return;
    }

    /* The same frame may arrive both directly and through a relay. */
    if ((hdr.type == EMESH_PACKET_TYPE_DATA
         || hdr.type == EMESH_PACKET_TYPE_LOCATION_ADV
         || hdr.type == EMESH_PACKET_TYPE_NEIGHBOUR_ADV)
        && dedup_is_duplicate(&g_dedup, hdr.src_id, hdr.type, hdr.seq,
                              (uint32_t)now_mono)) {
        return;
    }

    /* Capture T2 as close to RX as possible. */
    t2_ms = utc_now_ms();

    switch (hdr.type) {

    case EMESH_PACKET_TYPE_BEACON:
        {
            beacon_payload_t bp;
            bool is_gateway_peer = false;

            if (beacon_payload_decode(payload, payload_len, &bp)) {

                if (hdr.src_id != my_id) {
                    bool reg_open = (bp.net_flags & BEACON_NET_FLAG_REG_OPEN) != 0U;

                    /* The beacon's send time shows which slot it uses. */
                    uint64_t heard_slot =
                        (bp.utc_epoch_ms % (BEACON_INTERVAL_S * 1000ULL))
                        / TDMA_SLOT_MS;
                    if (heard_slot < TDMA_MAX_BEACON_SLOTS) {
                        g_slot_heard_ms[heard_slot] = now_mono;
                    }

                    /* Stratum 0 is a gateway; others are taken for relays. */
                    gw_heard_set_info(&g_heard, hdr.src_id,
                                      (bp.stratum == EMESH_STRATUM_GPS)
                                      ? EMESH_NODE_TIER_GATEWAY
                                      : EMESH_NODE_TIER_RELAY,
                                      bp.stratum);

                    /*
                     * Feed every foreign beacon into the upstream state machine.
                     * The module itself filters to stratum-0 sources only.
                     */
                    gw_upstream_on_beacon(hdr.src_id, bp.stratum,
                                          meta->rssi_dbm, reg_open, now_mono);

                    /*
                     * Peer gateway table: track stratum-0 gateways for
                     * topology logging and beacon-slot collision detection.
                     * Only suppress collision detection when we are already
                     * registered with an upstream (slot is managed externally).
                     */
                    if (bp.stratum == EMESH_STRATUM_GPS) {
                        bool is_new = false;
                        gw_lora_peers_update(hdr.src_id,
                                             meta->rssi_dbm,
                                             meta->snr_db,
                                             bp.stratum,
                                             bp.node_count,
                                             t2_ms,
                                             &is_new);
                        is_gateway_peer = true;

                        if (is_new) {
                            printf("[GW] New peer GW 0x%08X  rssi=%.0f dBm  "
                                   "snr=%.1f dB  nodes=%u  (total peers=%u)\n",
                                   hdr.src_id, meta->rssi_dbm, meta->snr_db,
                                   bp.node_count, gw_lora_peers_count());
                        } else {
                            printf("[GW] Peer GW    0x%08X  rssi=%.0f dBm  "
                                   "snr=%.1f dB  nodes=%u\n",
                                   hdr.src_id, meta->rssi_dbm, meta->snr_db,
                                   bp.node_count);
                        }

                        /*
                         * Collision detection: only active in STANDALONE mode.
                         * In REGISTERED state the upstream gateway assigned our
                         * slot, so there is no local collision to resolve.
                         */
                        if (gw_upstream_state() == GW_UP_STANDALONE
                            && g_last_beacon_utc_ms > 0U
                            && gw_lora_peers_collision(g_last_beacon_utc_ms,
                                                        GW_COLLISION_WINDOW_MS)) {
                            uint8_t old_slot = g_my_beacon_slot;

                            g_slot_heard_ms[old_slot] = now_mono; /* taken */
                            g_my_beacon_slot = pick_free_slot(-1);
                            printf("[GW] BEACON COLLISION with 0x%08X — "
                                   "shifting from slot %u to slot %u\n",
                                   hdr.src_id, old_slot, g_my_beacon_slot);
                            /* No new check until we beacon in the new slot. */
                            g_last_beacon_utc_ms = 0U;
                        }
                    } else {
                        /* Relay or secondary-GW beacon — informational only. */
                        printf("[GW] RX Beacon   from 0x%08X  rssi=%.0f dBm  "
                               "snr=%.1f dB  utc=%llu ms  stratum=%u  "
                               "nodes=%u  uptime=%us  reg_open=%d\n",
                               hdr.src_id, meta->rssi_dbm, meta->snr_db,
                               (unsigned long long)bp.utc_epoch_ms,
                               bp.stratum, bp.node_count, bp.uptime_s,
                               reg_open ? 1 : 0);
                    }
                }
                (void)is_gateway_peer;
            } else if (hdr.src_id != my_id) {
                printf("[GW] RX Beacon   from 0x%08X  rssi=%.0f dBm  "
                       "(malformed)\n", hdr.src_id, meta->rssi_dbm);
            }
        }
        break;

    case EMESH_PACKET_TYPE_SUBSCRIPTION:
        /*
         * Only accept registrations during the open window.
         * Frames arriving after the window closes are silently dropped —
         * the node will retry on the next beacon period.
         */
        /* Only the addressed gateway answers, so two never collide. */
        if (hdr.dest_id != my_id) {
            printf("[GW] Broadcast SUBSCRIPTION from 0x%08X — ignored\n",
                   hdr.src_id);
            break;
        }
        if (!reg_window_open) {
            printf("[GW] SUBSCRIPTION from 0x%08X outside reg window — "
                   "ignored\n", hdr.src_id);
            break;
        }
        handle_subscription(my_id, &hdr, payload, hdr.length, meta->rssi_dbm);
        break;

    case EMESH_PACKET_TYPE_TIME_REQ:
        handle_time_req(my_id, &hdr, payload, hdr.length, t2_ms);
        break;

    case EMESH_PACKET_TYPE_DATA:
        if ((hdr.op >> 8) == EMESH_OP_CLASS_CHAT
            || (hdr.op >> 8) == EMESH_OP_CLASS_COMMAND) {
            printf("[GW] DATA from 0x%08X  rssi=%.0f dBm  op=0x%04X  seq=%u  "
                   "len=%u\n", hdr.src_id, meta->rssi_dbm, hdr.op, hdr.seq,
                   hdr.length);
            gw_msg_on_data(&g_msg, &hdr, payload, meta->rssi_dbm,
                           meta->snr_db, now_mono); /* ACKs itself */
        } else {
            uint8_t reason = handle_data(&hdr, payload, hdr.length,
                                         meta->rssi_dbm);

            /* Never acknowledge a broadcast. */
            if (hdr.dest_id == my_id
                && (hdr.flags & EMESH_FRAME_FLAG_ACK_REQUEST) != 0U) {
                gw_send_ack(my_id, &hdr, reason);
            }
        }
        break;

    case EMESH_PACKET_TYPE_REG_RESPONSE:
        /*
         * A REG_RESPONSE addressed to us means we registered with an upstream
         * gateway.  Route it into the upstream state machine.
         */
        if (gw_upstream_state() == GW_UP_REGISTERING
            && hdr.dest_id == my_id
            && hdr.src_id == gw_upstream_peer_id()) {
            reg_response_t rr;
            if (reg_response_decode(payload, hdr.length, &rr)) {
                gw_upstream_on_reg_response(rr.status, rr.beacon_slot,
                                            rr.stratum, now_mono);
            } else {
                fprintf(stderr,
                        "[GW] Malformed REG_RESPONSE from 0x%08X\n",
                        hdr.src_id);
            }
        } else {
            printf("[GW] RX REG_RESPONSE from 0x%08X  rssi=%.0f dBm "
                   "(unexpected — ignored)\n",
                   hdr.src_id, meta->rssi_dbm);
        }
        break;

    case EMESH_PACKET_TYPE_LOCATION_ADV:
        {
            location_adv_t loc;
            if (location_adv_decode(payload, hdr.length, &loc)) {
                gw_heard_set_position(&g_heard, hdr.src_id,
                                      loc.lat_deg, loc.lon_deg, now_mono);
                uint8_t nidx = node_find(hdr.src_id);
                if (nidx < g_node_count) {
                    /* Known registered node — store its self-reported location. */
                    g_nodes[nidx].loc_valid  = true;
                    g_nodes[nidx].loc_gps    = loc.gps_valid;
                    g_nodes[nidx].lat_deg    = loc.lat_deg;
                    g_nodes[nidx].lon_deg    = loc.lon_deg;
                    g_nodes[nidx].alt_m      = loc.alt_m;
                    g_nodes[nidx].loc_updated = time(NULL);
                    printf("[GW] Location ADV from node 0x%08X  "
                           "lat=%.6f  lon=%.6f  alt=%.1f m  %s\n",
                           hdr.src_id, loc.lat_deg, loc.lon_deg,
                           (double)loc.alt_m,
                           loc.gps_valid ? "GPS" : "manual");
                } else {
                    /* Not a registered node — treat as peer gateway location. */
                    gw_heard_set_info(&g_heard, hdr.src_id,
                                      EMESH_NODE_TIER_GATEWAY, 255U);
                    gw_lora_peers_set_location(hdr.src_id,
                                               loc.lat_deg, loc.lon_deg,
                                               loc.alt_m, loc.gps_valid);
                    printf("[GW] Location ADV from GW  0x%08X  "
                           "lat=%.6f  lon=%.6f  alt=%.1f m  %s\n",
                           hdr.src_id, loc.lat_deg, loc.lon_deg,
                           (double)loc.alt_m,
                           loc.gps_valid ? "GPS" : "manual");
                }
            } else {
                fprintf(stderr,
                        "[GW] Malformed LOCATION_ADV from 0x%08X\n",
                        hdr.src_id);
            }
        }
        break;

    case EMESH_PACKET_TYPE_NEIGHBOUR_ADV:
        {
            nb_adv_payload_t adv;
            if (nb_adv_decode(payload, hdr.length, &adv)) {
                gw_heard_report(&g_heard, hdr.src_id, &adv, now_mono);
                printf("[GW] Neighbour ADV from 0x%08X  entries=%u\n",
                       hdr.src_id, adv.entry_count);
            } else {
                fprintf(stderr, "[GW] Malformed NEIGHBOUR_ADV from 0x%08X\n",
                        hdr.src_id);
            }
        }
        break;

    case EMESH_PACKET_TYPE_ACK:
        gw_msg_on_ack(&g_msg, &hdr, payload, now_mono);
        break;

    case EMESH_PACKET_TYPE_TIME_RESP:
        /* Not handled at the gateway level — log only. */
        printf("[GW] RX type=0x%02X from 0x%08X  rssi=%.0f dBm (unhandled)\n",
               hdr.type, hdr.src_id, meta->rssi_dbm);
        break;

    default:
        printf("[GW] RX unknown type=0x%02X from 0x%08X  len=%u\n",
               hdr.type, hdr.src_id, hdr.length);
        break;
    }
}

/* ═══════════════════════════════════════════════════════════════════════════
 * Signal handling
 * ═══════════════════════════════════════════════════════════════════════════ */

static volatile int g_running = 1;

static void sig_handler(int signum)
{
    (void)signum;
    g_running = 0;
}

/* A whole-string decimal number with magnitude up to limit. */
static bool parse_number(const char *s, double limit, double *out)
{
    char  *end;
    double v = strtod(s, &end);

    if (end == s || *end != '\0' || !(v >= -limit && v <= limit)) {
        return false;
    }
    *out = v;
    return true;
}

/* ═══════════════════════════════════════════════════════════════════════════
 * Entry point
 * ═══════════════════════════════════════════════════════════════════════════ */

int main(int argc, char *argv[])
{
    uint32_t      my_id;
    uint64_t      next_beacon_ms;   /* UTC ms of next scheduled beacon         */
    uint64_t      reg_close_utc_ms; /* UTC ms when reg window closes           */
    uint64_t      last_expiry_ms;   /* monotonic ms of last periodic expiry    */
    uint64_t      last_peer_log_ms; /* monotonic ms of last peer table log     */
    uint64_t      last_outbox_ms = 0U; /* monotonic ms of last outbox poll     */
    uint8_t       rx_buf[256];
    uint8_t       rx_len;
    lgw_rx_meta_t rx_meta;
    bool          reg_window_open;
    uint8_t             scheduled_slot;       /* slot next_beacon_ms is for */
    uint64_t            last_beacon_tx_ms;    /* UTC ms, 0 = none yet       */
    bool                gps_time = false;     /* --gps-time                 */
    bool                have_lat = false;
    bool                have_lon = false;
    uint8_t             capability;
    uint64_t            last_loc_adv_mono_ms; /* monotonic ms of last LOCATION_ADV TX */
    uint64_t            last_nb_adv_mono_ms;  /* 0 = none sent yet        */
    gw_upstream_state_t prev_upstream_state;  /* detect STANDALONE→REGISTERED transition */
    const char   *slot_env;
    int           preferred_slot = -1;
    int           i;

    /* Unbuffered stdout so logs appear immediately even when piped to a file. */
    setbuf(stdout, NULL);

    /* ── Signal handlers ─────────────────────────────────────────────────── */
    signal(SIGINT,  sig_handler);
    signal(SIGTERM, sig_handler);

    /* ── Beacon slot selection ───────────────────────────────────────────── */
    /*
     * Priority order:
     *   1. --slot N  command-line argument
     *   2. EUROMESH_BEACON_SLOT environment variable
     *   3. Any free slot (default)
     *
     * 1 and 2 are only preferences: a slot heard in use is never taken.
     * When the upstream SM assigns a slot (REGISTERED state), that takes
     * precedence.
     */
    seed_random();
    slot_env = getenv("EUROMESH_BEACON_SLOT");
    if (slot_env != NULL) {
        int slot_val = atoi(slot_env);
        if (slot_val >= 0 && slot_val < (int)TDMA_MAX_BEACON_SLOTS) {
            preferred_slot = slot_val;
        } else {
            fprintf(stderr,
                    "[GW] Invalid EUROMESH_BEACON_SLOT=%s — ignoring it\n",
                    slot_env);
        }
    }

    for (i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--slot") == 0 && i + 1 < argc) {
            int s = atoi(argv[i + 1]);
            if (s >= 0 && s < (int)TDMA_MAX_BEACON_SLOTS) {
                preferred_slot = s;
            } else {
                fprintf(stderr,
                        "[GW] --slot %d out of range [0,%u] — ignoring it\n",
                        s, (unsigned int)(TDMA_MAX_BEACON_SLOTS - 1U));
            }
            i++;
        } else if (strcmp(argv[i], "--lat") == 0 && i + 1 < argc) {
            have_lat = parse_number(argv[i + 1], 90.0, &g_location.lat_deg);
            i++;
        } else if (strcmp(argv[i], "--lon") == 0 && i + 1 < argc) {
            have_lon = parse_number(argv[i + 1], 180.0, &g_location.lon_deg);
            i++;
        } else if (strcmp(argv[i], "--gps-time") == 0) {
            gps_time = true; /* operator: the OS clock is GPS-disciplined */
        } else if (strcmp(argv[i], "--alt") == 0 && i + 1 < argc) {
            g_location.alt_m = (float)atof(argv[i + 1]);
            i++;
        } else if (strcmp(argv[i], "--rssi-ref") == 0 && i + 1 < argc) {
            double v;
            if (parse_number(argv[i + 1], 150.0, &v)) {
                g_rssi_ref = v;
            } else {
                fprintf(stderr, "[GW] Invalid --rssi-ref — ignoring it\n");
            }
            i++;
        } else if (strcmp(argv[i], "--path-loss-n") == 0 && i + 1 < argc) {
            double v;
            if (parse_number(argv[i + 1], 10.0, &v) && v >= 1.0) {
                g_path_loss_n = v;
            } else {
                fprintf(stderr, "[GW] Invalid --path-loss-n — ignoring it\n");
            }
            i++;
        }
    }

    g_location.valid = have_lat && have_lon;
    if (!g_location.valid && (have_lat || have_lon)) {
        fprintf(stderr, "[GW] Location needs both --lat and --lon in range — "
                        "ignoring it\n");
    }
    capability = (uint8_t)(EMESH_NODE_TIER_GATEWAY
                           | (gps_time ? EMESH_NODE_FLAG_GPS : 0U));

    /* ── Node ID ─────────────────────────────────────────────────────────── */
    my_id = emesh_get_node_id();
    printf("[GW] EuroMesh Gateway  id=0x%08X  cap=0x%02X\n",
           my_id, capability);

    if (g_location.valid) {
        printf("[GW] Location: lat=%.6f  lon=%.6f  alt=%.1f m\n",
               g_location.lat_deg, g_location.lon_deg,
               (double)g_location.alt_m);
    }

    /* ── Peer table ──────────────────────────────────────────────────────── */
    gw_lora_peers_init();

    /* ── Messaging (takes the radio lock before the radio is touched) ────── */
    if (!msg_start(my_id)) {
        return EXIT_FAILURE;
    }

    /* ── SX1301 init ─────────────────────────────────────────────────────── */
    if (!lgw_hal_init()) {
        fprintf(stderr, "[GW] SX1301 init failed — exiting\n");
        return EXIT_FAILURE;
    }

    /* ── Upstream registration state machine ─────────────────────────────── */
    uint64_t boot_mono_ms = mono_now_ms();
    gw_upstream_init(my_id, capability, boot_mono_ms);
    emesh_bucket_init(&g_airtime, (uint32_t)boot_mono_ms);
    dedup_init(&g_dedup);
    gw_heard_init(&g_heard, my_id);

    /* ── Main loop ───────────────────────────────────────────────────────── */
    /*
     * Beaconing does not begin until the upstream state machine reaches
     * REGISTERED or STANDALONE.  Until then the gateway listens, feeds
     * beacons into the upstream SM, and sends SUBSCRIPTION frames as directed.
     *
     * Once ready, next_beacon_ms is set to the next UTC-aligned slot and the
     * normal beacon cycle begins.
     */
    next_beacon_ms       = UINT64_MAX; /* sentinel: do not beacon until ready */
    reg_close_utc_ms     = 0U;
    last_expiry_ms       = boot_mono_ms;
    last_peer_log_ms     = boot_mono_ms;
    last_loc_adv_mono_ms = 0U;         /* 0 → fire on first ready iteration  */
    last_nb_adv_mono_ms  = 0U;
    g_gw_ready           = false;
    scheduled_slot       = 0U;
    last_beacon_tx_ms    = 0U;
    prev_upstream_state  = GW_UP_SCANNING;

    while (g_running) {
        uint64_t now_utc  = utc_now_ms();
        uint64_t now_mono = mono_now_ms();

        /* ── Upstream state machine tick ─────────────────────────────────── */
        if (gw_upstream_tick(now_mono)) {
            /* Upstream SM wants us to send a SUBSCRIPTION. */
            uint8_t sub_buf[EMESH_FRAME_HEADER_SIZE + SUB_REQUEST_PAYLOAD_SIZE];
            uint8_t sub_len = gw_upstream_sub_frame(sub_buf, sizeof(sub_buf),
                                                     next_seq());
            if (sub_len > 0U) {
                if (gw_tx(sub_buf, sub_len, GW_TX_SUBSCRIPTION)) {
                    gw_upstream_sub_sent(now_mono);
                } else {
                    fprintf(stderr, "[GW] SUBSCRIPTION TX failed\n");
                }
            }
        }

        /* ── Transition to ready / slot update ──────────────────────────── */
        {
            gw_upstream_state_t cur = gw_upstream_state();

            if (!g_gw_ready && gw_upstream_is_ready()) {
                g_gw_ready = true;

                g_my_beacon_slot = pick_free_slot(preferred_slot);

                if (cur == GW_UP_REGISTERED) {
                    uint8_t up_slot = gw_upstream_slot();
                    if (up_slot != TDMA_NO_SLOT_ASSIGNED) {
                        g_my_beacon_slot = up_slot;
                    }
                    /* else: upstream ran out of slots — keep our local slot */
                }

                printf("[GW] Ready: upstream=%s  slot=%u  stratum=%u\n",
                       gw_upstream_state_name(),
                       g_my_beacon_slot,
                       gw_upstream_stratum());

                scheduled_slot = g_my_beacon_slot;
                next_beacon_ms = next_beacon_utc_ms(g_my_beacon_slot);

            } else if (g_gw_ready
                       && cur == GW_UP_REGISTERED
                       && prev_upstream_state != GW_UP_REGISTERED) {
                /*
                 * Transitioned into REGISTERED after already beaconing
                 * (e.g., was STANDALONE, yielded to a lower-ID gateway).
                 * Update our beacon slot to the one assigned by upstream.
                 */
                uint8_t up_slot = gw_upstream_slot();
                if (up_slot != TDMA_NO_SLOT_ASSIGNED
                    && up_slot != g_my_beacon_slot) {
                    printf("[GW] Slot updated %u → %u after upstream registration\n",
                           g_my_beacon_slot, up_slot);
                    g_my_beacon_slot = up_slot;
                }
                printf("[GW] Now registered: upstream=%s  slot=%u  stratum=%u\n",
                       gw_upstream_state_name(),
                       g_my_beacon_slot,
                       gw_upstream_stratum());
            }

            prev_upstream_state = cur;
        }

        /* ── Reschedule after a slot change ─────────────────────────────── */
        if (g_gw_ready && scheduled_slot != g_my_beacon_slot) {
            scheduled_slot = g_my_beacon_slot;
            next_beacon_ms = next_beacon_utc_ms(g_my_beacon_slot);
            /* Not a second beacon right after the one just sent. */
            if (next_beacon_ms - last_beacon_tx_ms
                < (uint64_t)BEACON_INTERVAL_S * 500ULL) {
                next_beacon_ms += (uint64_t)BEACON_INTERVAL_S * 1000ULL;
            }
        }

        /* ── Beacon window (UTC-aligned slot) ────────────────────────────── */
        if (g_gw_ready && now_utc >= next_beacon_ms) {
            node_expire();
            send_beacon(my_id, boot_mono_ms);
            last_beacon_tx_ms = now_utc;

            /* Open the registration window. */
            reg_close_utc_ms = now_utc + (uint64_t)REG_WINDOW_S * 1000ULL;

            /* Schedule the next beacon at the proper UTC-aligned slot. */
            next_beacon_ms = next_beacon_utc_ms(g_my_beacon_slot);

            last_expiry_ms = now_mono;
        }

        /* Registration window is only open once we are beaconing. */
        reg_window_open = g_gw_ready && (now_utc < reg_close_utc_ms);

        /* ── RX poll ─────────────────────────────────────────────────────── */
        rx_len = 0U;
        if (lgw_hal_receive(rx_buf, (uint16_t)sizeof(rx_buf),
                            &rx_len, &rx_meta)) {
            dispatch_frame(my_id, rx_buf, rx_len, &rx_meta,
                           reg_window_open, now_mono);
        } else {
            (void)usleep(RX_POLL_INTERVAL_US);
        }

        /* ── Periodic expiry (every minute, only once beaconing) ─────────── */
        if (g_gw_ready && (now_mono - last_expiry_ms) >= 60000U) {
            node_expire();
            gw_lora_peers_expire((time_t)GW_PEER_TIMEOUT_S);
            last_expiry_ms = now_mono;
        }

        /* ── Location ADV (on first beacon and every 5 minutes) ─────────── */
        if (g_gw_ready && g_location.valid
            && (now_mono - last_loc_adv_mono_ms) >= 300000U) {
            if (send_location_adv(my_id)) {
                last_loc_adv_mono_ms = now_mono;
            }
        }

        /* ── Neighbour ADV (every 240 s, once something was heard) ──────── */
        if (g_gw_ready && last_beacon_tx_ms != 0U /* beacon goes first */
            && (last_nb_adv_mono_ms == 0U
                || (now_mono - last_nb_adv_mono_ms)
                   >= (uint64_t)GATEWAY_NB_ADV_S * 1000ULL)
            && send_neighbour_adv(my_id, now_mono)) {
            last_nb_adv_mono_ms = now_mono;
        }

        /* ── Messages: queued files, retries and reassembly timeouts ────── */
        if (g_gw_ready && (now_mono - last_outbox_ms) >= GW_OUTBOX_POLL_MS) {
            msg_spool_feed(&g_spool, &g_msg, now_mono);
            last_outbox_ms = now_mono;
        }
        gw_msg_tick(&g_msg, now_mono);

        /* ── Periodic peer table log (every 5 minutes) ───────────────────── */
        if ((now_mono - last_peer_log_ms) >= 300000U) {
            gw_lora_peers_print();
            log_estimates(my_id, now_mono);
            last_peer_log_ms = now_mono;
        }
    }

    /* ── Shutdown ────────────────────────────────────────────────────────── */
    printf("\n[GW] Shutting down...\n");
    gw_lora_peers_print();
    lgw_hal_stop();
    return EXIT_SUCCESS;
}
