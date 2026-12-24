/*
 * Watch registration state machine, checked against the gateway's codec.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "gw_registration.h"
#include "node_reg.h"

#define WATCH 0x79335483UL
#define GW_A  0xAAAA0001UL
#define GW_B  0xBBBB0002UL

#define CHECK(x) do { if (!(x)) { \
    fprintf(stderr, "%s:%d: failed: %s\n", __FILE__, __LINE__, #x); \
    exit(1); } } while (0)

static node_reg_t r;
static uint16_t   seq;
static uint32_t   now;
static uint8_t    frame[NODE_REG_FRAME_SIZE];
static unsigned   sent;       /* frames produced since start() */

static uint32_t rnd(void)
{
    static uint32_t x = 0x12345678UL;
    x ^= x << 13; x ^= x >> 17; x ^= x << 5;
    return x;
}

static void start(uint32_t t0, bool join)
{
    node_reg_init(&r, WATCH);
    now = t0;
    seq = 100;
    sent = 0;
    if (join) node_reg_join(&r, now);
}

static void beacon(uint32_t gw, int rssi, uint32_t uptime)
{
    node_reg_on_beacon(&r, gw, (int8_t)rssi, 0, true, uptime, true, now, rnd());
}

/* Advance in 1 ms steps until a frame is produced or ms have passed. */
static bool run(uint32_t ms)
{
    for (uint32_t i = 0; i < ms; i++, now++) {
        if (node_reg_poll(&r, now, rnd(), &seq, frame) != 0) {
            sent++;
            return true;
        }
    }
    return false;
}

/* Decode the frame with the gateway's codec; returns the addressed gateway. */
static uint32_t check_frame(int rssi)
{
    emesh_frame_header_t h;
    sub_request_t        q;

    emesh_frame_decode_header(frame, &h);
    CHECK(h.type == EMESH_PACKET_TYPE_SUBSCRIPTION);
    CHECK(h.flags == 0 && h.ttl == 7 && h.length == 6);
    CHECK(h.src_id == WATCH && h.op == EMESH_OP_MESH_REGISTER);
    CHECK(sub_request_decode(frame + EMESH_FRAME_HEADER_SIZE, h.length, &q));
    CHECK(q.capability == 0x80 && q.requested_slots == 0);
    CHECK(q.heard_rssi_dbm == rssi && q.seq == h.seq && h.seq == seq);
    return h.dest_id;
}

/* REG_RESPONSE built by the gateway's codec. */
static node_reg_event_t respond(uint32_t gw, uint32_t dest, uint8_t status)
{
    emesh_frame_header_t h;
    reg_response_t       resp;
    uint8_t              payload[REG_RESPONSE_PAYLOAD_SIZE];

    memset(&resp, 0, sizeof(resp));
    resp.status      = status;
    resp.beacon_slot = TDMA_NO_SLOT_ASSIGNED;
    CHECK(reg_response_encode(&resp, payload, sizeof(payload)) == 8);

    memset(&h, 0, sizeof(h));
    h.type    = EMESH_PACKET_TYPE_REG_RESPONSE;
    h.src_id  = gw;
    h.dest_id = dest;
    h.length  = sizeof(payload);
    return node_reg_on_response(&r, &h, payload, h.length, now);
}

static void join_a(uint32_t uptime)
{
    beacon(GW_A, -90, uptime);
    CHECK(run(3600));
    CHECK(check_frame(-90) == GW_A);
    now += 200;
    CHECK(respond(GW_A, WATCH, REG_STATUS_OK) == NODE_REG_EV_JOINED);
    CHECK(node_reg_is_registered(&r) && r.state == NODE_REG_REGISTERED);
}

static void test_silent_before_join(void)
{
    start(0, false);
    for (int m = 0; m < 30; m++) {
        beacon(GW_A, -60, 1000 + 60u * m);
        CHECK(!run(60000));
    }
    CHECK(respond(GW_A, WATCH, REG_STATUS_OK) == NODE_REG_EV_NONE);
    CHECK(!node_reg_is_registered(&r));

    /* Joined but no usable beacon: still silent. */
    start(0, true);
    CHECK(!run(60000));
    node_reg_on_beacon(&r, GW_A, -60, 255, true, 1, true, now, 0);
    CHECK(!run(20000));
    node_reg_on_beacon(&r, GW_A, -60, 0, false, 1, true, now, 0);
    CHECK(!run(20000));
}

/* Two gateways, many random draws, and a clock wrap. */
static void test_two_gateways_timing(void)
{
    for (int i = 0; i < 3000; i++) {
        uint32_t t0 = (i & 1) ? 0xFFFFFFFFUL - rnd() % 9000u : rnd();
        uint32_t window;
        unsigned n = 0;

        start(t0, true);
        window = now;
        beacon(GW_B, -100, 50);        /* slot 0, weaker            */
        CHECK(!run(100));
        beacon(GW_A, -80, 50);         /* slot 1, stronger          */
        while (run(12000 - (now - window))) {
            uint32_t at = now - window;
            CHECK(at >= 1500 && at <= 8500);
            if (n == 0) CHECK(at <= 3500);
            CHECK(check_frame(-80) == GW_A);
            n++;
            now++;
        }
        /* Nobody answered: 2 or 3 tries, then wait for the next beacon. */
        CHECK(n >= 2 && n <= 3);
        CHECK(r.state == NODE_REG_WAIT_BEACON);
        CHECK(!run(40000));
        beacon(GW_A, -80, 110);
        CHECK(run(3600));
    }
}

static void test_lost_and_foreign_response(void)
{
    start(5000, true);
    beacon(GW_A, -90, 10);
    CHECK(run(3600));
    CHECK(respond(GW_B, WATCH, REG_STATUS_OK) == NODE_REG_EV_NONE);
    CHECK(respond(GW_A, WATCH + 1, REG_STATUS_OK) == NODE_REG_EV_NONE);
    CHECK(!node_reg_is_registered(&r));
    uint32_t first = now;
    now++;
    CHECK(run(4000));                  /* retry after the lost answer */
    CHECK(now - first >= 2000 && now - first <= 3010);
    CHECK(respond(GW_A, WATCH, REG_STATUS_OK) == NODE_REG_EV_JOINED);
    CHECK(respond(GW_A, WATCH, REG_STATUS_OK) == NODE_REG_EV_NONE);
    CHECK(!run(30000));
}

static void test_full(void)
{
    start(0, true);
    beacon(GW_A, -70, 10);
    beacon(GW_B, -100, 10);
    CHECK(run(3600));
    CHECK(check_frame(-70) == GW_A);
    CHECK(respond(GW_A, WATCH, REG_STATUS_FULL) == NODE_REG_EV_REFUSED);
    CHECK(!node_reg_is_registered(&r));

    /* GW_A alone is ignored for 5 minutes. */
    for (int m = 0; m < 3; m++) {
        now += 60000;
        beacon(GW_A, -70, 100);
        CHECK(!run(10000));
    }
    beacon(GW_B, -100, 100);
    CHECK(run(3600));
    CHECK(check_frame(-100) == GW_B);
    CHECK(respond(GW_B, WATCH, REG_STATUS_REJECTED) == NODE_REG_EV_REFUSED);

    now += 120000;                     /* GW_A's exclusion is over    */
    CHECK(!run(10));
    beacon(GW_A, -70, 400);
    CHECK(run(3600));
    CHECK(check_frame(-70) == GW_A);
}

static void test_refresh_and_restart(void)
{
    uint32_t up = 1000;
    uint32_t joined_at;

    start(0xFFFF0000UL, true);         /* wraps during the test       */
    join_a(up);
    joined_at = r.registered_ms;

    /* No TX from the parent's beacons, or others', until 20 minutes. */
    for (int m = 1; m <= 19; m++) {
        now = joined_at + 60000u * m - 5000u;
        CHECK(!run(1));
        up += 60;
        beacon(GW_A, -90, up);
        beacon(GW_B, -50, up);
        CHECK(!run(10000));
    }
    now = joined_at + 1200000u;
    up += 60;
    beacon(GW_B, -50, up);             /* not the parent              */
    CHECK(!run(100));
    beacon(GW_A, -90, up);
    CHECK(run(3600));
    CHECK(check_frame(-90) == GW_A);
    CHECK(node_reg_is_registered(&r)); /* telemetry may continue      */
    CHECK(respond(GW_A, WATCH, REG_STATUS_OK) == NODE_REG_EV_JOINED);

    now += 57000;
    beacon(GW_A, -90, up + 60);
    CHECK(!run(10000));

    now += 50000;                      /* parent restarted            */
    beacon(GW_A, -90, 310);
    CHECK(run(3600));
    CHECK(check_frame(-90) == GW_A);

    /* Unanswered refresh: stay joined and try at the next beacon. */
    now++;
    while (run(9000)) now++;
    CHECK(node_reg_is_registered(&r) && r.state == NODE_REG_REGISTERED);
    now += 50000;
    beacon(GW_A, -90, 370);
    CHECK(run(3600));
}

static void test_parent_lost(void)
{
    start(0, true);
    join_a(10);
    uint32_t heard = r.parent_heard_ms;

    CHECK(!run(199000));
    CHECK(node_reg_is_registered(&r));
    CHECK(!run(2000));
    CHECK(now - heard >= 200000);
    CHECK(!node_reg_is_registered(&r) && r.state == NODE_REG_WAIT_BEACON);

    beacon(GW_B, -95, 500);            /* joins whoever is left       */
    CHECK(run(3600));
    CHECK(check_frame(-95) == GW_B);
    CHECK(respond(GW_B, WATCH, REG_STATUS_OK) == NODE_REG_EV_JOINED);
}

static void test_late_poll(void)
{
    start(0, true);
    beacon(GW_A, -90, 10);
    now += 9000;                       /* loop was blocked            */
    CHECK(!run(30000));
    CHECK(sent == 0 && r.state == NODE_REG_WAIT_BEACON);
}

int main(void)
{
    test_silent_before_join();
    test_two_gateways_timing();
    test_lost_and_foreign_response();
    test_full();
    test_refresh_and_restart();
    test_parent_lost();
    test_late_poll();
    puts("node_reg: ok");
    return 0;
}
