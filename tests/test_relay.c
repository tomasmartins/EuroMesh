/* Host tests of the relay firmware against a simulated radio and clock. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <sys/mman.h>

#include "ack_packet.h"
#include "beacon_packet.h"
#include "csma_mac.h"
#include "emesh_packet_types.h"
#include "neighbour_adv.h"
#include "registration.h"
#include "routing.h"
#include "tdma.h"
#include "fake_sx1276.h"

#define GW    0x11111111U
#define RELAY 0x22222222U
#define RLY2  0x33333333U
#define NODE  0x44444444U
#define PEER  0x55555555U
#define BC    0xFFFFFFFFU
#define UTC0  1800000000000ULL   /* a whole minute */

static void set_id(uint32_t id)
{
    volatile uint32_t *uid = (volatile uint32_t *)0x1FFF7A10UL;
    uid[0] = id; uid[1] = 0; uid[2] = 0;
}

static emesh_frame_header_t mk(uint8_t type, uint32_t src, uint32_t dest,
                               uint16_t seq, uint8_t ttl, uint8_t flags)
{
    emesh_frame_header_t h;

    memset(&h, 0, sizeof(h));
    h.type = type; h.src_id = src; h.dest_id = dest; h.seq = seq;
    h.ttl = ttl; h.flags = flags;
    return h;
}

static void inject(uint32_t t, emesh_frame_header_t h, const uint8_t *p,
                   uint8_t len)
{
    uint8_t f[255];

    h.length = len;
    emesh_frame_encode_header(&h, f);
    memcpy(f + 16, p, len);
    fake_inject(t, f, (uint8_t)(16 + len), -80);
}

static void inject_data(uint32_t t, uint32_t src, uint32_t dest, uint16_t seq,
                        uint8_t ttl, uint8_t flags, uint8_t len)
{
    uint8_t p[239];

    memset(p, 0xA5, sizeof(p));
    p[0] = EMESH_PACKET_TYPE_DATA;
    inject(t, mk(EMESH_PACKET_TYPE_DATA, src, dest, seq, ttl, flags), p, len);
}

static void inject_beacon(uint32_t t, uint32_t src, uint8_t stratum,
                          int8_t upstream, uint16_t seq)
{
    beacon_payload_t b;
    uint8_t p[BEACON_PAYLOAD_SIZE];

    memset(&b, 0, sizeof(b));
    b.sync_flags = TIME_SYNC_FLAG_UTC_VALID;
    b.utc_epoch_ms = UTC0 + t;
    b.stratum = stratum;
    b.net_flags = BEACON_NET_FLAG_REG_OPEN;
    b.telem_flags = BEACON_TELEM_FLAG_RSSI;
    b.upstream_rssi_dbm = upstream;
    assert(beacon_payload_encode(&b, p, sizeof(p)) != 0);
    inject(t, mk(EMESH_PACKET_TYPE_BEACON, src, BC, seq, 1, 0), p, sizeof(p));
}

/* Frames the relay sent of one type (src NULL-filter: any). */
static int sent(uint8_t type, uint32_t src, emesh_frame_header_t *last,
                uint32_t *when)
{
    int i, n = 0;

    for (i = 0; i < fake_tx_count; ++i) {
        emesh_frame_header_t h;

        emesh_frame_decode_header(fake_tx[i].data, &h);
        assert(fake_tx[i].len == 16 + h.length);
        if (h.type != type || (src != 0 && h.src_id != src)) {
            continue;
        }
        n++;
        if (last) *last = h;
        if (when) *when = fake_tx[i].t;
    }
    return n;
}

/* ── A gateway that answers the relay's SUBSCRIPTION with slot 1 ───────── */
static int gw_answers;

static void gateway_hook(const fake_frame_t *f)
{
    emesh_frame_header_t h, r;
    reg_response_t resp;
    uint8_t p[REG_RESPONSE_PAYLOAD_SIZE];

    emesh_frame_decode_header(f->data, &h);
    if (h.type != EMESH_PACKET_TYPE_SUBSCRIPTION || h.dest_id != GW) {
        return;
    }
    memset(&resp, 0, sizeof(resp));
    resp.status = REG_STATUS_OK;
    resp.beacon_slot = 1;
    assert(reg_response_encode(&resp, p, sizeof(p)) != 0);
    r = mk(EMESH_PACKET_TYPE_REG_RESPONSE, GW, h.src_id, (uint16_t)gw_answers, 1, 0);
    inject(f->t + 200, r, p, sizeof(p));
    gw_answers++;
}

static void test_receives(void)
{
    emesh_frame_header_t h;
    int i;

    fake_reset(1000);
    set_id(RELAY);
    /* broadcast of the largest and a small size: both must be heard */
    inject_data(1000, NODE, BC, 1, 7, 0, 239);
    inject_data(3000, NODE, BC, 2, 7, 0, 20);
    fake_run(5000);
    assert(sent(EMESH_PACKET_TYPE_DATA, NODE, &h, NULL) == 2);
    assert(h.ttl == 6 && h.seq == 2 && h.dest_id == BC);
    for (i = 0; i < fake_tx_count; ++i) assert(fake_tx[i].data[16] == 0x04);
}

static void test_registers_and_adopts_slot(uint32_t start_tick)
{
    emesh_frame_header_t h;
    uint32_t when = 0, t;
    int i, beacons = 0;

    fake_reset(start_tick);
    set_id(RELAY);
    fake_on_tx = gateway_hook;
    gw_answers = 0;
    for (t = 10000; t < 600000; t += 60000) {
        /* gateway beacons on the UTC minute */
        inject_beacon(t - 10000 + 60000, GW, 0, -128, (uint16_t)(t / 60000));
    }
    fake_run(590000);
    assert(gw_answers == 1);
    assert(sent(EMESH_PACKET_TYPE_SUBSCRIPTION, RELAY, &h, &when) == 1);
    assert(h.dest_id == GW && h.ttl == 7);
    assert(when >= 60000 + 1500 && when <= 60000 + 3600);
    /* its beacons then sit in slot 1 of each minute, stratum 1 */
    for (i = 0; i < fake_tx_count; ++i) {
        beacon_payload_t b;

        emesh_frame_decode_header(fake_tx[i].data, &h);
        if (h.type != EMESH_PACKET_TYPE_BEACON || fake_tx[i].t < 70000) continue;
        assert(beacon_payload_decode(fake_tx[i].data + 16, h.length, &b));
        assert(b.utc_epoch_ms % 60000 >= 100 && b.utc_epoch_ms % 60000 < 200);
        assert(b.stratum == 1 && b.upstream_rssi_dbm == -80);
        beacons++;
    }
    assert(beacons == 8);   /* one per minute, never two */
}

static void test_gateway_lost(void)
{
    emesh_frame_header_t h;
    beacon_payload_t b;
    uint32_t when = 0;
    int i, last = -1;

    fake_reset(1000);
    set_id(RELAY);
    fake_on_tx = gateway_hook;
    gw_answers = 0;
    inject_beacon(60000, GW, 0, -128, 1);
    fake_run(400000);
    for (i = 0; i < fake_tx_count; ++i) {
        emesh_frame_decode_header(fake_tx[i].data, &h);
        if (h.type == EMESH_PACKET_TYPE_BEACON) { last = i; when = fake_tx[i].t; }
    }
    assert(last >= 0 && when > 300000);
    emesh_frame_decode_header(fake_tx[last].data, &h);
    assert(beacon_payload_decode(fake_tx[last].data + 16, h.length, &b));
    assert(b.upstream_rssi_dbm == -128);
    assert(b.utc_epoch_ms % 60000 < 100);   /* back on slot 0 */
}

static void test_no_standalone_parent(void)
{
    fake_reset(1000);
    set_id(RELAY);
    inject_beacon(5000, RLY2, 1, -128, 1);
    inject_beacon(65000, RLY2, 1, -128, 2);
    fake_run(100000);
    assert(sent(EMESH_PACKET_TYPE_SUBSCRIPTION, 0, NULL, NULL) == 0);
}

static void test_subscription(void)
{
    sub_request_t req;
    uint8_t p[SUB_REQUEST_PAYLOAD_SIZE];
    emesh_frame_header_t h;

    memset(&req, 0, sizeof(req));
    assert(sub_request_encode(&req, p, sizeof(p)) != 0);
    fake_reset(1000);
    set_id(RELAY);
    inject(1000, mk(EMESH_PACKET_TYPE_SUBSCRIPTION, NODE, GW, 1, 7, 0), p, sizeof(p));
    inject(2000, mk(EMESH_PACKET_TYPE_SUBSCRIPTION, NODE, BC, 2, 7, 0), p, sizeof(p));
    fake_run(5000);
    assert(fake_tx_count == 0);

    fake_reset(1000);
    inject(1000, mk(EMESH_PACKET_TYPE_SUBSCRIPTION, NODE, RELAY, 1, 7, 0), p, sizeof(p));
    /* inside the registration window that follows the first beacon */
    inject(60500, mk(EMESH_PACKET_TYPE_SUBSCRIPTION, PEER, RELAY, 1, 7, 0), p, sizeof(p));
    fake_run(70000);
    assert(sent(EMESH_PACKET_TYPE_REG_RESPONSE, RELAY, &h, NULL) == 2);
    assert(h.dest_id == PEER);
    assert(sent(EMESH_PACKET_TYPE_SUBSCRIPTION, 0, NULL, NULL) == 0);
}

static void test_forwarding(void)
{
    emesh_frame_header_t h;
    uint32_t when;
    int i, fwd = 0;

    /* cancelled when another relay's copy is overheard first */
    fake_reset(1000);
    set_id(RELAY);
    inject_data(1000, NODE, BC, 1, 7, 0, 20);
    inject_data(1100, NODE, BC, 1, 6, 0, 20);
    fake_run(5000);
    assert(fake_tx_count == 0);

    /* forwarded once; a copy at once is ignored; a retry after 5 s passes */
    fake_reset(1000);
    inject_data(1000, NODE, PEER, 1, 7, 1, 20);
    inject_data(1005, NODE, PEER, 1, 7, 1, 20);
    inject_data(6000, NODE, PEER, 1, 7, 1, 20);
    inject_data(9000, NODE, PEER, 2, 1, 1, 20);   /* ttl spent */
    fake_run(12000);
    assert(sent(EMESH_PACKET_TYPE_DATA, NODE, &h, NULL) == 2);
    assert(h.ttl == 6 && h.flags == 1);
    assert(sent(EMESH_PACKET_TYPE_ACK, 0, NULL, NULL) == 0);

    /* an ACK crosses; registration and time traffic does not */
    fake_reset(1000);
    {
        uint8_t p[8] = { EMESH_PACKET_TYPE_ACK, 0, 1, 0 };
        inject(1000, mk(EMESH_PACKET_TYPE_ACK, PEER, NODE, 9, 1 + 6, 0), p, 4);
        p[0] = EMESH_PACKET_TYPE_TIME_REQ;
        inject(2000, mk(EMESH_PACKET_TYPE_TIME_REQ, PEER, NODE, 10, 7, 0), p, 3);
        p[0] = EMESH_PACKET_TYPE_REG_RESPONSE;
        inject(3000, mk(EMESH_PACKET_TYPE_REG_RESPONSE, PEER, NODE, 11, 7, 0), p, 8);
    }
    fake_run(5000);
    assert(fake_tx_count == 1);
    assert(sent(EMESH_PACKET_TYPE_ACK, PEER, &h, NULL) == 1 && h.ttl == 6);

    /* the destination says it hears the source: stay quiet */
    fake_reset(1000);
    {
        nb_adv_payload_t adv;
        uint8_t p[NB_ADV_MAX_PAYLOAD];
        uint8_t len;

        memset(&adv, 0, sizeof(adv));
        adv.entry_count = 1;
        adv.entries[0].node_id = NODE;
        adv.entries[0].rssi_dbm = -90;
        len = nb_adv_encode(&adv, p, sizeof(p));
        inject(1000, mk(EMESH_PACKET_TYPE_NEIGHBOUR_ADV, PEER, BC, 1, 1, 0), p, len);
    }
    inject_data(2000, NODE, PEER, 1, 7, 0, 20);
    inject_data(3000, NODE, RLY2, 2, 7, 0, 20);
    fake_run(5000);
    assert(sent(EMESH_PACKET_TYPE_DATA, NODE, &h, &when) == 1 && h.dest_id == RLY2);

    /* a long frame heard just before the minute waits out the beacon slots */
    fake_reset(1000);
    inject_beacon(1000, GW, 0, -128, 1);
    inject_data(59500, NODE, BC, 1, 7, 0, 239);
    fake_run(65000);
    for (i = 0; i < fake_tx_count; ++i) {
        emesh_frame_decode_header(fake_tx[i].data, &h);
        if (h.type == EMESH_PACKET_TYPE_DATA) {
            assert((UTC0 + fake_tx[i].t) % 60000 >= 1100);
            assert(fake_tx[i].t > 60000);
            fwd++;
        }
    }
    assert(fwd == 1);
}

static void test_nak(void)
{
    emesh_frame_header_t h;
    emesh_ack_packet_t ack;
    int i;

    fake_reset(1000);
    set_id(RELAY);
    inject_data(1000, NODE, RELAY, 5, 6, 1, 20);
    inject_data(2000, NODE, RELAY, 5, 6, 1, 20);  /* duplicate: answered again */
    inject_data(3000, NODE, RELAY, 6, 7, 0, 20);  /* no ACK_REQUEST: dropped */
    fake_run(5000);
    assert(fake_tx_count == 2);
    for (i = 0; i < 2; ++i) {
        emesh_frame_decode_header(fake_tx[i].data, &h);
        assert(h.type == EMESH_PACKET_TYPE_ACK && h.dest_id == NODE);
        assert(h.flags == EMESH_FRAME_FLAG_NAK && h.ttl == 2);
        assert(emesh_ack_decode(&ack, fake_tx[i].data + 16, h.length, NULL));
        assert(ack.acked_seq == 5 && ack.nak_reason == EMESH_NAK_UNSUPPORTED);
    }
}

/*
 * Two relays in range of each other: run each with what the other sent and
 * check the flood dies out.
 */
static void test_two_relays(void)
{
    uint8_t a_out[255], b_out[255], a_len, b_len;
    emesh_frame_header_t h;

    fake_reset(1000);
    set_id(RELAY);
    inject_data(1000, NODE, BC, 1, 7, 0, 20);
    fake_run(5000);
    assert(fake_tx_count == 1);
    a_len = fake_tx[0].len;
    memcpy(a_out, fake_tx[0].data, a_len);

    fake_reset(1000);
    set_id(RLY2);
    fake_inject(2000, a_out, a_len, -80);      /* B hears only A */
    fake_run(5000);
    assert(fake_tx_count == 1);
    b_len = fake_tx[0].len;
    memcpy(b_out, fake_tx[0].data, b_len);

    fake_reset(1000);
    set_id(RELAY);
    inject_data(1000, NODE, BC, 1, 7, 0, 20);
    fake_inject(2000, b_out, b_len, -80);      /* A hears B's copy */
    fake_run(10000);
    assert(sent(EMESH_PACKET_TYPE_DATA, NODE, &h, NULL) == 1);
}

static void test_nb_adv(void)
{
    emesh_frame_header_t h;

    fake_reset(1000);
    set_id(RELAY);
    inject_data(239000, NODE, BC, 1, 7, 0, 20);
    fake_run(250000);
    assert(sent(EMESH_PACKET_TYPE_NEIGHBOUR_ADV, RELAY, &h, NULL) == 1);
    assert(h.ttl == 1 && h.length == NB_ADV_HEADER_SIZE + NB_ADV_ENTRY_SIZE);
}

static void test_units(void)
{
    static sx1276_t radio;
    csma_mac_t mac;
    emesh_frame_header_t h = mk(EMESH_PACKET_TYPE_DATA, RELAY, BC, 1, 7, 0);
    uint8_t p[240] = { 0 };
    int ok = 0;

    fake_reset(0);
    csma_mac_init(&mac, &radio, 1, 2, 3);
    assert(csma_mac_send(&mac, &h, p, 240) == HAL_ERROR);
    mac.bucket.level_us = 0;
    ok = csma_mac_send(&mac, &h, p, 20);
    assert(ok == HAL_BUSY && fake_tx_count == 0);

    /* slot timing across the tick wrap */
    assert(tdma_next_beacon_utc_ms(0xFFFFFF00U, UTC0 + 59000, 1,
                                   0xFFFFFF00U - 58000U)
           == (uint32_t)(0xFFFFFF00U + 1100U));
}

int main(void)
{
    void *uid = mmap((void *)0x1FFF7000UL, 4096, PROT_READ | PROT_WRITE,
                     MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1, 0);
    assert(uid == (void *)0x1FFF7000UL);

    test_receives();
    test_registers_and_adopts_slot(1000);
    test_registers_and_adopts_slot(0xFFFFFFFFU - 200000U);   /* tick wrap */
    test_gateway_lost();
    test_no_standalone_parent();
    test_subscription();
    test_forwarding();
    test_nak();
    test_two_relays();
    test_nb_adv();
    test_units();
    puts("test_relay: ok");
    return 0;
}
