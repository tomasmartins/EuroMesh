/*
 * test_gateway.c — The real gateway_main.c against a fake radio and clock.
 * Each scenario runs in its own process so that module state starts fresh.
 * Gateway log: build/test_gateway_<scenario>.log
 */

#define _DEFAULT_SOURCE  /* mkdtemp */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

#include "ack_packet.h"
#include "beacon_packet.h"
#include "emesh_frame.h"
#include "emesh_node_caps.h"
#include "emesh_app.h"
#include "emesh_packet_types.h"
#include "emesh_secure.h"
#include "emesh_telemetry.h"
#include "fake_lgw_hal.h"
#include "gw_registration.h"
#include "location_adv.h"
#include "neighbour_adv.h"
#include "time_sync.h"
#include "time_twoway.h"

#define MY_ID    0x00000100U
#define NODE_A   0x00000200U
#define NODE_B   0x00000300U
#define NODE_C   0x00000400U
#define PEER_HI  0x00000900U
#define PEER_LO  0x00000050U

#define CHECK(c) do { if (!(c)) { \
    fprintf(stderr, "FAIL %s:%d: %s (t=%llu ms, tx=%d)\n", __FILE__, \
            __LINE__, #c, (unsigned long long)fake_now_ms, fake_tx_count); \
    exit(1); } } while (0)

static uint16_t g_seq = 1000U;

/* ── Helpers ─────────────────────────────────────────────────────────────── */

static void run(uint64_t ms)
{
    uint64_t end = fake_now_ms + ms;

    while (fake_now_ms < end) {
        fake_poll();
    }
}

/* Deliver what is queued and let the gateway handle it. */
static void deliver(void)
{
    fake_poll();
    fake_poll();
}

static void push(uint8_t type, uint8_t flags, uint8_t ttl, uint32_t src,
                 uint32_t dest, uint16_t seq, uint16_t op,
                 const uint8_t *payload, uint8_t len)
{
    uint8_t              f[255];
    emesh_frame_header_t h;

    h.type = type;
    h.flags = flags;
    h.ttl = ttl;
    h.src_id = src;
    h.dest_id = dest;
    h.seq = seq;
    h.op = op;
    h.length = len;
    emesh_frame_encode_header(&h, f);
    memcpy(f + EMESH_FRAME_HEADER_SIZE, payload, len);
    fake_rx(f, (uint8_t)(EMESH_FRAME_HEADER_SIZE + len), -80.0f, true);
}

static void push_sub(uint32_t src, uint32_t dest)
{
    uint8_t p[SUB_REQUEST_PAYLOAD_SIZE] = { 0x03, 0x80, 0, 0xB0, 0, 0 };

    push(EMESH_PACKET_TYPE_SUBSCRIPTION, 0, 7, src, dest, ++g_seq,
         EMESH_OP_MESH_REGISTER, p, sizeof(p));
}

static void push_data(uint32_t src, uint32_t dest, uint16_t seq, uint16_t op,
                      uint8_t len)
{
    uint8_t p[EMESH_TELEM_PAYLOAD_SIZE] = { 0x01, 0x10, 0x0E, 0, 0 };

    push(EMESH_PACKET_TYPE_DATA,
         (uint8_t)(EMESH_FRAME_FLAG_ACK_REQUEST
                   | (dest == EMESH_DEST_BROADCAST
                      ? EMESH_FRAME_FLAG_BROADCAST : 0U)),
         7, src, dest, seq, op, p, len);
}

static void push_beacon(uint32_t src, uint64_t utc_ms)
{
    beacon_payload_t bp;
    uint8_t          p[BEACON_PAYLOAD_SIZE];

    memset(&bp, 0, sizeof(bp));
    bp.sync_flags = TIME_SYNC_FLAG_UTC_VALID;
    bp.utc_epoch_ms = utc_ms;
    bp.net_flags = BEACON_NET_FLAG_REG_OPEN;
    CHECK(beacon_payload_encode(&bp, p, sizeof(p)) != 0U);
    push(EMESH_PACKET_TYPE_BEACON, EMESH_FRAME_FLAG_BROADCAST, 7, src,
         EMESH_DEST_BROADCAST, ++g_seq, EMESH_OP_MESH_BEACON, p, sizeof(p));
}

static emesh_frame_header_t tx_hdr(int i)
{
    emesh_frame_header_t h;

    CHECK(i >= 0 && i < fake_tx_count);
    emesh_frame_decode_header(fake_tx[i].buf, &h);
    return h;
}

static const uint8_t *tx_payload(int i)
{
    return fake_tx[i].buf + EMESH_FRAME_HEADER_SIZE;
}

/* Frames of a type sent since index from; *last gets the latest one. */
static int sent(int from, uint8_t type, int *last)
{
    int i, n = 0;

    for (i = from; i < fake_tx_count; i++) {
        if (fake_tx[i].buf[0] == type) {
            n++;
            if (last != NULL) {
                *last = i;
            }
        }
    }
    return n;
}

static int wait_beacon(void)
{
    int from = fake_tx_count, i = -1;

    while (sent(from, EMESH_PACKET_TYPE_BEACON, &i) == 0) {
        CHECK(fake_now_ms < 40000000ULL);
        fake_poll();
    }
    return i;
}

static beacon_payload_t beacon_of(int i)
{
    beacon_payload_t bp;

    CHECK(beacon_payload_decode(tx_payload(i), tx_hdr(i).length, &bp));
    return bp;
}

static unsigned slot_of(int i)
{
    return (unsigned)(((FAKE_UTC_BASE_MS + fake_tx[i].t_ms) % 60000U) / 100U);
}

static emesh_ack_packet_t ack_of(int i)
{
    emesh_ack_packet_t a;

    CHECK(emesh_ack_decode(&a, tx_payload(i), tx_hdr(i).length, NULL));
    return a;
}

static char g_msg_dir[64];

static void new_msg_dir(void)
{
    strcpy(g_msg_dir, "/tmp/emesh-gw-test-XXXXXX");
    CHECK(mkdtemp(g_msg_dir) != NULL);
    setenv("EMESH_MSG_DIR", g_msg_dir, 1);
}

static void remove_msg_dir(void)
{
    static const char *const names[] = {
        "outbox", "inbox.log", "status.log", "key", "radio.lock", "",
    };
    char path[128];
    int  i;

    for (i = 0; g_msg_dir[0] != '\0' && i < 6; i++) {
        snprintf(path, sizeof(path), "%s/%s", g_msg_dir, names[i]);
        (void)remove(path);
    }
}

static void start(int argc, char **argv)
{
    /* Never the real ~/.emesh-msg. */
    if (getenv("EMESH_MSG_DIR") == NULL) {
        new_msg_dir();
    }
    unsetenv("EUROMESH_KEY_FILE");
    setenv("EUROMESH_NODE_ID", "100", 1);
    unsetenv("EUROMESH_BEACON_SLOT");
    fake_start(argc, argv);
}

static void stop(void)
{
    int i;

    /* One sequence counter for every frame we originate. */
    for (i = 1; i < fake_tx_count; i++) {
        CHECK(tx_hdr(i).seq == (uint16_t)(tx_hdr(i - 1).seq + 1U));
    }
    CHECK(fake_stop() == 0);
    remove_msg_dir();
}

/* ── Root gateway ────────────────────────────────────────────────────────── */

static void scenario_root(void)
{
    char *argv[] = { "gw", "--slot", "2", NULL };
    int   i, b, mark, n;
    uint64_t t0;

    start(3, argv);

    /* Silent for 5 minutes, whatever it is asked. */
    fake_step_ms = 100U;
    while (fake_now_ms < 300000U) {
        push_sub(NODE_A, MY_ID);
        push(EMESH_PACKET_TYPE_TIME_REQ, 0, 7, NODE_A, MY_ID, ++g_seq,
             EMESH_OP_MESH_TIME_REQ, (const uint8_t *)"\x07\x01\x00", 3);
        push_data(NODE_A, MY_ID, ++g_seq, EMESH_OP_TELEMETRY_NODE, 5);
        run(7000U);
    }
    CHECK(fake_tx_count == 0);

    b = wait_beacon();
    CHECK(b == 0);
    CHECK(slot_of(b) == 2U);
    CHECK(beacon_of(b).stratum == 0U);
    CHECK(beacon_of(b).sync_flags == TIME_SYNC_FLAG_UTC_VALID);
    CHECK(beacon_of(b).node_count == 0U);
    fake_step_ms = 5U;

    /* Registration: only a SUBSCRIPTION addressed to us is answered. */
    run(500U);
    mark = fake_tx_count;
    t0 = fake_now_ms;
    push_sub(NODE_A, MY_ID);
    deliver();
    CHECK(sent(mark, EMESH_PACKET_TYPE_REG_RESPONSE, &i) == 1);
    CHECK(tx_hdr(i).dest_id == NODE_A);
    CHECK(tx_payload(i)[1] == REG_STATUS_OK);
    CHECK(tx_payload(i)[4] == 0U);                  /* stratum */
    CHECK(fake_tx[i].t_ms >= t0 + 40U);             /* reply delay */
    mark = fake_tx_count;
    push_sub(NODE_B, EMESH_DEST_BROADCAST);
    push_sub(NODE_B, PEER_HI);
    deliver();
    CHECK(fake_tx_count == mark);
    push_sub(NODE_C, MY_ID);                        /* C stays silent */
    deliver();
    CHECK(sent(mark, EMESH_PACKET_TYPE_REG_RESPONSE, NULL) == 1);

    /* Outside the window. */
    run(12000U);
    mark = fake_tx_count;
    push_sub(NODE_B, MY_ID);
    deliver();
    CHECK(fake_tx_count == mark);

    /* ACK for unicast, none for broadcast or another destination. */
    push_data(NODE_A, MY_ID, 1U, EMESH_OP_TELEMETRY_NODE, 5);
    deliver();
    CHECK(sent(mark, EMESH_PACKET_TYPE_ACK, &i) == 1);
    CHECK(ack_of(i).acked_seq == 1U && ack_of(i).flags == 0U);
    CHECK(tx_hdr(i).dest_id == NODE_A && tx_hdr(i).ttl == 1U);
    mark = fake_tx_count;
    push_data(NODE_A, EMESH_DEST_BROADCAST, 2U, EMESH_OP_TELEMETRY_NODE, 5);
    push_data(NODE_A, PEER_HI, 3U, EMESH_OP_TELEMETRY_NODE, 5);
    deliver();
    CHECK(fake_tx_count == mark);

    /* NAKs. */
    push_data(NODE_A, MY_ID, 4U, EMESH_OP_TELEMETRY_NODE, 3);
    deliver();
    CHECK(sent(mark, EMESH_PACKET_TYPE_ACK, &i) == 1);
    CHECK((tx_hdr(i).flags & EMESH_FRAME_FLAG_NAK) != 0U);
    CHECK(ack_of(i).nak_reason == EMESH_NAK_BAD_FORMAT);
    mark = fake_tx_count;
    push_data(NODE_A, MY_ID, 5U, EMESH_OP_CHAT_TEXT, 5);
    deliver();
    CHECK(sent(mark, EMESH_PACKET_TYPE_ACK, &i) == 1);
    CHECK(ack_of(i).nak_reason == EMESH_NAK_AUTH);     /* no key */

    /* A copy within 3 s is dropped; a later retransmission is answered. */
    mark = fake_tx_count;
    push_data(NODE_A, MY_ID, 5U, EMESH_OP_CHAT_TEXT, 5);
    deliver();
    CHECK(fake_tx_count == mark);
    run(5000U);
    push_data(NODE_A, MY_ID, 5U, EMESH_OP_CHAT_TEXT, 5);
    deliver();
    CHECK(sent(mark, EMESH_PACKET_TYPE_ACK, NULL) == 1);

    /* Several packets in one poll, a bad one first, more than one batch. */
    mark = fake_tx_count;
    fake_rx((const uint8_t *)"garbage-garbage-garbage", 23, -90.0f, false);
    for (n = 0; n < 6; n++) {
        push_data(NODE_A, MY_ID, (uint16_t)(20 + n), EMESH_OP_TELEMETRY_NODE, 5);
    }
    run(1000U);
    CHECK(sent(mark, EMESH_PACKET_TYPE_ACK, NULL) == 6);

    /* Two-way time: T3 is taken after the reply delay. */
    mark = fake_tx_count;
    push(EMESH_PACKET_TYPE_TIME_REQ, 0, 7, NODE_A, MY_ID, ++g_seq,
         EMESH_OP_MESH_TIME_REQ, (const uint8_t *)"\x07\x01\x00", 3);
    deliver();
    CHECK(sent(mark, EMESH_PACKET_TYPE_TIME_RESP, &i) == 1);
    {
        time_resp_t r;
        CHECK(time_resp_decode(tx_payload(i), tx_hdr(i).length, &r));
        CHECK(r.t3_ms >= r.t2_ms + 40U);
    }

    /* Telemetry alone keeps A for 2 h; silent C is evicted after 1 h. */
    CHECK(beacon_of(wait_beacon()).node_count == 2U);
    fake_step_ms = 500U;
    for (n = 0; n < 240; n++) {
        push_data(NODE_A, EMESH_DEST_BROADCAST, ++g_seq,
                  EMESH_OP_TELEMETRY_NODE, 5);
        run(30000U);
    }
    CHECK(beacon_of(wait_beacon()).node_count == 1U);
    fake_step_ms = 5U;

    /* Unsynchronised clock: no claim of valid UTC. */
    fake_unsync = true;
    CHECK(beacon_of(wait_beacon()).sync_flags == 0U);
    fake_unsync = false;

    /* Collision: move to another slot, without a second beacon at once. */
    b = wait_beacon();
    CHECK(slot_of(b) == 2U);
    t0 = fake_tx[b].t_ms;
    push_beacon(PEER_HI, FAKE_UTC_BASE_MS + fake_now_ms);
    deliver();
    fake_step_ms = 20U;
    b = wait_beacon();
    CHECK(slot_of(b) != 2U && slot_of(b) < 8U);
    CHECK(fake_tx[b].t_ms - t0 > 30000U && fake_tx[b].t_ms - t0 < 91000U);
    stop();
}

/* ── Child gateway ───────────────────────────────────────────────────────── */

static void scenario_child(bool gps_time)
{
    char *argv[] = { "gw", "--gps-time", NULL };
    int   i = -1, mark, b;
    uint8_t rr[REG_RESPONSE_PAYLOAD_SIZE] = { 0x06, 0, 0x55, 0x45, 0, 0, 3, 0 };

    start(gps_time ? 2 : 1, argv);
    fake_step_ms = 100U;

    while (fake_tx_count == 0) {
        CHECK(fake_now_ms < 600000U);
        uint64_t next = fake_now_ms + 60000U;

        push_beacon(PEER_LO, FAKE_UTC_BASE_MS + fake_now_ms);
        while (fake_tx_count == 0 && fake_now_ms < next) {
            fake_poll();
        }
    }
    CHECK(fake_tx[0].t_ms >= 300000U);
    CHECK(sent(0, EMESH_PACKET_TYPE_SUBSCRIPTION, &i) == fake_tx_count);
    CHECK(tx_hdr(0).dest_id == PEER_LO);
    CHECK(((tx_payload(0)[1] & EMESH_NODE_FLAG_GPS) != 0U) == gps_time);

    /* Only the chosen upstream may answer. */
    mark = fake_tx_count;
    push(EMESH_PACKET_TYPE_REG_RESPONSE, 0, 1, PEER_HI, MY_ID, ++g_seq,
         EMESH_OP_MESH_REGISTER, rr, sizeof(rr));
    deliver();
    CHECK(sent(mark, EMESH_PACKET_TYPE_BEACON, NULL) == 0);
    push(EMESH_PACKET_TYPE_REG_RESPONSE, 0, 1, PEER_LO, MY_ID, ++g_seq,
         EMESH_OP_MESH_REGISTER, rr, sizeof(rr));
    deliver();

    push_beacon(PEER_LO, FAKE_UTC_BASE_MS + fake_now_ms);
    b = wait_beacon();
    CHECK(beacon_of(b).stratum == 1U);
    CHECK(slot_of(b) == 3U);
    mark = fake_tx_count;
    push_sub(NODE_A, MY_ID);
    deliver();
    CHECK(sent(mark, EMESH_PACKET_TYPE_REG_RESPONSE, &i) == 1);
    CHECK(tx_payload(i)[4] == 1U);
    stop();
}

/* ── Location option ─────────────────────────────────────────────────────── */

static void scenario_location(bool both)
{
    char *argv[] = { "gw", "--lat", "38.72", "--lon", "-9.14", NULL };
    int   i = -1, n;

    start(both ? 5 : 3, argv);
    fake_step_ms = 100U;
    run(900000U);
    n = sent(0, EMESH_PACKET_TYPE_LOCATION_ADV, &i);
    if (both) {
        CHECK(n >= 1);
        CHECK((FAKE_UTC_BASE_MS + fake_tx[i].t_ms) % 60000U >= 1100U);
    } else {
        CHECK(n == 0);
    }
    stop();
}

/* ── Neighbour advertisement ─────────────────────────────────────────────── */

static void scenario_neighbours(void)
{
    char *argv[] = { "gw", "--lat", "38.72", "--lon", "-9.14",
                     "--path-loss-n", "2.7", "--rssi-ref", "-30", NULL };
    nb_adv_payload_t adv;
    uint8_t          p[NB_ADV_MAX_PAYLOAD], len;
    int              i = -1, mark;

    start(9, argv);
    fake_step_ms = 100U;
    run(400000U);
    CHECK(sent(0, EMESH_PACKET_TYPE_NEIGHBOUR_ADV, NULL) == 0); /* empty */

    /* Just after our beacon the phase rule holds the ADV back. */
    (void)wait_beacon();
    mark = fake_tx_count;
    push_beacon(PEER_HI, FAKE_UTC_BASE_MS + fake_now_ms);
    push_data(NODE_A, EMESH_DEST_BROADCAST, ++g_seq,
              EMESH_OP_TELEMETRY_NODE, 5);
    run(61000U);
    CHECK(sent(mark, EMESH_PACKET_TYPE_NEIGHBOUR_ADV, &i) == 1);
    CHECK(tx_hdr(i).ttl == 3U && tx_hdr(i).dest_id == EMESH_DEST_BROADCAST);
    CHECK(tx_hdr(i).op == EMESH_OP_MESH_NB_ADV);
    CHECK((FAKE_UTC_BASE_MS + fake_tx[i].t_ms) % 60000U >= 1100U);
    CHECK(nb_adv_decode(tx_payload(i), tx_hdr(i).length, &adv));
    CHECK(adv.entry_count == 2U);
    CHECK(adv.entries[0].node_id == NODE_A);       /* non-gateway first */
    CHECK(adv.entries[1].node_id == PEER_HI);
    CHECK(adv.entries[0].rssi_dbm == -80);

    /* A peer's report is taken in, and the estimates are logged. */
    adv.entry_count = 1U;
    len = nb_adv_encode(&adv, p, sizeof(p));
    push(EMESH_PACKET_TYPE_NEIGHBOUR_ADV, EMESH_FRAME_FLAG_BROADCAST, 3,
         PEER_HI, EMESH_DEST_BROADCAST, ++g_seq, EMESH_OP_MESH_NB_ADV,
         p, len);
    mark = fake_tx_count;
    run(230000U);
    CHECK(sent(mark, EMESH_PACKET_TYPE_NEIGHBOUR_ADV, NULL) == 1);
    stop();
}

/* ── Messages through the gateway ────────────────────────────────────────── */

static void put_file(const char *name, const void *data, size_t len)
{
    char  path[160];
    FILE *fp;

    snprintf(path, sizeof(path), "%s/%s", g_msg_dir, name);
    fp = fopen(path, "wb");
    CHECK(fp != NULL && fwrite(data, 1U, len, fp) == len && fclose(fp) == 0);
    CHECK(chmod(path, 0600) == 0);
}

static void scenario_messages(void)
{
    static const char hex[] =            /* obviously fake: 00 01 02 ... */
        "000102030405060708090a0b0c0d0e0f"
        "101112131415161718191a1b1c1d1e1f\n";
    char                *argv[] = { "gw", NULL };
    char                 path[160], line[256];
    uint8_t              key[32], pt[64], f[255], nonce[8] = { 1 };
    emesh_frame_header_t h;
    emesh_chat_t         c;
    FILE                *fp;
    uint8_t              n, len;
    int                  i = -1, mark;

    new_msg_dir();
    put_file("key", hex, strlen(hex));
    snprintf(path, sizeof(path), "%s/outbox", g_msg_dir);
    CHECK(mkdir(path, 0700) == 0);
    put_file("outbox/1767225600000000000-00000200-t", "hi", 2U);
    CHECK(emesh_key_parse_hex(hex, key));
    start(1, argv);

    /* The queued message waits for the listening period. */
    fake_step_ms = 100U;
    run(299000U);
    CHECK(fake_tx_count == 0);
    /* Listening takes up to 420 s with jitter, the 8 tries another 60 s. */
    run(250000U);
    CHECK(sent(0, EMESH_PACKET_TYPE_DATA, &i) == 8);       /* 8 tries */
    CHECK(tx_hdr(i).dest_id == NODE_A && tx_hdr(i).op == EMESH_OP_CHAT_TEXT);
    CHECK((FAKE_UTC_BASE_MS + fake_tx[i].t_ms) % 60000U >= 1100U);

    /* An encrypted message is stored and ACKed. */
    c.utc_s = (uint32_t)((FAKE_UTC_BASE_MS + fake_now_ms) / 1000U);
    c.msg_id = 7U;
    c.frag_idx = 0U;
    c.frag_count = 1U;
    c.text = (const uint8_t *)"ola";
    c.text_len = 3U;
    n = emesh_chat_encode(&c, pt, sizeof(pt));
    memset(&h, 0, sizeof(h));
    h.type = EMESH_PACKET_TYPE_DATA;
    h.flags = EMESH_FRAME_FLAG_ACK_REQUEST;
    h.ttl = 7U;
    h.src_id = NODE_A;
    h.dest_id = MY_ID;
    h.seq = 1U;
    h.op = EMESH_OP_CHAT_TEXT;
    len = emesh_secure_seal(key, nonce, &h, pt, n, f + EMESH_FRAME_HEADER_SIZE);
    emesh_frame_encode_header(&h, f);
    mark = fake_tx_count;
    fake_rx(f, (uint8_t)(EMESH_FRAME_HEADER_SIZE + len), -80.0f, true);
    deliver();
    CHECK(sent(mark, EMESH_PACKET_TYPE_ACK, &i) == 1);
    CHECK(ack_of(i).flags == 0U && ack_of(i).acked_seq == 1U);
    snprintf(path, sizeof(path), "%s/inbox.log", g_msg_dir);
    fp = fopen(path, "r");
    CHECK(fp != NULL && fgets(line, sizeof(line), fp) != NULL);
    fclose(fp);
    CHECK(strstr(line, "from=00000200 ") == line);
    CHECK(strstr(line, " ola\n") != NULL);
    CHECK(fake_stop() == 0);   /* retransmissions reuse seq: no stop() */
    remove_msg_dir();
}

int main(void)
{
    static const char *const names[] = {
        "root", "child", "child_gps", "location", "latitude_only",
        "neighbours", "messages",
    };
    int s, failed = 0;

    for (s = 0; s < 7; s++) {
        pid_t pid;
        int   status = 0;

        fflush(NULL);
        pid = fork();
        if (pid == 0) {
            char log[64];

            snprintf(log, sizeof(log), "build/test_gateway_%s.log", names[s]);
            if (freopen(log, "w", stdout) == NULL) {
                exit(1);
            }
            switch (s) {
            case 0:  scenario_root();            break;
            case 1:  scenario_child(false);      break;
            case 2:  scenario_child(true);       break;
            case 3:  scenario_location(true);    break;
            case 4:  scenario_location(false);   break;
            case 5:  scenario_neighbours();      break;
            default: scenario_messages();        break;
            }
            exit(0);
        }
        if (pid < 0 || waitpid(pid, &status, 0) != pid
            || !WIFEXITED(status) || WEXITSTATUS(status) != 0) {
            fprintf(stderr, "test_gateway: scenario %s failed\n", names[s]);
            failed = 1;
        } else {
            printf("test_gateway: scenario %s ok\n", names[s]);
        }
    }
    return failed;
}
