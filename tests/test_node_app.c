/*
 * Watch chat and commands (node_app) against the gateway's gw_msg.
 * The key is obviously fake; NVS is an array in memory.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ack_packet.h"
#include "node_app.h"
#include "gw_msg.h"

#define WATCH 0x79335483UL
#define GW    0xAAAA0001UL
#define EPOCH 1767225600000ULL

#define CHECK(x) do { if (!(x)) { \
    fprintf(stderr, "%s:%d: failed: %s\n", __FILE__, __LINE__, #x); \
    exit(1); } } while (0)

static node_app_t w;
static gw_msg_t   g;
static uint32_t   g_now, g_rand = 1U;
static unsigned   g_loss;
static bool       g_joined, g_clock, g_nvs_ok;
static int        w_tx, g_drop_acks, g_drop_results, buzzes, inbox_n;
static uint16_t   w_seq, g_seq, interval;
static uint32_t   nvs_val[2];
static bool       nvs_set[2];
static char       status[160], inbox[4096];
static uint8_t    last_w[255], last_w_len, last_g[255], last_g_len;

typedef struct { uint8_t to_watch, len, buf[255]; } air_t;
static air_t g_air[64];
static int   g_air_n;

static uint32_t rnd32(void)
{
    g_rand = g_rand * 1103515245U + 12345U;
    return g_rand >> 8;
}

static void on_air(bool to_watch, const uint8_t *f, uint8_t len)
{
    if (rnd32() % 100U < g_loss) return;
    CHECK(g_air_n < 64);
    g_air[g_air_n].to_watch = to_watch;
    g_air[g_air_n].len = len;
    memcpy(g_air[g_air_n++].buf, f, len);
}

/* Watch side. */
static bool w_send(void *c, const uint8_t *f, uint8_t len, bool reply)
{
    (void)c;
    CHECK(g_joined);                       /* never before JOIN */
    w_tx++;
    memcpy(last_w, f, len);
    last_w_len = len;
    if (reply && f[0] == EMESH_PACKET_TYPE_ACK && g_drop_acks > 0) {
        g_drop_acks--;
    } else if (reply && f[0] == EMESH_PACKET_TYPE_DATA && g_drop_results > 0) {
        g_drop_results--;
    } else {
        on_air(false, f, len);
    }
    return true;
}
static bool     w_can_tx(void *c) { (void)c; return g_joined; }
static uint64_t w_utc(void *c) { (void)c; return g_clock ? EPOCH + g_now : 0U; }
static uint32_t w_random(void *c) { (void)c; return rnd32(); }
static uint16_t w_next_seq(void *c) { (void)c; return ++w_seq; }
static int      slot(const char *n) { return strcmp(n, NODE_APP_NVS_BOOT) != 0; }
static bool w_get(void *c, const char *n, uint32_t *v)
{
    (void)c;
    *v = nvs_val[slot(n)];
    return nvs_set[slot(n)];
}
static bool w_put(void *c, const char *n, uint32_t v)
{
    (void)c;
    if (!g_nvs_ok) return false;
    nvs_val[slot(n)] = v;
    nvs_set[slot(n)] = true;
    return true;
}
static void w_buzz(void *c) { (void)c; buzzes++; }
static void w_interval(void *c, uint16_t s) { (void)c; interval = s; }
static void w_status(void *c, emesh_telemetry_t *t, uint32_t *up)
{
    (void)c;
    t->flags = EMESH_TELEM_FLAG_BATT;
    t->batt_mv = 3900;
    *up = 77;
}
static const node_app_ops_t W_OPS = {
    w_send, w_can_tx, w_utc, w_random, w_next_seq, w_get, w_put,
    w_buzz, w_interval, w_status,
};

/* Gateway side. */
static bool g_tx(void *c, uint8_t *f, uint8_t len, bool reply)
{
    (void)c; (void)reply;
    memcpy(last_g, f, len);
    last_g_len = len;
    on_air(true, f, len);
    return true;
}
static void g_ack(void *c, const emesh_frame_header_t *req, uint8_t reason)
{
    uint8_t              f[32];
    emesh_frame_header_t h;
    emesh_ack_packet_t   a;
    size_t               len = 0U;

    (void)c;
    memset(&a, 0, sizeof(a));
    a.acked_seq  = req->seq;
    a.nak_reason = reason;
    a.flags      = reason != 0U ? EMESH_ACK_FLAG_NAK : 0U;
    CHECK(emesh_ack_encode(&a, f + 16, 16U, &len));
    memset(&h, 0, sizeof(h));
    h.type = EMESH_PACKET_TYPE_ACK;
    h.ttl = 1U;
    h.src_id = GW;
    h.dest_id = req->src_id;
    h.seq = ++g_seq;
    h.length = (uint8_t)len;
    emesh_frame_encode_header(&h, f);
    on_air(true, f, (uint8_t)(16U + len));
}
static uint64_t g_utc(void *c) { (void)c; return EPOCH + g_now; }
static bool     g_valid(void *c) { (void)c; return true; }
static bool     g_random(void *c, uint8_t *b, size_t n)
{
    (void)c;
    while (n-- > 0U) b[n] = (uint8_t)rnd32();
    return true;
}
static uint16_t g_next_seq(void *c) { (void)c; return ++g_seq; }
static bool g_inbox(void *c, const char *l)
{
    (void)c;
    inbox_n++;
    snprintf(inbox, sizeof(inbox), "%s", l);
    return true;
}
static void g_status(void *c, const char *l)
{
    (void)c;
    snprintf(status, sizeof(status), "%s", l);
}
static const gw_msg_ops_t G_OPS = {
    g_tx, g_ack, g_utc, g_valid, g_random, g_next_seq, g_inbox, g_status,
};

static uint8_t KEY[32];

static void reboot(void)
{
    node_app_init(&w, WATCH, &W_OPS, NULL);
    node_app_set_key(&w, KEY);
}

static void setup(unsigned loss)
{
    g_now += 5000U;
    g_loss = loss;
    g_joined = g_clock = g_nvs_ok = true;
    w_tx = g_drop_acks = g_drop_results = buzzes = inbox_n = g_air_n = 0;
    nvs_set[0] = nvs_set[1] = false;
    reboot();
    gw_msg_init(&g, GW, KEY, &G_OPS, NULL, g_now);
}

static void deliver(bool to_watch, const uint8_t *f, uint8_t len)
{
    emesh_frame_header_t h;

    emesh_frame_decode_header(f, &h);
    CHECK(h.length == len - 16);
    if (to_watch) {
        if (h.type == EMESH_PACKET_TYPE_ACK) node_app_on_ack(&w, &h, f + 16);
        else (void)node_app_on_data(&w, &h, f + 16, g_now);
    } else {
        if (h.type == EMESH_PACKET_TYPE_ACK) gw_msg_on_ack(&g, &h, f + 16, g_now);
        else gw_msg_on_data(&g, &h, f + 16, -80.0f, 7.0f, g_now);
    }
}

static void run(uint32_t ms)
{
    for (uint32_t end = g_now + ms; g_now != end; ) {
        g_now += 50U;
        node_app_tick(&w, g_now);
        gw_msg_tick(&g, g_now);
        while (g_air_n > 0) {
            air_t p = g_air[0];
            memmove(g_air, g_air + 1, (size_t)--g_air_n * sizeof(g_air[0]));
            deliver(p.to_watch, p.buf, p.len);
        }
    }
}

static void say(const char *t)
{
    CHECK(gw_msg_send_text(&g, WATCH, (const uint8_t *)t, strlen(t), "m",
                           g_now));
}

static void cmd(uint8_t c, const uint8_t *args, uint8_t n)
{
    CHECK(gw_msg_send_cmd(&g, WATCH, c, args, n, "c", g_now));
    run(30000U);
}

static void test_chat(void)
{
    /* Both ways, with one lost ACK: shown once. */
    setup(0U);
    g_drop_acks = 1;
    say("ol\xC3\xA1\n");
    run(30000U);
    CHECK(w.hist_count == 1 && w_tx == 2);
    CHECK(strcmp(node_app_message(&w, 0)->text, "ola ") == 0);
    CHECK(strcmp(status, "m delivered") == 0);
    CHECK(node_app_send_text(&w, GW, "OK", g_now));
    run(30000U);
    CHECK(w.out == NODE_APP_OUT_DELIVERED && inbox_n == 1);
    CHECK(strstr(inbox, " OK") != NULL);

    /* Broadcast reply: twice, shown once. */
    CHECK(node_app_send_text(&w, EMESH_DEST_BROADCAST, "Yes", g_now));
    w_tx = 0;
    run(30000U);
    CHECK(w.out == NODE_APP_OUT_SENT && w_tx == 2 && inbox_n == 2);

    /* Nobody answers: 8 tries. */
    g_loss = 100U;
    w_tx = 0;
    CHECK(node_app_send_text(&w, GW, "No", g_now));
    run(90000U);
    CHECK(w.out == NODE_APP_OUT_FAILED && w_tx == 8);

    /* Not joined: shown, but not a single frame; no reply possible. */
    setup(0U);
    g_joined = false;
    say("hi");
    run(90000U);
    cmd(EMESH_CMD_PING, NULL, 0U);
    CHECK(w.hist_count == 1 && w_tx == 0);
    CHECK(!node_app_send_text(&w, GW, "OK", g_now));

    /* No key: refused with a NAK, nothing sent encrypted. */
    node_app_set_key(&w, NULL);
    g_joined = true;
    say("hi");
    run(30000U);
    CHECK(w.hist_count == 1);
    CHECK(strcmp(status, "m REJECTED (no key or wrong key)") == 0);
    CHECK(!node_app_send_text(&w, GW, "OK", g_now));
}

static void test_nonce(void)
{
    uint8_t first[8];

    /* A reboot takes a new boot counter, so no nonce repeats. */
    setup(0U);
    CHECK(node_app_send_text(&w, GW, "OK", g_now));
    memcpy(first, w.out_frame + 17, 8U);
    reboot();
    CHECK(node_app_send_text(&w, GW, "OK", g_now));
    CHECK(memcmp(first, w.out_frame + 17, 4U) != 0);

    /* NVS failure: nothing is sent. */
    setup(0U);
    g_nvs_ok = false;
    CHECK(!node_app_send_text(&w, GW, "OK", g_now));
    cmd(EMESH_CMD_BUZZ, NULL, 0U);
    CHECK(w_tx == 0 && buzzes == 0);
}

static void test_commands(void)
{
    static const uint8_t two[2] = { 2, 0 };
    uint8_t              old[255], res[255], old_len, res_len;

    setup(0U);
    cmd(EMESH_CMD_PING, NULL, 0U);
    CHECK(strcmp(status, "c OK") == 0);
    cmd(EMESH_CMD_STATUS, NULL, 0U);
    CHECK(strstr(status, "batt=3900mV") != NULL);
    CHECK(strstr(status, "uptime=77s") != NULL);
    cmd(EMESH_CMD_SET_INTERVAL, two, 2U);
    CHECK(interval == NODE_APP_INTERVAL_MIN);
    cmd(EMESH_CMD_SET_INTERVAL, NULL, 0U);
    CHECK(strcmp(status, "c BAD_ARG") == 0);

    /* Lost RESULT: the cached frame again, executed once. */
    g_drop_results = 1;
    CHECK(gw_msg_send_cmd(&g, WATCH, EMESH_CMD_BUZZ, NULL, 0U, "c", g_now));
    run(100U);
    memcpy(res, last_w, last_w_len);
    res_len = last_w_len;
    memcpy(old, last_g, last_g_len);
    old_len = last_g_len;
    run(30000U);
    CHECK(buzzes == 1 && strcmp(status, "c OK") == 0);
    CHECK(last_w_len == res_len && memcmp(last_w, res, res_len) == 0);

    /* Replay of an older request, and of the last one after a reboot. */
    cmd(EMESH_CMD_PING, NULL, 0U);
    w_tx = 0;
    deliver(true, old, old_len);
    CHECK(w_tx == 0 && buzzes == 1);
    cmd(EMESH_CMD_BUZZ, NULL, 0U);
    CHECK(buzzes == 2);
    memcpy(old, last_g, last_g_len);
    old_len = last_g_len;
    reboot();
    w_tx = 0;
    deliver(true, old, old_len);
    CHECK(w_tx == 0 && buzzes == 2);

    /* Without a valid clock commands are refused. */
    setup(0U);
    g_clock = false;
    cmd(EMESH_CMD_BUZZ, NULL, 0U);
    CHECK(buzzes == 0 && w_tx == 0);
}

static void test_loss(void)
{
    static uint8_t text[EMESH_CHAT_MAX_TEXT];
    unsigned       seed, ok = 0U;

    memset(text, 'y', sizeof(text));
    for (seed = 1U; seed <= 10U; seed++) {
        g_rand = seed;
        setup(30U);
        CHECK(gw_msg_send_text(&g, WATCH, text, sizeof(text), "s", g_now));
        run(900000U);
        if (strcmp(status, "s delivered") == 0 && w.received == 10U) ok++;
    }
    printf("test_node_app: 2048 bytes to watch at 30 %% loss: %u/10 seeds\n",
           ok);
    CHECK(ok >= 8U);
}

int main(void)
{
    for (unsigned i = 0; i < sizeof(KEY); i++) KEY[i] = (uint8_t)i;
    test_chat();
    test_nonce();
    test_commands();
    test_loss();
    printf("test_node_app: ok\n");
    return 0;
}
