/*
 * test_msg.c — Two gw_msg instances over a lossy fake link, and the spool.
 * Everything lives in a temporary directory; keys are obviously fake.
 */

#define _DEFAULT_SOURCE  /* mkdtemp */

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#include "ack_packet.h"
#include "gw_msg.h"
#include "msg_spool.h"

#define ID_A  0x0000000AU
#define ID_B  0x0000000BU

#define CHECK(c) do { if (!(c)) { \
    fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); \
    exit(1); } } while (0)

typedef struct {
    gw_msg_t msg;
    int      tx, acks, inbox_n, status_n;
    uint16_t seq;
    char     inbox[4096];
    char     status[256];
    uint8_t  last[255];
    uint8_t  last_len;
} side_t;

typedef struct { uint8_t to, len, buf[255]; } air_t;

static side_t   g_a, g_b;
static air_t    g_air[64];
static int      g_air_n;
static uint64_t g_now;
static unsigned g_loss;            /* percent */
static int      g_drop_acks, g_drop_results;
/* Fixed seed; test_loss_seeds() covers others. */
static uint32_t g_rand = 3U;

static uint32_t rnd32(void)
{
    g_rand = g_rand * 1103515245U + 12345U;
    return g_rand >> 8;
}

static void on_air(side_t *from, const uint8_t *f, uint8_t len)
{
    if (rnd32() % 100U < g_loss) {
        return;
    }
    CHECK(g_air_n < 64);
    g_air[g_air_n].to  = (from == &g_a) ? 1U : 0U;
    g_air[g_air_n].len = len;
    memcpy(g_air[g_air_n].buf, f, len);
    g_air_n++;
}

static bool op_tx(void *ctx, uint8_t *f, uint8_t len, bool reply)
{
    side_t *s = ctx;

    s->tx++;
    memcpy(s->last, f, len);
    s->last_len = len;
    if (reply && g_drop_results > 0) {
        g_drop_results--;
        return true;
    }
    on_air(s, f, len);
    return true;
}

static void op_send_ack(void *ctx, const emesh_frame_header_t *req,
                        uint8_t reason)
{
    side_t              *s = ctx;
    uint8_t              f[32];
    emesh_frame_header_t h;
    emesh_ack_packet_t   a;
    size_t               len = 0U;

    s->acks++;
    memset(&a, 0, sizeof(a));
    a.acked_seq  = req->seq;
    a.nak_reason = reason;
    a.flags      = reason != 0U ? EMESH_ACK_FLAG_NAK : 0U;
    CHECK(emesh_ack_encode(&a, f + 16, 16U, &len));
    memset(&h, 0, sizeof(h));
    h.type    = EMESH_PACKET_TYPE_ACK;
    h.ttl     = 1U;
    h.src_id  = s->msg.my_id;
    h.dest_id = req->src_id;
    h.seq     = ++s->seq;
    h.length  = (uint8_t)len;
    emesh_frame_encode_header(&h, f);
    if (g_drop_acks > 0) {
        g_drop_acks--;
        return;
    }
    on_air(s, f, (uint8_t)(16U + len));
}

static uint64_t op_utc_ms(void *ctx)
{
    (void)ctx;
    return 1767225600000ULL + g_now;
}

static bool op_utc_valid(void *ctx) { (void)ctx; return true; }

static bool op_random(void *ctx, uint8_t *buf, size_t len)
{
    (void)ctx;
    while (len-- > 0U) {
        buf[len] = (uint8_t)rnd32();
    }
    return true;
}

static uint16_t op_next_seq(void *ctx) { return ++((side_t *)ctx)->seq; }

static bool op_inbox(void *ctx, const char *line)
{
    side_t *s = ctx;

    s->inbox_n++;
    snprintf(s->inbox, sizeof(s->inbox), "%s", line);
    return true;
}

static void op_status(void *ctx, const char *line)
{
    side_t *s = ctx;

    s->status_n++;
    snprintf(s->status, sizeof(s->status), "%s", line);
}

static const gw_msg_ops_t g_ops = {
    op_tx, op_send_ack, op_utc_ms, op_utc_valid, op_random, op_next_seq,
    op_inbox, op_status,
};

static void setup(const uint8_t *ka, const uint8_t *kb, unsigned loss)
{
    memset(&g_a, 0, sizeof(g_a));
    memset(&g_b, 0, sizeof(g_b));
    g_air_n = 0;
    g_loss = loss;
    g_drop_acks = g_drop_results = 0;
    gw_msg_init(&g_a.msg, ID_A, ka, &g_ops, &g_a, g_now);
    gw_msg_init(&g_b.msg, ID_B, kb, &g_ops, &g_b, g_now);
}

static void deliver(side_t *to, const uint8_t *f, uint8_t len)
{
    emesh_frame_header_t h;

    emesh_frame_decode_header(f, &h);
    CHECK(h.length == len - 16);
    if (h.type == EMESH_PACKET_TYPE_ACK) {
        gw_msg_on_ack(&to->msg, &h, f + 16, g_now);
    } else {
        gw_msg_on_data(&to->msg, &h, f + 16, -80.0f, 7.0f, g_now);
    }
}

static void run(uint32_t ms)
{
    uint64_t end = g_now + ms;

    while (g_now < end) {
        g_now += 50U;
        gw_msg_tick(&g_a.msg, g_now);
        gw_msg_tick(&g_b.msg, g_now);
        while (g_air_n > 0) {
            air_t p = g_air[0];

            memmove(g_air, g_air + 1, (size_t)--g_air_n * sizeof(g_air[0]));
            deliver(p.to ? &g_b : &g_a, p.buf, p.len);
        }
    }
}

static bool ends_with(const char *s, const char *tail)
{
    size_t a = strlen(s), b = strlen(tail);

    return a >= b && strcmp(s + a - b, tail) == 0;
}

static void test_link(const uint8_t *key, const uint8_t *other)
{
    static uint8_t text[EMESH_CHAT_MAX_TEXT];
    size_t         i;
    uint8_t        f[255], len;

    for (i = 0U; i + 2U <= sizeof(text); i += 2U) {
        memcpy(text + i, "\xC3\xA7", 2U);
    }

    /* Long UTF-8 message over 30 % loss: arrives once, unchanged. */
    setup(key, key, 30U);
    CHECK(gw_msg_send_text(&g_a.msg, ID_B, text, sizeof(text), "m1", g_now));
    CHECK(g_a.msg.out.frag_count == 10U);  /* 206 bytes each */
    run(600000U);
    CHECK(g_b.inbox_n == 1);
    CHECK(strlen(strstr(g_b.inbox, "\xC3\xA7")) == sizeof(text));
    CHECK(memcmp(strstr(g_b.inbox, "\xC3\xA7"), text, sizeof(text)) == 0);
    CHECK(gw_msg_idle(&g_a.msg));
    CHECK(strcmp(g_a.status, "m1 delivered") == 0);

    /* Lost ACK: retransmitted, re-ACKed, shown once. */
    setup(key, key, 0U);
    g_drop_acks = 1;
    CHECK(gw_msg_send_text(&g_a.msg, ID_B, (const uint8_t *)"a\nb\x1b", 4U,
                           "m2", g_now));
    run(30000U);
    CHECK(g_a.tx == 2 && g_b.acks == 2 && g_b.inbox_n == 1);
    CHECK(ends_with(g_b.inbox, " a b "));
    CHECK(strcmp(g_a.status, "m2 delivered") == 0);

    /* Wrong key. */
    setup(key, other, 0U);
    CHECK(gw_msg_send_text(&g_a.msg, ID_B, (const uint8_t *)"x", 1U, "m3",
                           g_now));
    run(30000U);
    CHECK(g_a.tx == 1 && g_b.inbox_n == 0);
    CHECK(strcmp(g_a.status, "m3 REJECTED (no key or wrong key)") == 0);

    /* Broadcast: twice, shown once, never ACKed. */
    setup(key, key, 0U);
    CHECK(gw_msg_send_text(&g_a.msg, EMESH_DEST_BROADCAST,
                           (const uint8_t *)"all", 3U, "m4", g_now));
    run(30000U);
    CHECK(g_a.tx == 2 && g_b.inbox_n == 1 && g_b.acks == 0);
    CHECK(strcmp(g_a.status, "m4 sent (broadcast, not confirmed)") == 0);

    /* No answer at all: 8 tries for chat, 4 for a command. */
    setup(key, key, 100U);
    CHECK(gw_msg_send_text(&g_a.msg, ID_B, (const uint8_t *)"x", 1U, "m5",
                           g_now));
    run(60000U);
    CHECK(g_a.tx == 8 && strcmp(g_a.status, "m5 FAILED (no ACK)") == 0);
    CHECK(gw_msg_send_cmd(&g_a.msg, ID_B, EMESH_CMD_PING, NULL, 0U, "c9",
                          g_now));
    run(60000U);
    CHECK(g_a.tx == 12 && strcmp(g_a.status, "c9 FAILED (no result)") == 0);

    /* Half a message times out. */
    setup(key, key, 0U);
    CHECK(gw_msg_send_text(&g_a.msg, ID_B, text, 300U, "m6", g_now));
    run(50U);
    g_loss = 100U;
    run(200000U);
    CHECK(g_b.inbox_n == 1 && strstr(g_b.inbox, " [incomplete] ") != NULL);

    /* No key: nothing is sent, nothing is accepted. */
    setup(NULL, key, 0U);
    CHECK(!gw_msg_send_text(&g_a.msg, ID_B, (const uint8_t *)"x", 1U, "m7",
                            g_now));
    CHECK(!gw_msg_send_cmd(&g_a.msg, ID_B, EMESH_CMD_PING, NULL, 0U, "c0",
                           g_now));
    CHECK(gw_msg_send_text(&g_b.msg, ID_A, (const uint8_t *)"x", 1U, "m8",
                           g_now));
    run(30000U);
    CHECK(g_a.tx == 0 && g_a.inbox_n == 0);
    CHECK(strstr(g_b.status, "REJECTED") != NULL);

    /* Commands; a replay gets the cached answer, or nothing. */
    setup(key, key, 0U);
    CHECK(gw_msg_send_cmd(&g_a.msg, ID_B, EMESH_CMD_STATUS, NULL, 0U, "c1",
                          g_now));
    run(1000U);
    CHECK(strncmp(g_a.status, "c1 OK flags=0x00 ", 17U) == 0);
    CHECK(g_b.tx == 1 && g_b.acks == 0);
    len = g_a.last_len;
    memcpy(f, g_a.last, len);
    CHECK(gw_msg_send_cmd(&g_a.msg, ID_B, EMESH_CMD_BUZZ, NULL, 0U, "c2",
                          g_now));
    run(1000U);
    CHECK(strcmp(g_a.status, "c2 UNSUPPORTED") == 0 && g_b.tx == 2);
    deliver(&g_b, f, len);                  /* old command, replayed */
    CHECK(g_b.tx == 2 && strstr(g_b.status, "refused") != NULL);

    /* Lost RESULT: the retry gets the identical cached frame. */
    g_air_n = 0;
    g_drop_results = 1;
    CHECK(gw_msg_send_cmd(&g_a.msg, ID_B, EMESH_CMD_PING, NULL, 0U, "c3",
                          g_now));
    run(50U);
    CHECK(g_b.tx == 3);
    len = g_b.last_len;
    memcpy(f, g_b.last, len);
    run(20000U);
    CHECK(g_b.tx == 4 && g_b.last_len == len && !memcmp(g_b.last, f, len));
    CHECK(strcmp(g_a.status, "c3 OK") == 0);
}

/* A full 2048-byte message over 30 % loss must get through on most seeds. */
static void test_loss_seeds(const uint8_t *key)
{
    static uint8_t text[EMESH_CHAT_MAX_TEXT];
    unsigned       seed, ok = 0U;

    memset(text, 'y', sizeof(text));
    for (seed = 1U; seed <= 10U; seed++) {
        g_rand = seed;
        setup(key, key, 30U);
        CHECK(gw_msg_send_text(&g_a.msg, ID_B, text, sizeof(text), "s",
                               g_now));
        run(900000U);
        if (g_b.inbox_n == 1 && strcmp(g_a.status, "s delivered") == 0) {
            ok++;
        }
    }
    printf("test_msg: 2048 bytes at 30 %% loss: %u/10 seeds\n", ok);
    CHECK(ok >= 8U);
}

/* Fake randomness, so that no real key is ever made. */
static bool counting(uint8_t *buf, size_t len)
{
    size_t i;

    for (i = 0U; i < len; i++) {
        buf[i] = (uint8_t)i;
    }
    return true;
}

static void touch(const msg_spool_t *s, const char *name, size_t len)
{
    char  path[700];
    FILE *f;

    snprintf(path, sizeof(path), "%s/outbox/%s", s->dir, name);
    f = fopen(path, "wb");
    CHECK(f != NULL);
    while (len-- > 0U) {
        fputc('x', f);
    }
    fclose(f);
}

static void test_spool(void)
{
    static const char *const bad[] = {
        ".123", "note.txt", "0000000000000000001~",
        "0000000000000000001-0000000b-x", "0000000000000000001-0000000B-t",
        "0000000000000000001-ffffffff-c", "0000000000000000001-00000000-t",
        "0000000000000000001-0000000b-t.bak", "000000000000000001",
    };
    static msg_spool_item_t item;
    msg_spool_t             s;
    char                    dir[] = "/tmp/emesh-msg-test-XXXXXX";
    char                    name[GW_MSG_NAME_MAX], path[700], cmd[700];
    uint8_t                 key[32], want[32];
    struct stat             st;
    size_t                  i;

    CHECK(mkdtemp(dir) != NULL);
    setenv("EMESH_MSG_DIR", dir, 1);
    unsetenv("EUROMESH_KEY_FILE");
    CHECK(msg_spool_init(&s));

    CHECK(msg_spool_load_key(&s, key) == MSG_KEY_ABSENT);
    CHECK(msg_spool_keygen(&s, counting));
    msg_spool_key_path(&s, path, sizeof(path));
    CHECK(stat(path, &st) == 0 && (st.st_mode & 0777) == 0600);
    CHECK(!msg_spool_keygen(&s, counting) && errno == EEXIST);
    counting(want, sizeof(want));
    CHECK(msg_spool_load_key(&s, key) == MSG_KEY_OK);
    CHECK(memcmp(key, want, 32U) == 0);
    CHECK(chmod(path, 0640) == 0);
    CHECK(msg_spool_load_key(&s, key) == MSG_KEY_UNSAFE);

    for (i = 0U; i < sizeof(bad) / sizeof(bad[0]); i++) {
        touch(&s, bad[i], 1U);
    }
    touch(&s, "0000000000000000002", EMESH_CHAT_MAX_TEXT + 1U);
    snprintf(cmd, sizeof(cmd), "%s/outbox/0000000000000000003", dir);
    CHECK(symlink(path, cmd) == 0);          /* must not send the key file */
    snprintf(cmd, sizeof(cmd), "%s/outbox/0000000000000000004", dir);
    CHECK(mkdir(cmd, 0700) == 0);
    CHECK(!msg_spool_take(&s, &item));

    CHECK(msg_spool_put(&s, ID_B, 't', (const uint8_t *)"yo", 2U, name));
    CHECK(msg_spool_take(&s, &item));
    CHECK(item.dest == ID_B && item.kind == 't' && item.len == 2U);
    CHECK(strcmp(item.name, name) == 0);
    CHECK(msg_spool_put(&s, EMESH_DEST_BROADCAST, 't',
                        (const uint8_t *)"yo", 2U, name));
    CHECK(strlen(name) == 19U && msg_spool_take(&s, &item));
    CHECK(item.dest == EMESH_DEST_BROADCAST);
    CHECK(!msg_spool_take(&s, &item));

    snprintf(cmd, sizeof(cmd), "rm -rf -- '%s'", dir);
    CHECK(system(cmd) == 0);
}

int main(void)
{
    uint8_t key[32], other[32];

    counting(key, sizeof(key));
    memcpy(other, key, sizeof(other));
    other[0] ^= 1U;
    test_link(key, other);
    test_loss_seeds(key);
    test_spool();
    printf("test_msg: ok\n");
    return 0;
}
