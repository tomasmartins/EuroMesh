/*
 * emesh_msg.c - encrypted text messages and commands over EuroMesh.
 *
 *   emesh-msg keygen                        create the group key
 *   emesh-msg send [--to HEX8] "text"       queue a message
 *   emesh-msg cmd HEX8 ping|status|buzz|interval N
 *   emesh-msg daemon                        bench use: own the radio itself
 *
 * The running euromesh-gateway sends what is queued and logs what arrives.
 * The daemon does the same without a gateway, on the same files; see
 * msg_spool.h.  Received text is untrusted input.
 */

#include <errno.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "ack_packet.h"
#include "emesh_airtime.h"
#include "emesh_frame.h"
#include "emesh_node_caps.h"
#include "emesh_packet_types.h"
#include "lgw_hal.h"
#include "msg_spool.h"

static volatile sig_atomic_t g_run = 1;
static msg_spool_t           g_spool;
static gw_msg_t              g_msg;
static emesh_bucket_t        g_airtime;
static uint32_t              g_id;
static uint16_t              g_seq;

static void on_signal(int sig) { (void)sig; g_run = 0; }

static uint64_t clock_ms(clockid_t id)
{
    struct timespec t;
    (void)clock_gettime(id, &t);
    return (uint64_t)t.tv_sec * 1000U + (uint64_t)t.tv_nsec / 1000000U;
}

/* ── gw_msg operations ───────────────────────────────────────────────────── */

static uint64_t op_utc_ms(void *ctx)
{
    (void)ctx;
    return clock_ms(CLOCK_REALTIME);
}

/* The bench tool trusts the OS clock; the gateway checks adjtimex(). */
static bool op_utc_valid(void *ctx) { (void)ctx; return true; }

static bool op_tx(void *ctx, uint8_t *frame, uint8_t len, bool reply)
{
    uint32_t us  = emesh_airtime_us(len);
    uint32_t now = (uint32_t)clock_ms(CLOCK_MONOTONIC);

    (void)ctx;
    if (!reply && !emesh_phase_ok(clock_ms(CLOCK_REALTIME), us)) return false;
    if (!emesh_bucket_try(&g_airtime, us, now)) return false;
    if (reply) (void)usleep(40000);
    return lgw_hal_transmit(frame, len);
}

static uint16_t op_next_seq(void *ctx) { (void)ctx; return ++g_seq; }

static void op_send_ack(void *ctx, const emesh_frame_header_t *req,
                        uint8_t nak_reason)
{
    uint8_t              frame[EMESH_FRAME_HEADER_SIZE + 8U];
    emesh_frame_header_t h;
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
    memset(&h, 0, sizeof(h));
    h.type    = EMESH_PACKET_TYPE_ACK;
    h.flags   = (nak_reason != 0U) ? EMESH_FRAME_FLAG_NAK : 0U;
    h.ttl     = (uint8_t)(req->ttl < 7U ? 8U - req->ttl : 1U);
    h.src_id  = g_id;
    h.dest_id = req->src_id;
    h.seq     = op_next_seq(ctx);
    h.op      = EMESH_OP(EMESH_OP_CLASS_MESH, 0x00U);
    h.length  = (uint8_t)len;
    emesh_frame_encode_header(&h, frame);
    (void)op_tx(ctx, frame, (uint8_t)(EMESH_FRAME_HEADER_SIZE + len), true);
}

static bool op_random(void *ctx, uint8_t *buf, size_t len)
{
    (void)ctx;
    return msg_spool_random(buf, len);
}

static bool op_inbox(void *ctx, const char *line)
{
    (void)ctx;
    return msg_spool_log(&g_spool, "inbox.log", line);
}

static void op_status(void *ctx, const char *line)
{
    (void)ctx;
    (void)msg_spool_log(&g_spool, "status.log", line);
}

static const gw_msg_ops_t g_ops = {
    op_tx, op_send_ack, op_utc_ms, op_utc_valid, op_random, op_next_seq,
    op_inbox, op_status,
};

/* ── Daemon ──────────────────────────────────────────────────────────────── */

static void handle_frame(const uint8_t *buf, uint8_t len,
                         const lgw_rx_meta_t *meta, uint64_t now)
{
    emesh_frame_header_t h;
    const uint8_t       *payload = buf + EMESH_FRAME_HEADER_SIZE;

    if (len < EMESH_FRAME_HEADER_SIZE) return;
    emesh_frame_decode_header(buf, &h);
    if (h.src_id == g_id || h.length != len - EMESH_FRAME_HEADER_SIZE ||
        !emesh_frame_is_for_me(&h, g_id)) return;

    if (h.type == EMESH_PACKET_TYPE_DATA) {
        unsigned cls = (unsigned)(h.op >> 8);

        if (cls == EMESH_OP_CLASS_CHAT || cls == EMESH_OP_CLASS_COMMAND) {
            gw_msg_on_data(&g_msg, &h, payload, meta->rssi_dbm, meta->snr_db,
                           now);
        }
    } else if (h.type == EMESH_PACKET_TYPE_ACK) {
        gw_msg_on_ack(&g_msg, &h, payload, now);
    }
}

static int run_daemon(void)
{
    uint8_t          key[32], buf[256], len, seed[2];
    lgw_rx_meta_t    meta;
    msg_key_result_t res;
    uint64_t         next_poll = 0U;

    if (msg_spool_lock(&g_spool) < 0) {
        fprintf(stderr, "cannot lock the radio: euromesh-gateway or another "
                        "emesh-msg daemon is running; stop it first\n");
        return 1;
    }
    res = msg_spool_load_key(&g_spool, key);
    if (res != MSG_KEY_OK) {
        fprintf(stderr, "no usable key (%s): nothing will be sent or "
                        "accepted\n",
                res == MSG_KEY_ABSENT ? "missing" :
                res == MSG_KEY_UNSAFE ? "file is readable by others"
                                      : "bad file");
    }
    if (!msg_spool_random(seed, sizeof(seed))) return 1;
    g_seq = (uint16_t)(seed[0] | (seed[1] << 8));
    g_id  = emesh_get_node_id();
    (void)signal(SIGINT, on_signal);
    (void)signal(SIGTERM, on_signal);
    if (!lgw_hal_init()) return 1;
    emesh_bucket_init(&g_airtime, (uint32_t)clock_ms(CLOCK_MONOTONIC));
    gw_msg_init(&g_msg, g_id, res == MSG_KEY_OK ? key : NULL, &g_ops, NULL,
                clock_ms(CLOCK_MONOTONIC));
    printf("[emesh-msg] node %08x, state in %s\n", (unsigned)g_id,
           g_spool.dir);

    while (g_run) {
        uint64_t now = clock_ms(CLOCK_MONOTONIC);

        if (lgw_hal_receive(buf, sizeof(buf), &len, &meta)) {
            handle_frame(buf, len, &meta, now);
        } else {
            (void)usleep(5000);
        }
        if (now >= next_poll) {
            msg_spool_feed(&g_spool, &g_msg, now);
            next_poll = now + 500U;
        }
        gw_msg_tick(&g_msg, now);
    }
    lgw_hal_stop();
    return 0;
}

/* ── Command line ────────────────────────────────────────────────────────── */

static int usage(const char *prog)
{
    fprintf(stderr,
        "usage: %s keygen\n"
        "       %s send [--to HEX8] \"text\"\n"
        "       %s cmd HEX8 ping|status|buzz|interval N\n"
        "       %s daemon\n"
        "\n"
        "Messages are sent by the running euromesh-gateway.  daemon is for\n"
        "bench use without it: stop the gateway first.\n"
        "Key setup: run keygen on one gateway, copy the key file (mode 0600)\n"
        "to the other by a safe route, type \"KEY <64 hex>\" into the watch\n"
        "over USB serial, then restart the gateways.\n",
        prog, prog, prog, prog);
    return 2;
}

/* A node ID: 1-8 hex digits, not 0 and not broadcast. */
static bool parse_id(const char *s, uint32_t *out)
{
    size_t n = strlen(s);

    if (n < 1U || n > 8U || strspn(s, "0123456789abcdefABCDEF") != n) {
        return false;
    }
    *out = (uint32_t)strtoul(s, NULL, 16);
    return *out != 0U && *out != EMESH_DEST_BROADCAST;
}

static int queue(uint32_t dest, char kind, const uint8_t *data, size_t len)
{
    char name[GW_MSG_NAME_MAX];

    if (!msg_spool_put(&g_spool, dest, kind, data, len, name)) {
        perror("cannot queue");
        return 1;
    }
    printf("queued %s\n", name);
    return 0;
}

static int cmd_keygen(void)
{
    char    path[600];
    uint8_t key[32], id[4];

    msg_spool_key_path(&g_spool, path, sizeof(path));
    if (!msg_spool_keygen(&g_spool, msg_spool_random)) {
        fprintf(stderr, "%s: %s\n", path,
                errno == EEXIST ? "already exists, not overwritten"
                                : strerror(errno));
        return 1;
    }
    if (msg_spool_load_key(&g_spool, key) != MSG_KEY_OK) return 1;
    emesh_key_fingerprint(key, id);
    memset(key, 0, sizeof(key));
    printf("key written to %s (id %02x%02x%02x%02x)\n", path,
           id[0], id[1], id[2], id[3]);
    return 0;
}

static int cmd_command(int argc, char **argv)
{
    uint32_t dest;
    uint8_t  data[3];
    size_t   len = 1U;

    if (argc < 4 || !parse_id(argv[2], &dest)) return usage(argv[0]);
    if (argc == 4 && strcmp(argv[3], "ping") == 0) {
        data[0] = EMESH_CMD_PING;
    } else if (argc == 4 && strcmp(argv[3], "status") == 0) {
        data[0] = EMESH_CMD_STATUS;
    } else if (argc == 4 && strcmp(argv[3], "buzz") == 0) {
        data[0] = EMESH_CMD_BUZZ;
    } else if (argc == 5 && strcmp(argv[3], "interval") == 0) {
        char         *end;
        unsigned long sec = strtoul(argv[4], &end, 10);

        if (end == argv[4] || *end != '\0' || sec < 1UL || sec > 65535UL) {
            return usage(argv[0]);
        }
        data[0] = EMESH_CMD_SET_INTERVAL;
        data[1] = (uint8_t)sec;
        data[2] = (uint8_t)(sec >> 8);
        len = 3U;
    } else {
        return usage(argv[0]);
    }
    return queue(dest, 'c', data, len);
}

int main(int argc, char *argv[])
{
    const char *what = argc > 1 ? argv[1] : "";

    if (strcmp(what, "keygen") != 0 && strcmp(what, "send") != 0 &&
        strcmp(what, "cmd") != 0 && strcmp(what, "daemon") != 0) {
        return usage(argv[0]);
    }
    if (!msg_spool_init(&g_spool)) {
        fprintf(stderr, "cannot create the message directory\n");
        return 1;
    }
    if (strcmp(what, "keygen") == 0 && argc == 2) return cmd_keygen();
    if (strcmp(what, "cmd") == 0) return cmd_command(argc, argv);
    if (strcmp(what, "daemon") == 0 && argc == 2) {
        setbuf(stdout, NULL);
        return run_daemon();
    }
    if (strcmp(what, "send") == 0) {
        uint32_t    dest = EMESH_DEST_BROADCAST;
        const char *text;
        size_t      len;

        if (argc == 3) {
            text = argv[2];
        } else if (argc == 5 && strcmp(argv[2], "--to") == 0 &&
                   parse_id(argv[3], &dest)) {
            text = argv[4];
        } else {
            return usage(argv[0]);
        }
        len = strlen(text);
        if (len == 0U || len > EMESH_CHAT_MAX_TEXT) {
            fprintf(stderr, "message must be 1-%u bytes\n",
                    EMESH_CHAT_MAX_TEXT);
            return 1;
        }
        return queue(dest, 't', (const uint8_t *)text, len);
    }
    return usage(argv[0]);
}
