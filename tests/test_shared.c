/* Tests for the shared protocol library (not the cipher: test_crypto.c). */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ack_packet.h"
#include "dedup.h"
#include "emesh_airtime.h"
#include "emesh_app.h"
#include "emesh_frame.h"
#include "emesh_secure.h"
#include "emesh_telemetry.h"
#include "neighbour_adv.h"

static int failures;

#define CHECK(c) do { if (!(c)) { failures++; \
    fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

/* Exact-size heap copy so the sanitizer catches any over-read. */
static uint8_t *dup_n(const uint8_t *p, size_t n)
{
    uint8_t *d = malloc(n ? n : 1U);

    if (d == NULL) exit(2);
    if (n) memcpy(d, p, n);
    return n ? d : d + 1;   /* length 0: point past the allocation */
}

static void free_n(uint8_t *d, size_t n) { free(n ? d : d - 1); }

static void test_ack(void)
{
    emesh_ack_packet_t a = {0}, b;
    uint8_t buf[32];
    size_t len = 0, got = 0, n;

    a.flags = EMESH_ACK_FLAG_RX_TICK_PRESENT | EMESH_ACK_FLAG_UTC_PRESENT |
              EMESH_ACK_FLAG_PPS_TICK_PRESENT | EMESH_ACK_FLAG_NAK;
    a.acked_seq = 0x1234; a.rx_tick_ms = 7; a.utc_epoch_s = 8;
    a.utc_epoch_ms = 9; a.pps_tick_ms = 10; a.nak_reason = EMESH_NAK_STALE;
    CHECK(emesh_ack_payload_size(&a) == 19);
    CHECK(emesh_ack_encode(&a, buf, sizeof(buf), &len) && len == 19);
    CHECK(!emesh_ack_encode(&a, buf, 18, NULL));
    CHECK(buf[18] == EMESH_NAK_STALE);
    CHECK(emesh_ack_decode(&b, buf, len, &got) && got == len);
    CHECK(b.nak_reason == EMESH_NAK_STALE && b.pps_tick_ms == 10);
    for (n = 0; n < len; n++) {
        uint8_t *d = dup_n(buf, n);
        bool ok = emesh_ack_decode(&b, d, n, NULL);
        /* only the reason byte may be missing */
        CHECK(ok == (n == len - 1));
        if (ok) CHECK(b.nak_reason == 0);
        free_n(d, n);
    }
    a.flags = 0;
    CHECK(emesh_ack_encode(&a, buf, sizeof(buf), &len) && len == 4);
    CHECK(emesh_ack_decode(&b, buf, len, NULL) && b.nak_reason == 0);
}

static void test_nb_adv(void)
{
    nb_adv_payload_t a, b;
    uint8_t buf[NB_ADV_MAX_PAYLOAD], len, i;
    size_t n;

    memset(&a, 0, sizeof(a));
    a.entry_count = NB_ADV_MAX_ENTRIES;
    for (i = 0; i < a.entry_count; i++) {
        a.entries[i].node_id = 100U + i;
        a.entries[i].rssi_dbm = -90;
    }
    len = nb_adv_encode(&a, buf, sizeof(buf));
    CHECK(len == 66);
    CHECK(nb_adv_decode(buf, len, &b) && b.entries[7].node_id == 107 &&
          b.entries[7].rssi_dbm == -90);
    for (n = 0; n < len; n++) {
        uint8_t *d = dup_n(buf, n);
        CHECK(!nb_adv_decode(d, (uint8_t)n, &b));
        free_n(d, n);
    }
}

static void test_telemetry(void)
{
    emesh_telemetry_t t = {EMESH_TELEM_FLAG_BATT, 3900, -250}, u;
    uint8_t buf[EMESH_TELEM_PAYLOAD_SIZE];
    size_t n;

    emesh_telemetry_encode(&t, buf);
    CHECK(emesh_telemetry_decode(buf, sizeof(buf), &u) && u.temp_cdeg == -250);
    for (n = 0; n < sizeof(buf); n++) {
        uint8_t *d = dup_n(buf, n);
        CHECK(!emesh_telemetry_decode(d, (uint8_t)n, &u));
        free_n(d, n);
    }
}

static void test_airtime(void)
{
    emesh_bucket_t b;
    uint32_t t = 0xFFFFFF00UL;   /* wraps during the test */

    CHECK(emesh_airtime_us(40) >= 82100 && emesh_airtime_us(40) <= 82300);
    CHECK(emesh_airtime_us(255) >= 399500 && emesh_airtime_us(255) <= 399700);

    emesh_bucket_init(&b, t);
    CHECK(emesh_bucket_try(&b, EMESH_BUCKET_CAPACITY_US, t));
    CHECK(!emesh_bucket_try(&b, 1, t));
    CHECK(emesh_bucket_wait_ms(&b, 90000, t) == 1000);
    CHECK(!emesh_bucket_try(&b, 90000, t + 999));
    CHECK(emesh_bucket_try(&b, 90000, t + 1000));
    emesh_bucket_charge(&b, 5000000, t + 1000);
    CHECK(b.level_us == 0);
    CHECK(emesh_bucket_wait_ms(&b, EMESH_BUCKET_CAPACITY_US + 1, t + 1000)
          == UINT32_MAX);
    CHECK(emesh_bucket_try(&b, EMESH_BUCKET_CAPACITY_US, t + 4000000UL));
    emesh_bucket_init(&b, 0);
    emesh_bucket_charge(&b, 1000, 0);
    CHECK(emesh_bucket_try(&b, EMESH_BUCKET_CAPACITY_US, 0xF0000000UL));

    CHECK(!emesh_phase_ok(60000ULL * 5 + 1099, 1000));
    CHECK(emesh_phase_ok(60000ULL * 5 + 1100, 1000));
    CHECK(emesh_phase_ok(59500, 400000));
    CHECK(!emesh_phase_ok(59501, 400000));
}

static void test_dedup(void)
{
    static dedup_table_t t;
    uint32_t now = 0xFFFFF000UL;  /* wraps during the test */

    dedup_init(&t);
    CHECK(!dedup_is_duplicate(&t, 5, 4, 1, now));
    CHECK(dedup_is_duplicate(&t, 5, 4, 1, now + 100));
    CHECK(!dedup_is_duplicate(&t, 5, 2, 1, now + 100));  /* other type   */
    CHECK(!dedup_is_duplicate(&t, 6, 4, 1, now + 100));  /* other source */
    CHECK(dedup_is_duplicate(&t, 5, 4, 1, now + DEDUP_HOLD_MS - 1));
    CHECK(!dedup_is_duplicate(&t, 5, 4, 1, now + 5000));
    CHECK(dedup_is_duplicate(&t, 5, 4, 1, now + 5001));  /* refreshed    */
}

static void test_app(void)
{
    static const uint8_t cao[] = "a\xc3\xa7\xc3\xa3o";   /* "ação" */
    uint8_t text[EMESH_CHAT_MAX_FRAG_TEXT + 1], buf[256];
    emesh_chat_t c = {0}, d;
    emesh_cmd_t m = {0}, k;
    char out[64];
    size_t n;
    uint8_t len;

    memset(text, 'x', sizeof(text));
    c.utc_s = 0x01020304; c.msg_id = 0xBEEF; c.frag_idx = 9; c.frag_count = 10;
    c.text = text; c.text_len = EMESH_CHAT_MAX_FRAG_TEXT;
    len = emesh_chat_encode(&c, buf, sizeof(buf));
    CHECK(len == 214);
    CHECK(emesh_chat_decode(buf, len, &d) && d.utc_s == c.utc_s &&
          d.msg_id == 0xBEEF && d.frag_idx == 9 && d.frag_count == 10 &&
          d.text_len == 207);
    CHECK(!emesh_chat_decode(buf, 215, &d));
    for (n = 0; n <= EMESH_CHAT_HEADER_SIZE; n++) {
        uint8_t *p = dup_n(buf, n);
        CHECK(!emesh_chat_decode(p, n, &d));
        free_n(p, n);
    }
    /* longer truncations are shorter text; they must stay in bounds */
    for (; n < len; n++) {
        uint8_t *p = dup_n(buf, n);
        CHECK(emesh_chat_decode(p, n, &d) &&
              d.text_len == n - EMESH_CHAT_HEADER_SIZE);
        free_n(p, n);
    }
    buf[6] = 0x21;  /* index 2 of 2 */
    CHECK(!emesh_chat_decode(buf, len, &d));
    c.text_len = 208;
    CHECK(emesh_chat_encode(&c, buf, sizeof(buf)) == 0);

    m.utc_s = 1; m.cmd_id = 2; m.code = EMESH_CMD_SET_INTERVAL;
    m.data = text; m.data_len = 2;
    len = emesh_cmd_encode(&m, buf, sizeof(buf));
    CHECK(len == 10 && emesh_cmd_decode(buf, len, &k) && k.data_len == 2 &&
          k.code == EMESH_CMD_SET_INTERVAL && k.cmd_id == 2);
    CHECK(!emesh_cmd_decode(buf, len + 1U, &k));
    for (n = 0; n < len; n++) {
        uint8_t *p = dup_n(buf, n);
        CHECK(!emesh_cmd_decode(p, n, &k));
        free_n(p, n);
    }
    m.data_len = 207;
    CHECK(emesh_cmd_encode(&m, buf, sizeof(buf)) == 0);

    /* "a ç ã o": boundaries at 0 1 3 5 6 */
    CHECK(emesh_utf8_split(cao, 6, 2) == 1);
    CHECK(emesh_utf8_split(cao, 6, 3) == 3);
    CHECK(emesh_utf8_split(cao, 6, 4) == 3);
    CHECK(emesh_utf8_split(cao, 6, 5) == 5);
    CHECK(emesh_utf8_split(cao, 6, 9) == 6);

    CHECK(emesh_utf8_to_ascii(cao, 6, out, sizeof(out)) == 4);
    CHECK(strcmp(out, "acao") == 0);
    CHECK(emesh_utf8_to_ascii((const uint8_t *)"\xc3\x81\n\x1b\xe2\x82\xac\xc3",
                              8, out, sizeof(out)) == 5);
    CHECK(strcmp(out, "A  ??") == 0);
    CHECK(emesh_utf8_to_ascii(cao, 6, out, 3) == 2 && strcmp(out, "ac") == 0);

    {
        emesh_replay_t r;
        uint8_t nonce[8] = {0};
        unsigned i;

        emesh_replay_init(&r);
        CHECK(!emesh_replay_seen(&r, 1, nonce));
        emesh_replay_add(&r, 1, nonce);
        CHECK(emesh_replay_seen(&r, 1, nonce));
        CHECK(!emesh_replay_seen(&r, 2, nonce));
        for (i = 1; i <= EMESH_REPLAY_SIZE; i++) {
            nonce[0] = (uint8_t)i;
            emesh_replay_add(&r, 1, nonce);
        }
        CHECK(emesh_replay_seen(&r, 1, nonce));
        nonce[0] = 0;
        CHECK(!emesh_replay_seen(&r, 1, nonce));   /* pushed out */
    }
}

static void test_secure(void)
{
    uint8_t key[32], nonce[8], pt[215], out[256], back[214], n8;
    uint8_t frame[255], fp[4];
    emesh_frame_header_t h = {0}, r;
    static const uint8_t sizes[] = {0, 1, 214};
    char hex[80];
    unsigned i, s, bit;
    size_t n;

    for (i = 0; i < 32; i++) key[i] = (uint8_t)i;
    for (i = 0; i < 8; i++) nonce[i] = (uint8_t)i;
    for (i = 0; i < sizeof(pt); i++) pt[i] = (uint8_t)i;
    h.type = EMESH_PACKET_TYPE_DATA; h.flags = EMESH_FRAME_FLAG_ACK_REQUEST;
    h.ttl = 7; h.src_id = 0x11223344; h.dest_id = 0x55667788; h.seq = 99;
    h.op = EMESH_OP_CHAT_TEXT;

    h.length = 3;
    CHECK(emesh_secure_seal(key, nonce, &h, pt, 215, out) == 0 && h.length == 3);

    for (s = 0; s < 3; s++) {
        uint8_t len = emesh_secure_seal(key, nonce, &h, pt, sizes[s], out);
        unsigned total = EMESH_FRAME_HEADER_SIZE + len;

        CHECK(len == sizes[s] + 25 && h.length == len && total <= 255);
        emesh_frame_encode_header(&h, frame);
        memcpy(frame + 16, out, len);
        CHECK(emesh_secure_open(key, &h, out, back, &n8) && n8 == sizes[s] &&
              memcmp(back, pt, n8) == 0);

        /* every single-bit change is rejected, except in ttl (byte 2) */
        for (bit = 0; bit < total * 8U; bit++) {
            uint8_t copy[256] = {0};
            bool ok;

            memcpy(copy, frame, total);
            copy[bit / 8U] ^= (uint8_t)(1U << (bit % 8U));
            emesh_frame_decode_header(copy, &r);
            memset(back, 0xA5, sizeof(back));
            ok = emesh_secure_open(key, &r, copy + 16, back, &n8);
            CHECK(ok == (bit / 8U == 2U));
            if (!ok) {
                for (i = 0; i < sizeof(back); i++) if (back[i] != 0xA5) break;
                CHECK(i == sizeof(back));   /* nothing written */
            }
        }
        for (n = 1; n < len; n++) {          /* truncated payloads */
            uint8_t *p = dup_n(out, n);
            r = h; r.length = (uint8_t)n;
            CHECK(!emesh_secure_open(key, &r, p, back, &n8));
            free_n(p, n);
        }
        r = h; r.length = 0;
        CHECK(!emesh_secure_open(key, &r, out, back, &n8));
    }

    for (i = 0; i < 32; i++) snprintf(hex + 2 * i, 3, "%02x", i);
    memset(back, 0, sizeof(back));
    CHECK(emesh_key_parse_hex(hex, back) && memcmp(back, key, 32) == 0);
    strcat(hex, "\r\n");
    CHECK(emesh_key_parse_hex(hex, back));
    hex[64] = '0';
    CHECK(!emesh_key_parse_hex(hex, back));
    hex[63] = '\0';
    CHECK(!emesh_key_parse_hex(hex, back));
    hex[10] = 'g';
    CHECK(!emesh_key_parse_hex(hex, back));
    emesh_key_fingerprint(key, fp);
    CHECK((fp[0] | fp[1] | fp[2] | fp[3]) != 0);
}

int main(void)
{
    CHECK(EMESH_FRAME_HEADER_SIZE + EMESH_FRAME_MAX_PAYLOAD == 255U);
    test_ack();
    test_nb_adv();
    test_telemetry();
    test_airtime();
    test_dedup();
    test_app();
    test_secure();
    printf("test_shared: %s\n", failures ? "FAILED" : "ok");
    return failures != 0;
}
