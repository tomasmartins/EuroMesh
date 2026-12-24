#include "emesh_app.h"

#include <string.h>

static void put_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

static void put_u32(uint8_t *p, uint32_t v)
{
    put_u16(p, (uint16_t)v);
    put_u16(p + 2, (uint16_t)(v >> 16));
}

static uint16_t get_u16(const uint8_t *p)
{
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t get_u32(const uint8_t *p)
{
    return (uint32_t)get_u16(p) | ((uint32_t)get_u16(p + 2) << 16);
}

uint8_t emesh_chat_encode(const emesh_chat_t *c, uint8_t *buf, size_t cap)
{
    if (c == NULL || buf == NULL || c->text == NULL ||
        c->frag_count < 1U || c->frag_count > EMESH_CHAT_MAX_FRAGS ||
        c->frag_idx >= c->frag_count ||
        c->text_len < 1U || c->text_len > EMESH_CHAT_MAX_FRAG_TEXT ||
        cap < EMESH_CHAT_HEADER_SIZE + c->text_len) {
        return 0U;
    }
    put_u32(buf, c->utc_s);
    put_u16(buf + 4, c->msg_id);
    buf[6] = (uint8_t)((c->frag_idx << 4) | (c->frag_count - 1U));
    memcpy(buf + EMESH_CHAT_HEADER_SIZE, c->text, c->text_len);
    return (uint8_t)(EMESH_CHAT_HEADER_SIZE + c->text_len);
}

bool emesh_chat_decode(const uint8_t *buf, size_t len, emesh_chat_t *out)
{
    if (buf == NULL || out == NULL ||
        len <= EMESH_CHAT_HEADER_SIZE ||
        len > EMESH_CHAT_HEADER_SIZE + EMESH_CHAT_MAX_FRAG_TEXT ||
        (buf[6] >> 4) > (buf[6] & 0x0FU)) {
        return false;
    }
    out->utc_s      = get_u32(buf);
    out->msg_id     = get_u16(buf + 4);
    out->frag_idx   = (uint8_t)(buf[6] >> 4);
    out->frag_count = (uint8_t)((buf[6] & 0x0FU) + 1U);
    out->text       = buf + EMESH_CHAT_HEADER_SIZE;
    out->text_len   = (uint8_t)(len - EMESH_CHAT_HEADER_SIZE);
    return true;
}

uint8_t emesh_cmd_encode(const emesh_cmd_t *c, uint8_t *buf, size_t cap)
{
    if (c == NULL || buf == NULL || (c->data == NULL && c->data_len != 0U) ||
        c->data_len > EMESH_CMD_MAX_DATA ||
        cap < EMESH_CMD_HEADER_SIZE + c->data_len) {
        return 0U;
    }
    put_u32(buf, c->utc_s);
    put_u16(buf + 4, c->cmd_id);
    buf[6] = c->code;
    buf[7] = c->data_len;
    if (c->data_len != 0U) {
        memcpy(buf + EMESH_CMD_HEADER_SIZE, c->data, c->data_len);
    }
    return (uint8_t)(EMESH_CMD_HEADER_SIZE + c->data_len);
}

bool emesh_cmd_decode(const uint8_t *buf, size_t len, emesh_cmd_t *out)
{
    if (buf == NULL || out == NULL || len < EMESH_CMD_HEADER_SIZE ||
        buf[7] > EMESH_CMD_MAX_DATA ||
        len != EMESH_CMD_HEADER_SIZE + (size_t)buf[7]) {
        return false;
    }
    out->utc_s    = get_u32(buf);
    out->cmd_id   = get_u16(buf + 4);
    out->code     = buf[6];
    out->data_len = buf[7];
    out->data     = buf + EMESH_CMD_HEADER_SIZE;
    return true;
}

size_t emesh_utf8_split(const uint8_t *s, size_t len, size_t n)
{
    size_t cut = n;

    if (len <= n) {
        return len;
    }
    /* s[cut] is the first byte left out: it must not be a continuation. */
    while (cut > 0U && (s[cut] & 0xC0U) == 0x80U) {
        cut--;
    }
    return cut > 0U ? cut : n;
}

/* Decode one character; invalid bytes consume one and yield U+FFFD. */
static size_t utf8_next(const uint8_t *s, size_t len, uint32_t *cp)
{
    uint32_t v, min;
    size_t   n, i;

    if (s[0] < 0x80U) { *cp = s[0]; return 1U; }
    if      ((s[0] & 0xE0U) == 0xC0U) { n = 2U; v = s[0] & 0x1FU; min = 0x80U; }
    else if ((s[0] & 0xF0U) == 0xE0U) { n = 3U; v = s[0] & 0x0FU; min = 0x800U; }
    else if ((s[0] & 0xF8U) == 0xF0U) { n = 4U; v = s[0] & 0x07U; min = 0x10000UL; }
    else { *cp = 0xFFFDU; return 1U; }

    if (n > len) { *cp = 0xFFFDU; return 1U; }
    for (i = 1U; i < n; i++) {
        if ((s[i] & 0xC0U) != 0x80U) { *cp = 0xFFFDU; return 1U; }
        v = (v << 6) | (s[i] & 0x3FU);
    }
    if (v < min) { *cp = 0xFFFDU; return 1U; }
    *cp = v;
    return n;
}

size_t emesh_utf8_to_ascii(const uint8_t *in, size_t len, char *out, size_t cap)
{
    /* U+00C0 .. U+00FF */
    static const char latin1[] =
        "AAAAAA?CEEEEIIII" "DNOOOOO?OUUUUY??"
        "aaaaaa?ceeeeiiii" "dnooooo?ouuuuy?y";
    size_t i = 0U, n = 0U;

    if (out == NULL || cap == 0U) {
        return 0U;
    }
    while (i < len && n + 1U < cap) {
        uint32_t cp;

        i += utf8_next(in + i, len - i, &cp);
        if (cp < 0x20U || (cp >= 0x7FU && cp <= 0x9FU)) out[n++] = ' ';
        else if (cp < 0x7FU)                  out[n++] = (char)cp;
        else if (cp >= 0xC0U && cp <= 0xFFU)  out[n++] = latin1[cp - 0xC0U];
        else                                  out[n++] = '?';
    }
    out[n] = '\0';
    return n;
}

void emesh_replay_init(emesh_replay_t *r)
{
    memset(r, 0, sizeof(*r));
}

bool emesh_replay_seen(const emesh_replay_t *r, uint32_t src,
                       const uint8_t nonce8[8])
{
    unsigned i;

    for (i = 0U; i < r->count; i++) {
        if (r->src[i] == src && memcmp(r->nonce[i], nonce8, 8U) == 0) {
            return true;
        }
    }
    return false;
}

void emesh_replay_add(emesh_replay_t *r, uint32_t src, const uint8_t nonce8[8])
{
    r->src[r->head] = src;
    memcpy(r->nonce[r->head], nonce8, 8U);
    r->head = (uint8_t)((r->head + 1U) % EMESH_REPLAY_SIZE);
    if (r->count < EMESH_REPLAY_SIZE) {
        r->count++;
    }
}
