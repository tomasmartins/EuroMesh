#include "emesh_crypto.h"

#include <string.h>

static uint32_t load32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void store32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16);
    p[3] = (uint8_t)(v >> 24);
}

/* ── ChaCha20 ───────────────────────────────────────────────────────────── */

static uint32_t rotl32(uint32_t v, unsigned n)
{
    return (v << n) | (v >> (32U - n));
}

#define QR(a, b, c, d)                          \
    do {                                        \
        a += b; d ^= a; d = rotl32(d, 16U);     \
        c += d; b ^= c; b = rotl32(b, 12U);     \
        a += b; d ^= a; d = rotl32(d, 8U);      \
        c += d; b ^= c; b = rotl32(b, 7U);      \
    } while (0)

void emesh_chacha20_block(const uint8_t key[32], uint32_t counter,
                          const uint8_t nonce[12], uint8_t out[64])
{
    uint32_t s[16], x[16];
    unsigned i;

    s[0] = 0x61707865UL; s[1] = 0x3320646eUL;
    s[2] = 0x79622d32UL; s[3] = 0x6b206574UL;
    for (i = 0U; i < 8U; i++) s[4U + i] = load32(key + 4U * i);
    s[12] = counter;
    for (i = 0U; i < 3U; i++) s[13U + i] = load32(nonce + 4U * i);

    memcpy(x, s, sizeof(x));
    for (i = 0U; i < 10U; i++) {
        QR(x[0], x[4], x[8],  x[12]);
        QR(x[1], x[5], x[9],  x[13]);
        QR(x[2], x[6], x[10], x[14]);
        QR(x[3], x[7], x[11], x[15]);
        QR(x[0], x[5], x[10], x[15]);
        QR(x[1], x[6], x[11], x[12]);
        QR(x[2], x[7], x[8],  x[13]);
        QR(x[3], x[4], x[9],  x[14]);
    }
    for (i = 0U; i < 16U; i++) store32(out + 4U * i, x[i] + s[i]);
}

void emesh_chacha20_xor(const uint8_t key[32], uint32_t counter,
                        const uint8_t nonce[12],
                        const uint8_t *in, uint8_t *out, size_t len)
{
    uint8_t block[64];
    size_t  off = 0U;

    while (off < len) {
        size_t n = len - off > sizeof(block) ? sizeof(block) : len - off;
        size_t i;

        emesh_chacha20_block(key, counter++, nonce, block);
        for (i = 0U; i < n; i++) out[off + i] = (uint8_t)(in[off + i] ^ block[i]);
        off += n;
    }
}

/* ── Poly1305 (26-bit limbs, 32x32->64 multiplies) ──────────────────────── */

typedef struct {
    uint32_t r[5];
    uint32_t h[5];
    uint32_t pad[4];
    uint8_t  buf[16];
    size_t   used;
} poly_t;

static void poly_init(poly_t *p, const uint8_t key[32])
{
    unsigned i;

    /* r is clamped as required by RFC 8439 */
    p->r[0] =  load32(key)            & 0x3ffffffUL;
    p->r[1] = (load32(key + 3)  >> 2) & 0x3ffff03UL;
    p->r[2] = (load32(key + 6)  >> 4) & 0x3ffc0ffUL;
    p->r[3] = (load32(key + 9)  >> 6) & 0x3f03fffUL;
    p->r[4] = (load32(key + 12) >> 8) & 0x00fffffUL;
    for (i = 0U; i < 5U; i++) p->h[i] = 0U;
    for (i = 0U; i < 4U; i++) p->pad[i] = load32(key + 16U + 4U * i);
    p->used = 0U;
}

/* h = (h + block) * r mod 2^130-5; hibit is 2^128 for full blocks. */
static void poly_block(poly_t *p, const uint8_t m[16], uint32_t hibit)
{
    uint32_t r0 = p->r[0], r1 = p->r[1], r2 = p->r[2], r3 = p->r[3], r4 = p->r[4];
    uint32_t s1 = r1 * 5U, s2 = r2 * 5U, s3 = r3 * 5U, s4 = r4 * 5U;
    uint32_t h0, h1, h2, h3, h4, c;
    uint64_t d0, d1, d2, d3, d4;

    h0 = p->h[0] + ( load32(m)            & 0x3ffffffUL);
    h1 = p->h[1] + ((load32(m + 3)  >> 2) & 0x3ffffffUL);
    h2 = p->h[2] + ((load32(m + 6)  >> 4) & 0x3ffffffUL);
    h3 = p->h[3] + ((load32(m + 9)  >> 6) & 0x3ffffffUL);
    h4 = p->h[4] + ((load32(m + 12) >> 8) | hibit);

#define MUL(a, b) ((uint64_t)(a) * (b))
    d0 = MUL(h0, r0) + MUL(h1, s4) + MUL(h2, s3) + MUL(h3, s2) + MUL(h4, s1);
    d1 = MUL(h0, r1) + MUL(h1, r0) + MUL(h2, s4) + MUL(h3, s3) + MUL(h4, s2);
    d2 = MUL(h0, r2) + MUL(h1, r1) + MUL(h2, r0) + MUL(h3, s4) + MUL(h4, s3);
    d3 = MUL(h0, r3) + MUL(h1, r2) + MUL(h2, r1) + MUL(h3, r0) + MUL(h4, s4);
    d4 = MUL(h0, r4) + MUL(h1, r3) + MUL(h2, r2) + MUL(h3, r1) + MUL(h4, r0);
#undef MUL

    c = (uint32_t)(d0 >> 26); h0 = (uint32_t)d0 & 0x3ffffffUL; d1 += c;
    c = (uint32_t)(d1 >> 26); h1 = (uint32_t)d1 & 0x3ffffffUL; d2 += c;
    c = (uint32_t)(d2 >> 26); h2 = (uint32_t)d2 & 0x3ffffffUL; d3 += c;
    c = (uint32_t)(d3 >> 26); h3 = (uint32_t)d3 & 0x3ffffffUL; d4 += c;
    c = (uint32_t)(d4 >> 26); h4 = (uint32_t)d4 & 0x3ffffffUL;
    h0 += c * 5U;
    c = h0 >> 26; h0 &= 0x3ffffffUL;
    h1 += c;

    p->h[0] = h0; p->h[1] = h1; p->h[2] = h2; p->h[3] = h3; p->h[4] = h4;
}

static void poly_update(poly_t *p, const uint8_t *m, size_t len)
{
    while (len > 0U) {
        size_t n = 16U - p->used;

        if (n > len) n = len;
        memcpy(p->buf + p->used, m, n);
        p->used += n;
        m       += n;
        len     -= n;
        if (p->used == 16U) {
            poly_block(p, p->buf, 1UL << 24);
            p->used = 0U;
        }
    }
}

/* Zero-fill to a 16-byte boundary (AEAD padding). */
static void poly_pad16(poly_t *p)
{
    if (p->used != 0U) {
        memset(p->buf + p->used, 0, 16U - p->used);
        poly_block(p, p->buf, 1UL << 24);
        p->used = 0U;
    }
}

static void poly_finish(poly_t *p, uint8_t tag[16])
{
    uint32_t h0, h1, h2, h3, h4, g0, g1, g2, g3, g4, c, mask;
    uint64_t f;

    if (p->used != 0U) {
        p->buf[p->used] = 1U;
        memset(p->buf + p->used + 1U, 0, 15U - p->used);
        poly_block(p, p->buf, 0U);
    }

    h0 = p->h[0]; h1 = p->h[1]; h2 = p->h[2]; h3 = p->h[3]; h4 = p->h[4];

    c = h1 >> 26; h1 &= 0x3ffffffUL; h2 += c;
    c = h2 >> 26; h2 &= 0x3ffffffUL; h3 += c;
    c = h3 >> 26; h3 &= 0x3ffffffUL; h4 += c;
    c = h4 >> 26; h4 &= 0x3ffffffUL; h0 += c * 5U;
    c = h0 >> 26; h0 &= 0x3ffffffUL; h1 += c;

    /* g = h - (2^130 - 5); keep g if it did not borrow (constant time) */
    g0 = h0 + 5U; c = g0 >> 26; g0 &= 0x3ffffffUL;
    g1 = h1 + c;  c = g1 >> 26; g1 &= 0x3ffffffUL;
    g2 = h2 + c;  c = g2 >> 26; g2 &= 0x3ffffffUL;
    g3 = h3 + c;  c = g3 >> 26; g3 &= 0x3ffffffUL;
    g4 = h4 + c - (1UL << 26);

    mask = (g4 >> 31) - 1U;
    h0 = (h0 & ~mask) | (g0 & mask);
    h1 = (h1 & ~mask) | (g1 & mask);
    h2 = (h2 & ~mask) | (g2 & mask);
    h3 = (h3 & ~mask) | (g3 & mask);
    h4 = (h4 & ~mask) | (g4 & mask);

    /* pack into 32-bit words, then add the pad modulo 2^128 */
    h0 = (h0      ) | (h1 << 26);
    h1 = (h1 >>  6) | (h2 << 20);
    h2 = (h2 >> 12) | (h3 << 14);
    h3 = (h3 >> 18) | (h4 <<  8);

    f = (uint64_t)h0 + p->pad[0];             store32(tag,      (uint32_t)f);
    f = (uint64_t)h1 + p->pad[1] + (f >> 32); store32(tag + 4,  (uint32_t)f);
    f = (uint64_t)h2 + p->pad[2] + (f >> 32); store32(tag + 8,  (uint32_t)f);
    f = (uint64_t)h3 + p->pad[3] + (f >> 32); store32(tag + 12, (uint32_t)f);
}

void emesh_poly1305(const uint8_t key[32], const uint8_t *msg, size_t len,
                    uint8_t tag[16])
{
    poly_t p;

    poly_init(&p, key);
    poly_update(&p, msg, len);
    poly_finish(&p, tag);
}

/* ── AEAD ───────────────────────────────────────────────────────────────── */

static void aead_tag(const uint8_t key[32], const uint8_t nonce[12],
                     const uint8_t *aad, size_t aad_len,
                     const uint8_t *ct, size_t len, uint8_t tag[16])
{
    uint8_t block[64];
    uint8_t lens[16];
    poly_t  p;

    emesh_chacha20_block(key, 0U, nonce, block);
    poly_init(&p, block);
    poly_update(&p, aad, aad_len);
    poly_pad16(&p);
    poly_update(&p, ct, len);
    poly_pad16(&p);
    store32(lens,      (uint32_t)aad_len);
    store32(lens + 4,  (uint32_t)((uint64_t)aad_len >> 32));
    store32(lens + 8,  (uint32_t)len);
    store32(lens + 12, (uint32_t)((uint64_t)len >> 32));
    poly_update(&p, lens, sizeof(lens));
    poly_finish(&p, tag);
}

void emesh_aead_seal(const uint8_t key32[32], const uint8_t nonce12[12],
                     const uint8_t *aad, size_t aad_len,
                     const uint8_t *in, size_t len,
                     uint8_t *out, uint8_t tag16[16])
{
    emesh_chacha20_xor(key32, 1U, nonce12, in, out, len);
    aead_tag(key32, nonce12, aad, aad_len, out, len, tag16);
}

bool emesh_aead_open(const uint8_t key32[32], const uint8_t nonce12[12],
                     const uint8_t *aad, size_t aad_len,
                     const uint8_t *in, size_t len,
                     uint8_t *out, const uint8_t tag16[16])
{
    uint8_t  tag[16];
    unsigned diff = 0U;
    unsigned i;

    aead_tag(key32, nonce12, aad, aad_len, in, len, tag);
    for (i = 0U; i < 16U; i++) diff |= (unsigned)(tag[i] ^ tag16[i]);
    if (diff != 0U) {
        return false;
    }
    emesh_chacha20_xor(key32, 1U, nonce12, in, out, len);
    return true;
}
