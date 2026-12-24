#include "emesh_secure.h"

#include <string.h>

static void nonce_and_aad(const uint8_t nonce8[8],
                          const emesh_frame_header_t *hdr,
                          uint8_t nonce12[12],
                          uint8_t aad[EMESH_FRAME_HEADER_SIZE])
{
    emesh_frame_header_t h = *hdr;

    h.ttl = 0U;
    emesh_frame_encode_header(&h, aad);
    nonce12[0] = (uint8_t)(hdr->src_id);
    nonce12[1] = (uint8_t)(hdr->src_id >> 8);
    nonce12[2] = (uint8_t)(hdr->src_id >> 16);
    nonce12[3] = (uint8_t)(hdr->src_id >> 24);
    memcpy(nonce12 + 4, nonce8, EMESH_SECURE_NONCE8);
}

uint8_t emesh_secure_seal(const uint8_t key[32], const uint8_t nonce8[8],
                          emesh_frame_header_t *hdr,
                          const uint8_t *pt, uint8_t pt_len, uint8_t *out)
{
    uint8_t nonce12[EMESH_NONCE_SIZE];
    uint8_t aad[EMESH_FRAME_HEADER_SIZE];

    if (pt_len > EMESH_SECURE_MAX_PLAIN) {
        return 0U;
    }
    hdr->length = (uint8_t)(pt_len + EMESH_SECURE_OVERHEAD);
    nonce_and_aad(nonce8, hdr, nonce12, aad);

    out[0] = EMESH_SECURE_VERSION;
    memcpy(out + 1, nonce8, EMESH_SECURE_NONCE8);
    emesh_aead_seal(key, nonce12, aad, sizeof(aad), pt, pt_len,
                    out + 9, out + 9 + pt_len);
    return hdr->length;
}

bool emesh_secure_open(const uint8_t key[32], const emesh_frame_header_t *hdr,
                       const uint8_t *payload, uint8_t *pt_out,
                       uint8_t *pt_len)
{
    uint8_t nonce12[EMESH_NONCE_SIZE];
    uint8_t aad[EMESH_FRAME_HEADER_SIZE];
    uint8_t n;

    if (hdr->length < EMESH_SECURE_OVERHEAD ||
        hdr->length > EMESH_FRAME_MAX_PAYLOAD ||
        payload[0] != EMESH_SECURE_VERSION) {
        return false;
    }
    n = (uint8_t)(hdr->length - EMESH_SECURE_OVERHEAD);
    nonce_and_aad(payload + 1, hdr, nonce12, aad);
    if (!emesh_aead_open(key, nonce12, aad, sizeof(aad), payload + 9, n,
                         pt_out, payload + 9 + n)) {
        return false;
    }
    *pt_len = n;
    return true;
}

static int hex_value(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

bool emesh_key_parse_hex(const char *s, uint8_t key[32])
{
    uint8_t  tmp[EMESH_KEY_SIZE];
    unsigned i;

    if (s == NULL) {
        return false;
    }
    for (i = 0U; i < 2U * EMESH_KEY_SIZE; i++) {
        int v = hex_value(s[i]);   /* also stops at a short string's NUL */

        if (v < 0) {
            return false;
        }
        if ((i & 1U) == 0U) tmp[i / 2U] = (uint8_t)(v << 4);
        else                tmp[i / 2U] |= (uint8_t)v;
    }
    for (; s[i] != '\0'; i++) {
        if (s[i] != ' ' && s[i] != '\t' && s[i] != '\r' && s[i] != '\n') {
            return false;
        }
    }
    memcpy(key, tmp, sizeof(tmp));
    return true;
}

void emesh_key_fingerprint(const uint8_t key[32], uint8_t out[4])
{
    /* All-zero nonce = src_id 0, which no node may use. */
    static const uint8_t zero[EMESH_NONCE_SIZE] = {0};

    emesh_chacha20_xor(key, 1U, zero, zero, out, 4U);
}
