/*
 * ChaCha20-Poly1305 against the RFC 8439 vectors (public test data) and,
 * when built with HAVE_LIBCRYPTO, against OpenSSL.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef HAVE_LIBCRYPTO
#include <openssl/evp.h>
#endif

#include "emesh_crypto.h"

static int failures;

#define CHECK(c) do { if (!(c)) { failures++; \
    fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

static size_t unhex(const char *s, uint8_t *out)
{
    size_t n = 0;
    unsigned v;

    while (*s) {
        if (*s == ' ') { s++; continue; }
        if (sscanf(s, "%2x", &v) != 1) exit(2);
        out[n++] = (uint8_t)v;
        s += 2;
    }
    return n;
}

static const char SUNSCREEN[] =
    "Ladies and Gentlemen of the class of '99: If I could offer you only one "
    "tip for the future, sunscreen would be it.";

static void test_rfc_cipher(void)
{
    uint8_t key[32], nonce[12], out[128], want[128], block[64], aad[12], tag[16];
    const uint8_t *pt = (const uint8_t *)SUNSCREEN;
    size_t len = strlen(SUNSCREEN);
    unsigned i;

    CHECK(len == 114);
    for (i = 0; i < 32; i++) key[i] = (uint8_t)i;

    /* 2.3.2 */
    unhex("000000090000004a00000000", nonce);
    emesh_chacha20_block(key, 1, nonce, block);
    unhex("10f1e7e4d13b5915500fdd1fa32071c4 c7d1f4c733c068030422aa9ac3d46c4e"
          "d2826446079faa0914c2d705d98b02a2 b5129cd1de164eb9cbd083e8a2503c4e",
          want);
    CHECK(memcmp(block, want, 64) == 0);

    /* 2.4.2 */
    unhex("000000000000004a00000000", nonce);
    emesh_chacha20_xor(key, 1, nonce, pt, out, len);
    CHECK(unhex("6e2e359a2568f98041ba0728dd0d6981 e97e7aec1d4360c20a27afccfd9fae0b"
                "f91b65c5524733ab8f593dabcd62b357 1639d624e65152ab8f530c359f0861d8"
                "07ca0dbf500d6a6156a38e088a22b65e 52bc514d16ccf806818ce91ab7793736"
                "5af90bbf74a35be6b40b8eedf2785e42 874d", want) == len);
    CHECK(memcmp(out, want, len) == 0);

    /* 2.5.2 */
    unhex("85d6be7857556d337f4452fe42d506a8 0103808afb0db2fd4abff6af4149f51b",
          key);
    emesh_poly1305(key,
                   (const uint8_t *)"Cryptographic Forum Research Group", 34,
                   tag);
    unhex("a8061dc1305136c6c22b8baf0c0127a9", want);
    CHECK(memcmp(tag, want, 16) == 0);

    /* 2.8.2 */
    for (i = 0; i < 32; i++) key[i] = (uint8_t)(0x80 + i);
    unhex("070000004041424344454647", nonce);
    unhex("50515253c0c1c2c3c4c5c6c7", aad);
    emesh_aead_seal(key, nonce, aad, sizeof(aad), pt, len, out, tag);
    CHECK(unhex("d31a8d34648e60db7b86afbc53ef7ec2 a4aded51296e08fea9e2b5a736ee62d6"
                "3dbea45e8ca9671282fafb69da92728b 1a71de0a9e060b2905d6a5b67ecd3b36"
                "92ddbd7f2d778b8c9803aee328091b58 fab324e4fad675945585808b4831d7bc"
                "3ff4def08e4b7a9de576d26586cec64b 6116", want) == len);
    CHECK(memcmp(out, want, len) == 0);
    unhex("1ae10b594f09e26a7e902ecbd0600691", want);
    CHECK(memcmp(tag, want, 16) == 0);
    CHECK(emesh_aead_open(key, nonce, aad, sizeof(aad), out, len, out, tag));
    CHECK(memcmp(out, pt, len) == 0);
}

/* RFC 8439 A.3: vectors 1 and 4..11 (the arithmetic edge cases). */
static void test_rfc_poly(void)
{
    static const struct { const char *key, *msg, *tag; } v[] = {
        {"00000000000000000000000000000000 00000000000000000000000000000000",
         "00000000000000000000000000000000 00000000000000000000000000000000"
         "00000000000000000000000000000000 00000000000000000000000000000000",
         "00000000000000000000000000000000"},
        {"1c9240a5eb55d38af333888604f6b5f0 473917c1402b80099dca5cbc207075c0",
         "2754776173206272696c6c69672c2061 6e642074686520736c6974687920746f"
         "7665730a446964206779726520616e64 2067696d626c6520696e207468652077"
         "6162653a0a416c6c206d696d73792077 6572652074686520626f726f676f7665"
         "732c0a416e6420746865206d6f6d6520 7261746873206f757467726162652e",
         "4541669a7eaaee61e708dc7cbcc5eb62"},
        {"02000000000000000000000000000000 00000000000000000000000000000000",
         "ffffffffffffffffffffffffffffffff",
         "03000000000000000000000000000000"},
        {"02000000000000000000000000000000 ffffffffffffffffffffffffffffffff",
         "02000000000000000000000000000000",
         "03000000000000000000000000000000"},
        {"01000000000000000000000000000000 00000000000000000000000000000000",
         "ffffffffffffffffffffffffffffffff f0ffffffffffffffffffffffffffffff"
         "11000000000000000000000000000000",
         "05000000000000000000000000000000"},
        {"01000000000000000000000000000000 00000000000000000000000000000000",
         "ffffffffffffffffffffffffffffffff fbfefefefefefefefefefefefefefefe"
         "01010101010101010101010101010101",
         "00000000000000000000000000000000"},
        {"02000000000000000000000000000000 00000000000000000000000000000000",
         "fdffffffffffffffffffffffffffffff",
         "faffffffffffffffffffffffffffffff"},
        {"01000000000000000400000000000000 00000000000000000000000000000000",
         "e33594d7505e43b90000000000000000 3394d7505e4379cd0100000000000000"
         "00000000000000000000000000000000 01000000000000000000000000000000",
         "14000000000000005500000000000000"},
        {"01000000000000000400000000000000 00000000000000000000000000000000",
         "e33594d7505e43b90000000000000000 3394d7505e4379cd0100000000000000"
         "00000000000000000000000000000000",
         "13000000000000000000000000000000"},
    };
    unsigned i;

    for (i = 0; i < sizeof(v) / sizeof(v[0]); i++) {
        uint8_t key[32], msg[160], want[16], tag[16];
        size_t len;

        CHECK(unhex(v[i].key, key) == 32);
        len = unhex(v[i].msg, msg);
        unhex(v[i].tag, want);
        emesh_poly1305(key, msg, len, tag);
        if (memcmp(tag, want, 16) != 0) {
            failures++;
            fprintf(stderr, "poly1305 A.3 case %u (index) wrong\n", i);
        }
    }
}

#ifdef HAVE_LIBCRYPTO
static unsigned rnd_state = 12345;

static uint8_t rnd8(void)
{
    rnd_state = rnd_state * 1103515245U + 12345U;
    return (uint8_t)(rnd_state >> 16);
}

static void openssl_seal(const uint8_t *key, const uint8_t *nonce,
                         const uint8_t *aad, int aad_len,
                         const uint8_t *pt, int len, uint8_t *ct, uint8_t *tag)
{
    EVP_CIPHER_CTX *c = EVP_CIPHER_CTX_new();
    int n = 0, m = 0;

    if (c == NULL ||
        EVP_EncryptInit_ex(c, EVP_chacha20_poly1305(), NULL, key, nonce) != 1 ||
        (aad_len && EVP_EncryptUpdate(c, NULL, &n, aad, aad_len) != 1) ||
        (len && EVP_EncryptUpdate(c, ct, &n, pt, len) != 1) ||
        EVP_EncryptFinal_ex(c, ct + len, &m) != 1 ||
        EVP_CIPHER_CTX_ctrl(c, EVP_CTRL_AEAD_GET_TAG, 16, tag) != 1) {
        fprintf(stderr, "OpenSSL failed\n");
        exit(2);
    }
    EVP_CIPHER_CTX_free(c);
}

static void test_against_openssl(void)
{
    unsigned t;

    for (t = 0; t < 10000; t++) {
        uint8_t key[32], nonce[12], aad[40], pt[300], a[316], b[316], back[300];
        uint8_t ta[16], tb[16];
        size_t len = (size_t)(rnd8() + rnd8()) % 300U, aad_len = rnd8() % 40U, i;

        for (i = 0; i < 32; i++) key[i] = rnd8();
        for (i = 0; i < 12; i++) nonce[i] = rnd8();
        for (i = 0; i < aad_len; i++) aad[i] = rnd8();
        for (i = 0; i < len; i++) pt[i] = rnd8();

        emesh_aead_seal(key, nonce, aad, aad_len, pt, len, a, ta);
        openssl_seal(key, nonce, aad, (int)aad_len, pt, (int)len, b, tb);
        if (memcmp(a, b, len) != 0 || memcmp(ta, tb, 16) != 0 ||
            !emesh_aead_open(key, nonce, aad, aad_len, b, len, back, tb) ||
            memcmp(back, pt, len) != 0) {
            failures++;
            fprintf(stderr, "mismatch with OpenSSL at case %u\n", t);
            return;
        }
        ta[t % 16U] ^= 1U;
        CHECK(!emesh_aead_open(key, nonce, aad, aad_len, a, len, back, ta));
    }
    printf("test_crypto: 10000 cases match OpenSSL\n");
}
#endif

int main(void)
{
    test_rfc_cipher();
    test_rfc_poly();
#ifdef HAVE_LIBCRYPTO
    test_against_openssl();
#else
    printf("test_crypto: libcrypto not available, comparison skipped\n");
#endif
    printf("test_crypto: %s\n", failures ? "FAILED" : "ok");
    return failures != 0;
}
