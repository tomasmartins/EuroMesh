/*
 * emesh_crypto.h — ChaCha20-Poly1305 AEAD (RFC 8439), portable C.
 */

#ifndef EMESH_CRYPTO_H
#define EMESH_CRYPTO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define EMESH_KEY_SIZE    32U
#define EMESH_NONCE_SIZE  12U
#define EMESH_TAG_SIZE    16U

/* One 64-byte keystream block. */
void emesh_chacha20_block(const uint8_t key[32], uint32_t counter,
                          const uint8_t nonce[12], uint8_t out[64]);

/* XOR len bytes with the keystream starting at block counter.  in may == out. */
void emesh_chacha20_xor(const uint8_t key[32], uint32_t counter,
                        const uint8_t nonce[12],
                        const uint8_t *in, uint8_t *out, size_t len);

/* One-shot Poly1305; key is a one-time key. */
void emesh_poly1305(const uint8_t key[32], const uint8_t *msg, size_t len,
                    uint8_t tag[16]);

/* Encrypt len bytes into out (may == in) and write the tag. */
void emesh_aead_seal(const uint8_t key32[32], const uint8_t nonce12[12],
                     const uint8_t *aad, size_t aad_len,
                     const uint8_t *in, size_t len,
                     uint8_t *out, uint8_t tag16[16]);

/*
 * Verify the tag, then decrypt len bytes into out (may == in).
 * Returns false, writing nothing to out, if verification fails.
 */
bool emesh_aead_open(const uint8_t key32[32], const uint8_t nonce12[12],
                     const uint8_t *aad, size_t aad_len,
                     const uint8_t *in, size_t len,
                     uint8_t *out, const uint8_t tag16[16]);

#ifdef __cplusplus
}
#endif

#endif /* EMESH_CRYPTO_H */
