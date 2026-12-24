/*
 * emesh_secure.h — Encrypted DATA payload envelope (pre-shared group key).
 *
 * Payload layout:  [ver=01][nonce8][ciphertext N][tag16]     overhead 25
 *
 * AEAD nonce (12 bytes) = src_id LE4 || nonce8
 * AAD = the 16-byte frame header with the ttl byte set to 0 (relays change it)
 *
 * A nonce8 value must never be used twice with the same key and src_id.
 * A retransmission resends the identical bytes.
 */

#ifndef EMESH_SECURE_H
#define EMESH_SECURE_H

#include <stdbool.h>
#include <stdint.h>

#include "emesh_crypto.h"
#include "emesh_frame.h"

#ifdef __cplusplus
extern "C" {
#endif

#define EMESH_SECURE_VERSION    0x01U
#define EMESH_SECURE_NONCE8     8U
#define EMESH_SECURE_OVERHEAD   25U   /* 1 + 8 + 16                        */
#define EMESH_SECURE_MAX_PLAIN  214U  /* EMESH_FRAME_MAX_PAYLOAD - 25      */

/*
 * Build the payload for hdr into out (room for EMESH_FRAME_MAX_PAYLOAD).
 * Sets hdr->length first, so every other header field must already be final.
 * Returns the payload length, or 0 if pt_len is too large (hdr untouched).
 */
uint8_t emesh_secure_seal(const uint8_t key[32], const uint8_t nonce8[8],
                          emesh_frame_header_t *hdr,
                          const uint8_t *pt, uint8_t pt_len, uint8_t *out);

/*
 * Authenticate and decrypt.  payload holds hdr->length bytes (the caller must
 * have checked that against the received length).  pt_out needs room for
 * EMESH_SECURE_MAX_PLAIN.  On failure nothing is written.
 */
bool emesh_secure_open(const uint8_t key[32], const emesh_frame_header_t *hdr,
                       const uint8_t *payload, uint8_t *pt_out,
                       uint8_t *pt_len);

/*
 * Parse exactly 64 hex characters, optionally followed by white space.
 * On failure key is left untouched.
 */
bool emesh_key_parse_hex(const char *s, uint8_t key[32]);

/* Non-secret fingerprint: first 4 bytes of the encryption of zeros. */
void emesh_key_fingerprint(const uint8_t key[32], uint8_t out[4]);

#ifdef __cplusplus
}
#endif

#endif /* EMESH_SECURE_H */
