/*
 * emesh_airtime.h — LoRa time on air and duty-cycle budget (integer only).
 *
 * Radio settings assumed: SF7, BW125, CR4/5, 8-symbol preamble, explicit
 * header, CRC on.
 *
 * The budget is a token bucket for the 869.4–869.65 MHz 10 % duty cycle:
 * 36 s burst, refilled at 0.09 s/s (at most 360 s in any hour).
 */

#ifndef EMESH_AIRTIME_H
#define EMESH_AIRTIME_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define EMESH_BUCKET_CAPACITY_US   36000000UL  /* 36 s                     */
#define EMESH_BUCKET_REFILL_PER_MS 90UL        /* 0.09 s/s in us per ms    */

typedef struct {
    uint32_t level_us;  /* airtime available now */
    uint32_t last_ms;   /* time of last refill   */
} emesh_bucket_t;

/* Time on air of a frame of frame_len bytes (header included), in us. */
uint32_t emesh_airtime_us(uint8_t frame_len);

/* Start with a full bucket.  now_ms is any monotonic millisecond counter. */
void emesh_bucket_init(emesh_bucket_t *b, uint32_t now_ms);

/* Take us from the bucket if it holds that much; otherwise take nothing. */
bool emesh_bucket_try(emesh_bucket_t *b, uint32_t us, uint32_t now_ms);

/* Account for a transmission that goes out regardless; stops at zero. */
void emesh_bucket_charge(emesh_bucket_t *b, uint32_t us, uint32_t now_ms);

/*
 * Milliseconds until us will be available (0 = now).  UINT32_MAX if us is
 * larger than the bucket.
 */
uint32_t emesh_bucket_wait_ms(emesh_bucket_t *b, uint32_t us, uint32_t now_ms);

/*
 * True if a transmission of airtime_us starting at utc_ms stays clear of the
 * beacon window (first 1100 ms of the minute, and not past 59.9 s).  Only
 * meaningful with valid UTC: callers without it must not apply it.
 */
bool emesh_phase_ok(uint64_t utc_ms, uint32_t airtime_us);

#ifdef __cplusplus
}
#endif

#endif /* EMESH_AIRTIME_H */
