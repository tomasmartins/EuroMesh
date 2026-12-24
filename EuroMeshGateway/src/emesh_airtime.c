#include "emesh_airtime.h"

uint32_t emesh_airtime_us(uint8_t frame_len)
{
    uint32_t bits = 8UL * frame_len + 16UL;            /* 8PL - 4SF + 28 + 16 */
    uint32_t syms = 8UL + ((bits + 27UL) / 28UL) * 5UL;

    /* (12.25 + syms) symbols of 1024 us */
    return (49UL + 4UL * syms) * 256UL;
}

static void refill(emesh_bucket_t *b, uint32_t now_ms)
{
    uint32_t elapsed = now_ms - b->last_ms;
    uint32_t room    = EMESH_BUCKET_CAPACITY_US - b->level_us;

    /* Compare before multiplying so a long pause cannot overflow. */
    if (elapsed >= room / EMESH_BUCKET_REFILL_PER_MS + 1UL) {
        b->level_us = EMESH_BUCKET_CAPACITY_US;
    } else {
        uint32_t add = elapsed * EMESH_BUCKET_REFILL_PER_MS;
        b->level_us += (add < room) ? add : room;
    }
    b->last_ms = now_ms;
}

void emesh_bucket_init(emesh_bucket_t *b, uint32_t now_ms)
{
    b->level_us = EMESH_BUCKET_CAPACITY_US;
    b->last_ms  = now_ms;
}

bool emesh_bucket_try(emesh_bucket_t *b, uint32_t us, uint32_t now_ms)
{
    refill(b, now_ms);
    if (b->level_us < us) {
        return false;
    }
    b->level_us -= us;
    return true;
}

void emesh_bucket_charge(emesh_bucket_t *b, uint32_t us, uint32_t now_ms)
{
    refill(b, now_ms);
    b->level_us = (b->level_us > us) ? b->level_us - us : 0UL;
}

uint32_t emesh_bucket_wait_ms(emesh_bucket_t *b, uint32_t us, uint32_t now_ms)
{
    refill(b, now_ms);
    if (b->level_us >= us) {
        return 0UL;
    }
    if (us > EMESH_BUCKET_CAPACITY_US) {
        return UINT32_MAX;
    }
    return (us - b->level_us + EMESH_BUCKET_REFILL_PER_MS - 1UL)
           / EMESH_BUCKET_REFILL_PER_MS;
}

bool emesh_phase_ok(uint64_t utc_ms, uint32_t airtime_us)
{
    uint32_t phase = (uint32_t)(utc_ms % 60000U);

    return phase >= 1100U &&
           (uint64_t)phase * 1000U + airtime_us <= 59900000ULL;
}
