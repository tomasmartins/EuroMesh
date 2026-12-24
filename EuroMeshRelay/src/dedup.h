/*
 * dedup.h — Per-source frame deduplication via sequence-number tracking.
 *
 * Each unique src_id gets a slot in a fixed table holding the last
 * DEDUP_WINDOW (type, seq) pairs from that source.  A pair is a duplicate
 * only for DEDUP_HOLD_MS after it was recorded, so that a deliberate
 * retransmission (e.g. after a lost ACK) gets through again.
 *
 */

#ifndef DEDUP_H
#define DEDUP_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define DEDUP_TABLE_SIZE   16U  /* max unique sources tracked              */
#define DEDUP_WINDOW        8U  /* seq numbers remembered per source       */
#define DEDUP_HOLD_MS    3000U  /* a match older than this is not a dup  */

typedef struct {
    uint32_t key;    /* type << 16 | seq                        */
    uint32_t t_ms;   /* when this key was last accepted         */
} dedup_seen_t;

typedef struct {
    uint32_t     src_id;
    dedup_seen_t seen[DEDUP_WINDOW]; /* ring buffer of recent frames    */
    uint8_t      head;               /* next write position in ring     */
    uint8_t      count;              /* valid entries (0..WINDOW)       */
    uint32_t     last_seen_ms;
} dedup_entry_t;

typedef struct {
    dedup_entry_t entries[DEDUP_TABLE_SIZE];
    uint8_t       count;
    uint8_t       _pad[3];
} dedup_table_t;

void dedup_init(dedup_table_t *tbl);

/*
 * Check whether (src_id, type, seq) is a duplicate.
 * If not a duplicate, record it so copies arriving within DEDUP_HOLD_MS are
 * rejected.
 * Evicts the oldest (least recently active) entry when the table is full.
 * Returns true if the frame is a duplicate and should be dropped.
 */
bool dedup_is_duplicate(dedup_table_t *tbl, uint32_t src_id, uint8_t type,
                        uint16_t seq, uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* DEDUP_H */
