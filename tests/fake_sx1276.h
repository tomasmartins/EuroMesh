/* Simulated radio and clock for the relay tests. */
#ifndef FAKE_SX1276_H
#define FAKE_SX1276_H

#include <stdint.h>

#define FAKE_MAX_EVENTS 128
#define FAKE_MAX_TX     512

typedef struct {
    uint32_t t;           /* ms after fake_start */
    int16_t  rssi;
    uint8_t  len;
    uint8_t  data[255];
    int      done;
} fake_frame_t;

extern fake_frame_t fake_tx[FAKE_MAX_TX];
extern int          fake_tx_count;
extern void       (*fake_on_tx)(const fake_frame_t *f);

void     fake_reset(uint32_t start_tick);
uint32_t fake_now(void);                        /* ms since fake_reset */
void     fake_inject(uint32_t t, const uint8_t *data, uint8_t len, int16_t rssi);
void     fake_run(uint32_t duration_ms);        /* runs relay_main */

#endif
