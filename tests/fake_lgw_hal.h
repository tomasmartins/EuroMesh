/*
 * fake_lgw_hal.h — Fake libloragw and simulated clock for the gateway tests.
 *
 * The real lgw_hal.c runs on top of these.  The gateway runs in its own
 * thread and hands over to the test script at every lgw_receive() call, so
 * only one of the two ever runs at a time.
 */

#ifndef FAKE_LGW_HAL_H
#define FAKE_LGW_HAL_H

#include <stdbool.h>
#include <stdint.h>

#define FAKE_UTC_BASE_MS  1767225600000ULL  /* on a minute boundary */
#define FAKE_TX_MAX       4096

typedef struct {
    uint64_t t_ms;       /* simulated time of transmission */
    uint8_t  len;
    uint8_t  buf[255];
} fake_tx_t;

extern fake_tx_t fake_tx[FAKE_TX_MAX];
extern int       fake_tx_count;
extern uint64_t  fake_now_ms;    /* simulated time since start             */
extern uint32_t  fake_step_ms;   /* time that passes in one idle poll      */
extern bool      fake_unsync;    /* adjtimex() reports an unsynced clock   */

void fake_start(int argc, char **argv);    /* start gateway_main()         */
void fake_poll(void);                      /* run it up to the next poll   */
int  fake_stop(void);                      /* SIGTERM; returns exit status */

/* Queue a frame; all queued frames are returned by the next lgw_receive(). */
void fake_rx(const uint8_t *buf, uint8_t len, float rssi, bool crc_ok);

#endif /* FAKE_LGW_HAL_H */
