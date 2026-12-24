/*
 * fake_lgw_hal.c — see fake_lgw_hal.h.  Nothing here touches any hardware.
 * Link with --wrap=clock_gettime,usleep,time,adjtimex, and build lgw_hal.c
 * with -Dsystem=fake_system so that its GPIO reset cannot run.
 */

#include <pthread.h>
#include <signal.h>
#include <stdlib.h>
#include <string.h>
#include <sys/timex.h>
#include <time.h>

#include "fake_lgw_hal.h"
#include "loragw_hal.h"

#define RX_MAX  16
#define IDLE_POLL_US  5000U   /* RX_POLL_INTERVAL_US in gateway_main.c */

int gateway_main(int argc, char *argv[]);
int fake_system(const char *cmd);
int __wrap_clock_gettime(clockid_t id, struct timespec *ts);
int __wrap_usleep(useconds_t us);
time_t __wrap_time(time_t *out);
int __wrap_adjtimex(struct timex *tx);

fake_tx_t fake_tx[FAKE_TX_MAX];
int       fake_tx_count;
uint64_t  fake_now_ms;
uint32_t  fake_step_ms = 5U;
bool      fake_unsync;

static struct lgw_pkt_rx_s g_rx[RX_MAX];
static int                 g_rx_count;

static pthread_t       g_thread;
static pthread_mutex_t g_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t  g_cond = PTHREAD_COND_INITIALIZER;
static bool            g_gw_turn;
static bool            g_stop;
static bool            g_exited;
static int             g_status;
static int             g_argc;
static char          **g_argv;

/* ── Simulated time ──────────────────────────────────────────────────────── */

int __wrap_clock_gettime(clockid_t id, struct timespec *ts)
{
    uint64_t ms = fake_now_ms
                + (id == CLOCK_REALTIME ? FAKE_UTC_BASE_MS : 1000000ULL);

    ts->tv_sec  = (time_t)(ms / 1000U);
    ts->tv_nsec = (long)(ms % 1000U) * 1000000L;
    return 0;
}

int __wrap_usleep(useconds_t us)
{
    fake_now_ms += (us == IDLE_POLL_US) ? fake_step_ms : us / 1000U;
    return 0;
}

time_t __wrap_time(time_t *out)
{
    time_t t = (time_t)((FAKE_UTC_BASE_MS + fake_now_ms) / 1000U);

    if (out != NULL) {
        *out = t;
    }
    return t;
}

int __wrap_adjtimex(struct timex *tx)
{
    tx->status = fake_unsync ? STA_UNSYNC : 0;
    return fake_unsync ? TIME_ERROR : TIME_OK;
}

int fake_system(const char *cmd)
{
    (void)cmd;
    return 0;
}

/* ── Thread hand-over ────────────────────────────────────────────────────── */

static void give_turn(bool to_gw)
{
    g_gw_turn = to_gw;
    pthread_cond_broadcast(&g_cond);
}

static void wait_turn(bool gw)
{
    while (g_gw_turn != gw && !(!gw && g_exited)) {
        pthread_cond_wait(&g_cond, &g_lock);
    }
}

static void *gw_thread(void *arg)
{
    int status;

    (void)arg;
    pthread_mutex_lock(&g_lock);
    wait_turn(true);
    pthread_mutex_unlock(&g_lock);

    status = gateway_main(g_argc, g_argv);

    pthread_mutex_lock(&g_lock);
    g_status = status;
    g_exited = true;
    give_turn(false);
    pthread_mutex_unlock(&g_lock);
    return NULL;
}

void fake_start(int argc, char **argv)
{
    g_argc = argc;
    g_argv = argv;
    if (pthread_create(&g_thread, NULL, gw_thread, NULL) != 0) {
        abort();
    }
    fake_poll();
}

void fake_poll(void)
{
    pthread_mutex_lock(&g_lock);
    give_turn(true);
    wait_turn(false);
    pthread_mutex_unlock(&g_lock);
}

int fake_stop(void)
{
    g_stop = true;
    fake_poll();
    pthread_join(g_thread, NULL);
    return g_status;
}

void fake_rx(const uint8_t *buf, uint8_t len, float rssi, bool crc_ok)
{
    struct lgw_pkt_rx_s *p;

    if (g_rx_count >= RX_MAX) {
        abort();
    }
    p = &g_rx[g_rx_count++];
    memset(p, 0, sizeof(*p));
    p->modulation = MOD_LORA;
    p->status     = crc_ok ? STAT_CRC_OK : STAT_CRC_BAD;
    p->datarate   = DR_LORA_SF7;
    p->rssi       = rssi;
    p->snr        = 7.0f;
    p->size       = len;
    memcpy(p->payload, buf, len);
}

/* ── libloragw ───────────────────────────────────────────────────────────── */

int lgw_board_setconf(struct lgw_conf_board_s conf)
{
    (void)conf;
    return LGW_HAL_SUCCESS;
}

int lgw_rxrf_setconf(uint8_t rf_chain, struct lgw_conf_rxrf_s conf)
{
    (void)rf_chain;
    (void)conf;
    return LGW_HAL_SUCCESS;
}

int lgw_rxif_setconf(uint8_t if_chain, struct lgw_conf_rxif_s conf)
{
    (void)if_chain;
    (void)conf;
    return LGW_HAL_SUCCESS;
}

int lgw_start(void) { return LGW_HAL_SUCCESS; }
int lgw_stop(void)  { return LGW_HAL_SUCCESS; }

int lgw_receive(uint8_t max_pkt, struct lgw_pkt_rx_s *pkt_data)
{
    int n;

    if (g_stop) {
        raise(SIGTERM);
        return 0;
    }

    pthread_mutex_lock(&g_lock);
    give_turn(false);
    wait_turn(true);
    pthread_mutex_unlock(&g_lock);

    if (g_stop) {
        raise(SIGTERM);
        return 0;
    }
    n = (g_rx_count < (int)max_pkt) ? g_rx_count : (int)max_pkt;
    memcpy(pkt_data, g_rx, (size_t)n * sizeof(g_rx[0]));
    memmove(g_rx, g_rx + n, (size_t)(g_rx_count - n) * sizeof(g_rx[0]));
    g_rx_count -= n;
    return n;
}

int lgw_send(struct lgw_pkt_tx_s pkt_data)
{
    fake_tx_t *t;

    if (fake_tx_count >= FAKE_TX_MAX || pkt_data.size > sizeof(t->buf)) {
        abort();
    }
    t = &fake_tx[fake_tx_count++];
    t->t_ms = fake_now_ms;
    t->len  = (uint8_t)pkt_data.size;
    memcpy(t->buf, pkt_data.payload, pkt_data.size);
    return LGW_HAL_SUCCESS;
}

int lgw_status(uint8_t select, uint8_t *code)
{
    (void)select;
    *code = TX_FREE;
    return LGW_HAL_SUCCESS;
}
