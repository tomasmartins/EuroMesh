/* Fake sx1276 driver, HAL and GPS: simulated time, scripted reception. */
#include <assert.h>
#include <setjmp.h>
#include <string.h>

#include "stm32f4xx_hal.h"
#include "emesh_airtime.h"
#include "gps_pps.h"
#include "sx1276.h"
#include "fake_sx1276.h"

int relay_main(void);

GPIO_TypeDef stub_gpio;
fake_frame_t fake_tx[FAKE_MAX_TX];
int          fake_tx_count;
void       (*fake_on_tx)(const fake_frame_t *f);

static fake_frame_t rx[FAKE_MAX_EVENTS];
static int          rx_count;
static uint32_t     tick, start, end;
static jmp_buf      stop;

void fake_reset(uint32_t start_tick)
{
    tick = start = start_tick;
    rx_count = fake_tx_count = 0;
    fake_on_tx = NULL;
}

uint32_t fake_now(void) { return tick - start; }

void fake_inject(uint32_t t, const uint8_t *data, uint8_t len, int16_t rssi)
{
    fake_frame_t *f;

    assert(rx_count < FAKE_MAX_EVENTS);
    f = &rx[rx_count++];
    f->t = t;
    f->rssi = rssi;
    f->len = len;
    f->done = 0;
    memcpy(f->data, data, len);
}

void fake_run(uint32_t duration_ms)
{
    end = duration_ms;
    if (setjmp(stop) == 0) {
        relay_main();
    }
}

static void advance(uint32_t ms)
{
    tick += ms;
    if (fake_now() >= end) {
        longjmp(stop, 1);
    }
}

uint32_t HAL_GetTick(void) { return tick; }
void HAL_Delay(uint32_t ms) { advance(ms); }

void sx1276_init(sx1276_t *r) { (void)r; }
void sx1276_configure_lora(sx1276_t *r, const sx1276_lora_config_t *c)
{ (void)r; (void)c; }

HAL_StatusTypeDef sx1276_cad(sx1276_t *r, bool *active, uint32_t timeout_ms)
{
    (void)r; (void)timeout_ms;
    *active = false;
    return HAL_OK;
}

HAL_StatusTypeDef sx1276_send_bytes(sx1276_t *r, const uint8_t *data,
                                    uint8_t len, uint32_t timeout_ms)
{
    fake_frame_t *f;

    (void)r; (void)timeout_ms;
    assert(fake_tx_count < FAKE_MAX_TX);
    f = &fake_tx[fake_tx_count++];
    f->t = fake_now();
    f->len = len;
    memcpy(f->data, data, len);
    if (fake_on_tx != NULL) {
        fake_on_tx(f);
    }
    advance(emesh_airtime_us(len) / 1000U);
    return HAL_OK;
}

HAL_StatusTypeDef sx1276_receive_bytes(sx1276_t *r, uint8_t *buffer,
                                       uint16_t capacity, uint8_t *len,
                                       sx1276_rx_metadata_t *meta)
{
    int best = -1;
    int i;

    (void)r;
    for (i = 0; i < rx_count; ++i) {
        if (!rx[i].done && rx[i].t <= fake_now()
                && (best < 0 || rx[i].t < rx[best].t)) {
            best = i;
        }
    }
    if (best < 0) {
        advance(1);
        return HAL_BUSY;
    }
    rx[best].done = 1;
    if (rx[best].len > capacity) {
        return HAL_ERROR;
    }
    memcpy(buffer, rx[best].data, rx[best].len);
    *len = rx[best].len;
    memset(meta, 0, sizeof(*meta));
    meta->crc_ok = true;
    meta->rssi_dbm = rx[best].rssi;
    return HAL_OK;
}

void HAL_Init(void) {}
HAL_StatusTypeDef HAL_RCC_OscConfig(RCC_OscInitTypeDef *c)
{ (void)c; return HAL_OK; }
HAL_StatusTypeDef HAL_RCC_ClockConfig(RCC_ClkInitTypeDef *c, uint32_t l)
{ (void)c; (void)l; return HAL_OK; }
HAL_StatusTypeDef HAL_SPI_Init(SPI_HandleTypeDef *h) { (void)h; return HAL_OK; }
void HAL_GPIO_Init(GPIO_TypeDef *p, GPIO_InitTypeDef *i) { (void)p; (void)i; }
void HAL_GPIO_WritePin(GPIO_TypeDef *p, uint16_t n, GPIO_PinState s)
{ (void)p; (void)n; (void)s; }
void HAL_UART_IRQHandler(UART_HandleTypeDef *h) { (void)h; }
void HAL_GPIO_EXTI_IRQHandler(uint16_t pin) { (void)pin; }

void gps_pps_init(gps_pps_t *g) { (void)g; }
void gps_pps_feed_byte(gps_pps_t *g, uint8_t b) { (void)g; (void)b; }
void gps_pps_on_pps_edge(gps_pps_t *g, uint32_t t) { (void)g; (void)t; }
bool gps_pps_is_locked(const gps_pps_t *g, uint32_t n)
{ (void)g; (void)n; return false; }
void gps_pps_apply_to_sync(gps_pps_t *g, time_sync_t *s, uint32_t n)
{ (void)g; (void)s; (void)n; }
