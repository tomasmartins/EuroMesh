#ifndef STUB_RADIOLIB_H
#define STUB_RADIOLIB_H
#include <stddef.h>
#include <stdint.h>
#include "SPI.h"

#define RADIOLIB_ERR_NONE            0
#define RADIOLIB_ERR_TX_TIMEOUT      (-5)
#define RADIOLIB_ERR_CRC_MISMATCH    (-7)
#define RADIOLIB_ERR_SPI_CMD_TIMEOUT (-705)
#define RADIOLIB_SX126X_IRQ_ALL      0x43FFU
#define RADIOLIB_IRQ_RX_DONE         1

struct Module { Module(int cs, int irq, int rst, int busy, SPIClass &spi); };

struct SX1262 {
    SX1262(Module *mod);
    int16_t begin(float freq, float bw, uint8_t sf, uint8_t cr, uint8_t sync,
                  int8_t power, uint16_t preamble, float tcxo);
    int16_t reset();
    int16_t standby();
    int16_t sleep();
    int16_t clearIrqFlags(uint32_t flags);
    int16_t invertIQ(bool enable);
    int16_t startReceive();
    int16_t startTransmit(const uint8_t *data, size_t len);
    int16_t finishTransmit();
    int16_t checkIrq(int irq);
    int16_t setTCXO(float voltage);
    int16_t setDio2AsRfSwitch();
    int16_t setCurrentLimit(float ma);
    int16_t readData(uint8_t *data, size_t len);
    size_t  getPacketLength();
    float   getRSSI();
    float   getSNR();
    unsigned long getTimeOnAir(size_t len);
    void    setPacketSentAction(void (*func)(void));
};
#endif
