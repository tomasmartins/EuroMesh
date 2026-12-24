#ifndef STUB_ADAFRUIT_ST7789_H
#define STUB_ADAFRUIT_ST7789_H
#include "Adafruit_GFX.h"
#include "SPI.h"
struct Adafruit_ST7789 : Adafruit_GFX {
    Adafruit_ST7789(SPIClass *spi, int8_t cs, int8_t dc, int8_t rst);
    void init(uint16_t w, uint16_t h);
    void setSPISpeed(uint32_t hz);
};
#endif
