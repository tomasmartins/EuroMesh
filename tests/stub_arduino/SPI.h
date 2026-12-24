#ifndef STUB_SPI_H
#define STUB_SPI_H
#include <stdint.h>
#define HSPI 2
struct SPIClass {
    SPIClass(int bus = 0);
    void begin(int sck, int miso, int mosi, int ss);
};
extern SPIClass SPI;
#endif
