#ifndef STUB_WIRE_H
#define STUB_WIRE_H
#include <stddef.h>
#include <stdint.h>
struct TwoWire {
    TwoWire(int bus);
    bool    begin(int sda, int scl, uint32_t freq = 0);
    void    beginTransmission(uint8_t addr);
    uint8_t endTransmission(bool stop = true);
    size_t  write(uint8_t v);
    uint8_t requestFrom(int addr, int len);
    int     read();
};
extern TwoWire Wire;
#endif
