#ifndef STUB_XPOWERSLIB_H
#define STUB_XPOWERSLIB_H
#include <stdint.h>
#include "Wire.h"
#define AXP2101_SLAVE_ADDRESS 0x34
struct XPowersAXP2101 {
    bool     begin(TwoWire &w, uint8_t addr, int sda, int scl);
    bool     isCharging();
    uint16_t getBattVoltage();
    bool     setALDO3Voltage(uint16_t mv);
    bool     setALDO4Voltage(uint16_t mv);
    bool     setBLDO2Voltage(uint16_t mv);
    bool     enableALDO3();
    bool     enableALDO4();
    bool     enableBLDO2();
};
#endif
