/* Minimal stand-ins so main.cpp can be syntax-checked on the host.
 * Declarations only: nothing here is ever linked or run. */
#ifndef STUB_ARDUINO_H
#define STUB_ARDUINO_H

#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define HIGH         1
#define LOW          0
#define INPUT        0x01
#define OUTPUT       0x03
#define INPUT_PULLUP 0x05

void     pinMode(int pin, int mode);
void     digitalWrite(int pin, int level);
int      digitalRead(int pin);
uint32_t millis(void);
void     delay(uint32_t ms);
float    temperatureRead(void);

struct HardwareSerial {
    void begin(unsigned long baud);
    void print(const char *s);
    void println(const char *s);
    int  available();
    int  read();
    int  printf(const char *fmt, ...) __attribute__((format(printf, 2, 3)));
};
extern HardwareSerial Serial;

struct EspClass { uint64_t getEfuseMac(); };
extern EspClass ESP;

#endif
