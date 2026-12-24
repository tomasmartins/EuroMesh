#ifndef STUB_ADAFRUIT_GFX_H
#define STUB_ADAFRUIT_GFX_H
#include <stdint.h>
struct Adafruit_GFX {
    void fillScreen(uint16_t c);
    void fillRect(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t c);
    void drawRoundRect(int16_t x, int16_t y, int16_t w, int16_t h, int16_t r,
                       uint16_t c);
    void setTextSize(uint8_t s);
    void setTextColor(uint16_t fg);
    void setTextColor(uint16_t fg, uint16_t bg);
    void setCursor(int16_t x, int16_t y);
    void setRotation(uint8_t r);
    void print(const char *s);
};
#endif
