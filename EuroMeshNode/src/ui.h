/*
 * Watch UI (LVGL). Knows nothing about the radio or the PMU: main.cpp passes
 * the state in through UiModel and receives user actions through UiHooks.
 */
#pragma once

#include <Adafruit_ST7789.h>
#include <stdint.h>
#include <time.h>

struct UiModel {
    bool     beaconSeen;     // at least one beacon since boot
    bool     linked;         // last beacon is recent
    bool     radioAsleep;    // parked because the battery is critical
    float    rssi, snr;
    uint8_t  stratum;        // 0 = GPS, 255 = unknown
    uint32_t gatewayId;
    uint32_t beaconAgeS;
    time_t   utc;            // 0 = not synchronised
    int      batteryPct;     // -1 = unknown
    bool     charging;
    bool     joined;
    uint32_t nextSendS;
    uint32_t sentCount;
    uint32_t nodeId;
};

struct UiSettings {
    uint8_t screenOffS;      // 10, 30 or 60
    uint8_t brightnessPct;   // 30, 60 or 100
    bool    vibration;
};

struct UiHooks {
    bool (*readTouch)(uint16_t &x, uint16_t &y);   // true while touched
    void (*setBacklight)(uint8_t pct);             // 0 = off
    void (*haptic)();
    void (*setJoined)(bool joined);
    void (*saveSettings)(const UiSettings &s);
};

void uiBegin(Adafruit_ST7789 &tft, const UiHooks &hooks, const UiSettings &settings);
void uiUpdate(const UiModel &model);
void uiShowRadioError(int code);
void uiLoop();               // call often: draws, reads touch, blanks the screen
