/*
 * Watch UI (LVGL). Knows nothing about the radio or the PMU: main.cpp passes
 * the state in through UiModel and receives user actions through UiHooks.
 */
#pragma once

#include <Adafruit_ST7789.h>
#include <stdint.h>
#include <time.h>

constexpr int      UI_MAX_GATEWAYS = 8;
constexpr uint32_t UI_IN_RANGE_S   = 150;   // 2.5 beacon periods (60 s)

// One beacon sender. Relays beacon too, and the frame does not tell them apart.
struct UiGateway {
    uint32_t id;
    float    rssi, snr;
    uint8_t  stratum;        // 0 = GPS, 255 = unknown
    uint32_t ageS;           // since its last beacon
};

struct UiModel {
    bool     beaconSeen;     // at least one beacon since boot
    bool     linked;         // something is in range
    bool     radioAsleep;    // parked because the battery is critical
    // Those in range first, strongest first; then the ones that went quiet.
    UiGateway gateways[UI_MAX_GATEWAYS];
    int      gatewayCount;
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
