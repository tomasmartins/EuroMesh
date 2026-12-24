#include "ui.h"

#include <Arduino.h>
#include <lvgl.h>

namespace {

constexpr int SCREEN = 240;
constexpr int BUF_LINES = 24;

const uint32_t C_BG = 0x000000, C_TEXT = 0xFFFFFF, C_MUTED = 0xA3AEBB,
               C_ACCENT = 0x4CC9F0, C_GOOD = 0x3DDC84, C_WARN = 0xFFB020,
               C_BAD = 0xFF5A5F, C_CARD = 0x141A21, C_BUTTON = 0x1C232C;

Adafruit_ST7789 *display;
UiHooks    hooks;
UiSettings cfg;
UiModel    model = {};

lv_disp_draw_buf_t drawBuf;
lv_color_t         pixels[SCREEN * BUF_LINES];
lv_disp_drv_t      dispDrv;
lv_indev_drv_t     indevDrv;

bool screenOn  = true;
bool swallow   = false;   // ignore the touch that woke the screen
bool failed    = false;   // radio error screen stays up

// Home is the watch face, or the searching screen until a beacon is heard.
lv_obj_t *scrSearch, *scrFace, *scrSignal, *scrJoin, *scrNode, *scrSettings;

lv_obj_t *faceLink, *faceBatt, *faceTime, *faceDate, *faceGw, *faceRssi;
lv_obj_t *searchBatt, *searchHint;
lv_obj_t *sigRssi, *sigUnit, *sigQuality, *sigSnr, *sigSource, *sigAge, *sigButton;
lv_obj_t *nodeState, *nodeNext, *nodeSent, *nodeId;
lv_obj_t *setOff, *setBright, *setVib;

// ── Drivers ───────────────────────────────────────────────────────────────
void flush(lv_disp_drv_t *drv, const lv_area_t *a, lv_color_t *px) {
    uint32_t w = a->x2 - a->x1 + 1, h = a->y2 - a->y1 + 1;
    display->startWrite();
    display->setAddrWindow(a->x1, a->y1, w, h);
    display->writePixels(reinterpret_cast<uint16_t *>(px), w * h);
    display->endWrite();
    lv_disp_flush_ready(drv);
}

void readInput(lv_indev_drv_t *, lv_indev_data_t *data) {
    uint16_t x = 0, y = 0;
    bool pressed = hooks.readTouch(x, y);

    if (pressed && !screenOn) {
        screenOn = true;
        swallow  = true;
        hooks.setBacklight(cfg.brightnessPct);
        lv_disp_trig_activity(nullptr);
    }
    if (!pressed) swallow = false;

    data->state = (pressed && !swallow) ? LV_INDEV_STATE_PR : LV_INDEV_STATE_REL;
    if (pressed) { data->point.x = x; data->point.y = y; }
}

// ── Widgets ───────────────────────────────────────────────────────────────
lv_obj_t *makeScreen() {
    lv_obj_t *s = lv_obj_create(nullptr);
    lv_obj_set_style_bg_color(s, lv_color_hex(C_BG), 0);
    lv_obj_clear_flag(s, LV_OBJ_FLAG_SCROLLABLE);
    return s;
}

lv_obj_t *makeLabel(lv_obj_t *parent, const char *text, const lv_font_t *font,
                    uint32_t color, lv_align_t align, int x, int y) {
    lv_obj_t *l = lv_label_create(parent);
    lv_label_set_text(l, text);
    lv_obj_set_style_text_font(l, font, 0);
    lv_obj_set_style_text_color(l, lv_color_hex(color), 0);
    lv_obj_align(l, align, x, y);
    return l;
}

void setColor(lv_obj_t *o, uint32_t color) {
    lv_obj_set_style_text_color(o, lv_color_hex(color), 0);
}

lv_obj_t *makeButton(lv_obj_t *parent, int w, int h, uint32_t bg, lv_event_cb_t cb) {
    lv_obj_t *b = lv_btn_create(parent);
    lv_obj_set_size(b, w, h);
    lv_obj_set_style_bg_color(b, lv_color_hex(bg), 0);
    lv_obj_set_style_radius(b, h / 2, 0);
    lv_obj_set_style_shadow_width(b, 0, 0);
    lv_obj_set_style_pad_all(b, 0, 0);
    lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, nullptr);
    return b;
}

lv_obj_t *makeTextButton(lv_obj_t *parent, const char *text, int w,
                         uint32_t bg, uint32_t fg, lv_event_cb_t cb) {
    lv_obj_t *b = makeButton(parent, w, 48, bg, cb);
    makeLabel(b, text, &lv_font_montserrat_16, fg, LV_ALIGN_CENTER, 0, 0);
    return b;
}

void go(lv_obj_t *screen) {
    hooks.haptic();
    lv_scr_load(screen);
}

lv_obj_t *home() { return model.beaconSeen ? scrFace : scrSearch; }

void onHome(lv_event_t *)     { go(home()); }
void onSignal(lv_event_t *)   { go(scrSignal); }
void onSettings(lv_event_t *) { go(scrSettings); }
void onSignalButton(lv_event_t *) { go(model.joined ? scrNode : scrJoin); }

void onJoin(lv_event_t *) {
    hooks.setJoined(true);
    model.joined = true;
    go(scrNode);
}

void onLeave(lv_event_t *) {
    hooks.setJoined(false);
    model.joined = false;
    go(home());
}

void makeHeader(lv_obj_t *screen, const char *title, lv_event_cb_t back) {
    lv_obj_t *b = makeButton(screen, 44, 40, C_BG, back);
    lv_obj_align(b, LV_ALIGN_TOP_LEFT, 2, 4);
    makeLabel(b, LV_SYMBOL_LEFT, &lv_font_montserrat_16, C_TEXT, LV_ALIGN_CENTER, 0, 0);
    makeLabel(screen, title, &lv_font_montserrat_16, C_TEXT, LV_ALIGN_TOP_LEFT, 48, 15);
}

// Battery read-out in the top right corner; tapping it opens Settings.
lv_obj_t *makeBattery(lv_obj_t *screen) {
    lv_obj_t *b = makeButton(screen, 80, 44, C_BG, onSettings);
    lv_obj_align(b, LV_ALIGN_TOP_RIGHT, -4, 2);
    return makeLabel(b, "--", &lv_font_montserrat_14, C_TEXT, LV_ALIGN_RIGHT_MID, -10, 0);
}

lv_obj_t *makeRow(lv_obj_t *screen, const char *key, int y) {
    makeLabel(screen, key, &lv_font_montserrat_14, C_MUTED, LV_ALIGN_TOP_LEFT, 14, y);
    return makeLabel(screen, "--", &lv_font_montserrat_14, C_TEXT, LV_ALIGN_TOP_RIGHT, -14, y);
}

// ── Settings ──────────────────────────────────────────────────────────────
void showSettings() {
    lv_label_set_text_fmt(setOff, "%u s", cfg.screenOffS);
    lv_label_set_text_fmt(setBright, "%u%%", cfg.brightnessPct);
    lv_label_set_text(setVib, cfg.vibration ? "On" : "Off");
}

void settingsChanged() {
    hooks.saveSettings(cfg);
    hooks.haptic();
    showSettings();
}

void onScreenOff(lv_event_t *) {
    cfg.screenOffS = cfg.screenOffS == 10 ? 30 : cfg.screenOffS == 30 ? 60 : 10;
    settingsChanged();
}

void onBrightness(lv_event_t *) {
    cfg.brightnessPct = cfg.brightnessPct == 30 ? 60 : cfg.brightnessPct == 60 ? 100 : 30;
    hooks.setBacklight(cfg.brightnessPct);
    settingsChanged();
}

void onVibration(lv_event_t *) {
    cfg.vibration = !cfg.vibration;
    settingsChanged();
}

lv_obj_t *makeSetting(const char *name, int y, lv_event_cb_t cb) {
    lv_obj_t *b = makeButton(scrSettings, 212, 52, C_CARD, cb);
    lv_obj_set_style_radius(b, 14, 0);
    lv_obj_align(b, LV_ALIGN_TOP_MID, 0, y);
    makeLabel(b, name, &lv_font_montserrat_14, C_TEXT, LV_ALIGN_LEFT_MID, 14, 0);
    return makeLabel(b, "", &lv_font_montserrat_14, C_ACCENT, LV_ALIGN_RIGHT_MID, -14, 0);
}

// ── Screens ───────────────────────────────────────────────────────────────
void buildSearch() {
    scrSearch = makeScreen();
    makeLabel(scrSearch, "No link", &lv_font_montserrat_14, C_MUTED, LV_ALIGN_TOP_LEFT, 14, 16);
    searchBatt = makeBattery(scrSearch);

    lv_obj_t *spin = lv_spinner_create(scrSearch, 2000, 60);
    lv_obj_set_size(spin, 72, 72);
    lv_obj_align(spin, LV_ALIGN_TOP_MID, 0, 52);
    lv_obj_set_style_arc_width(spin, 4, LV_PART_MAIN);
    lv_obj_set_style_arc_width(spin, 4, LV_PART_INDICATOR);
    lv_obj_set_style_arc_color(spin, lv_color_hex(C_CARD), LV_PART_MAIN);
    lv_obj_set_style_arc_color(spin, lv_color_hex(C_ACCENT), LV_PART_INDICATOR);

    makeLabel(scrSearch, "Looking for a gateway", &lv_font_montserrat_16, C_TEXT,
              LV_ALIGN_TOP_MID, 0, 144);
    searchHint = makeLabel(scrSearch, "", &lv_font_montserrat_12, C_MUTED,
                           LV_ALIGN_TOP_MID, 0, 170);
    makeLabel(scrSearch, "869.525 MHz " LV_SYMBOL_BULLET " SF7", &lv_font_montserrat_12,
              C_MUTED, LV_ALIGN_BOTTOM_MID, 0, -12);
}

void buildFace() {
    scrFace = makeScreen();
    faceLink = makeLabel(scrFace, "", &lv_font_montserrat_14, C_GOOD, LV_ALIGN_TOP_LEFT, 14, 16);
    faceBatt = makeBattery(scrFace);
    faceTime = makeLabel(scrFace, "--:--", &lv_font_montserrat_48, C_TEXT, LV_ALIGN_CENTER, 0, -18);
    faceDate = makeLabel(scrFace, "", &lv_font_montserrat_14, C_MUTED, LV_ALIGN_CENTER, 0, 24);

    lv_obj_t *pill = makeButton(scrFace, 212, 48, C_CARD, onSignal);
    lv_obj_align(pill, LV_ALIGN_BOTTOM_MID, 0, -12);
    faceGw = makeLabel(pill, "", &lv_font_montserrat_14, C_TEXT, LV_ALIGN_LEFT_MID, 18, 0);
    faceRssi = makeLabel(pill, "", &lv_font_montserrat_14, C_GOOD, LV_ALIGN_RIGHT_MID, -18, 0);
}

void buildSignal() {
    scrSignal = makeScreen();
    makeHeader(scrSignal, "Signal", onHome);
    sigRssi = makeLabel(scrSignal, "--", &lv_font_montserrat_36, C_GOOD, LV_ALIGN_TOP_LEFT, 14, 48);
    sigUnit = makeLabel(scrSignal, "dBm", &lv_font_montserrat_14, C_MUTED, LV_ALIGN_TOP_LEFT, 90, 66);
    sigQuality = makeLabel(scrSignal, "", &lv_font_montserrat_16, C_GOOD, LV_ALIGN_TOP_RIGHT, -14, 62);
    sigSnr    = makeRow(scrSignal, "SNR", 98);
    sigSource = makeRow(scrSignal, "Time source", 120);
    sigAge    = makeRow(scrSignal, "Last beacon", 142);
    lv_obj_t *b = makeTextButton(scrSignal, "Join network", 212, C_ACCENT, 0x001018, onSignalButton);
    lv_obj_align(b, LV_ALIGN_BOTTOM_MID, 0, -12);
    sigButton = lv_obj_get_child(b, 0);
}

void buildJoin() {
    scrJoin = makeScreen();
    makeHeader(scrJoin, "Join EuroMesh?", onSignal);

    lv_obj_t *what = makeLabel(scrJoin, "Your watch will send battery and temperature every 30 s.",
                               &lv_font_montserrat_14, C_TEXT, LV_ALIGN_TOP_LEFT, 14, 60);
    lv_obj_set_width(what, 212);
    lv_label_set_long_mode(what, LV_LABEL_LONG_WRAP);
    lv_obj_t *warn = makeLabel(scrJoin, "Anyone in radio range can read it.",
                               &lv_font_montserrat_14, C_WARN, LV_ALIGN_TOP_LEFT, 14, 118);
    lv_obj_set_width(warn, 212);
    lv_label_set_long_mode(warn, LV_LABEL_LONG_WRAP);

    lv_obj_t *no = makeTextButton(scrJoin, "Not now", 102, C_BUTTON, C_TEXT, onSignal);
    lv_obj_align(no, LV_ALIGN_BOTTOM_LEFT, 14, -12);
    lv_obj_t *yes = makeTextButton(scrJoin, "Join", 102, C_ACCENT, 0x001018, onJoin);
    lv_obj_align(yes, LV_ALIGN_BOTTOM_RIGHT, -14, -12);
}

void buildNode() {
    scrNode = makeScreen();
    makeHeader(scrNode, "My node", onHome);
    nodeState = makeLabel(scrNode, "Joined", &lv_font_montserrat_22, C_GOOD, LV_ALIGN_TOP_LEFT, 14, 56);
    nodeNext = makeRow(scrNode, "Next send", 96);
    nodeSent = makeRow(scrNode, "Packets sent", 118);
    nodeId   = makeRow(scrNode, "Node ID", 140);
    lv_obj_t *b = makeTextButton(scrNode, "Leave network", 212, C_BUTTON, C_TEXT, onLeave);
    lv_obj_align(b, LV_ALIGN_BOTTOM_MID, 0, -12);
}

void buildSettings() {
    scrSettings = makeScreen();
    makeHeader(scrSettings, "Settings", onHome);
    setOff    = makeSetting("Screen off", 52, onScreenOff);
    setBright = makeSetting("Brightness", 110, onBrightness);
    setVib    = makeSetting("Vibration", 168, onVibration);
    showSettings();
}

}  // namespace

// ── Public API ────────────────────────────────────────────────────────────
void uiBegin(Adafruit_ST7789 &tft, const UiHooks &h, const UiSettings &settings) {
    display = &tft;
    hooks   = h;
    cfg     = settings;

    lv_init();
    lv_disp_draw_buf_init(&drawBuf, pixels, nullptr, SCREEN * BUF_LINES);

    lv_disp_drv_init(&dispDrv);
    dispDrv.hor_res  = SCREEN;
    dispDrv.ver_res  = SCREEN;
    dispDrv.flush_cb = flush;
    dispDrv.draw_buf = &drawBuf;
    lv_disp_drv_register(&dispDrv);

    lv_indev_drv_init(&indevDrv);
    indevDrv.type    = LV_INDEV_TYPE_POINTER;
    indevDrv.read_cb = readInput;
    lv_indev_drv_register(&indevDrv);

    buildSearch();
    buildFace();
    buildSignal();
    buildJoin();
    buildNode();
    buildSettings();

    lv_scr_load(scrSearch);
    hooks.setBacklight(cfg.brightnessPct);
}

void uiUpdate(const UiModel &m) {
    model = m;
    char buf[32];

    if (lv_scr_act() == scrSearch && m.beaconSeen) lv_scr_load(scrFace);

    // Battery
    if (m.batteryPct < 0) snprintf(buf, sizeof(buf), "--");
    else snprintf(buf, sizeof(buf), "%s%d%%", m.charging ? LV_SYMBOL_CHARGE " " : "", m.batteryPct);
    uint32_t battColor = (m.batteryPct >= 0 && m.batteryPct <= 15 && !m.charging) ? C_BAD : C_TEXT;
    lv_label_set_text(faceBatt, buf);
    lv_label_set_text(searchBatt, buf);
    setColor(faceBatt, battColor);
    setColor(searchBatt, battColor);
    lv_label_set_text(searchHint, m.radioAsleep ? "Radio off: battery too low"
                                                : "Time appears once one is heard");

    // Watch face
    if (m.radioAsleep)  { lv_label_set_text(faceLink, "Radio off");           setColor(faceLink, C_BAD); }
    else if (m.linked)  { lv_label_set_text(faceLink, LV_SYMBOL_OK " Linked"); setColor(faceLink, C_GOOD); }
    else                { lv_label_set_text(faceLink, "No link");             setColor(faceLink, C_MUTED); }

    if (m.utc > 0) {
        struct tm t;
        gmtime_r(&m.utc, &t);
        strftime(buf, sizeof(buf), "%H:%M", &t);
        lv_label_set_text(faceTime, buf);
        strftime(buf, sizeof(buf), "%a %d %b " LV_SYMBOL_BULLET " UTC", &t);
        lv_label_set_text(faceDate, buf);
    } else {
        lv_label_set_text(faceTime, "--:--");
        lv_label_set_text(faceDate, "No time yet");
    }

    // Signal
    uint32_t color = !m.linked ? C_MUTED
                   : m.rssi > -90.0f ? C_GOOD : m.rssi > -110.0f ? C_WARN : C_BAD;
    const char *quality = !m.linked ? "Lost"
                        : m.rssi > -90.0f ? "Strong" : m.rssi > -110.0f ? "Fair" : "Weak";

    lv_label_set_text_fmt(faceGw, "Gateway %04X", (unsigned)(m.gatewayId & 0xFFFFu));
    snprintf(buf, sizeof(buf), "%.0f dBm", m.rssi);
    lv_label_set_text(faceRssi, buf);
    setColor(faceRssi, color);

    snprintf(buf, sizeof(buf), "%.0f", m.rssi);
    lv_label_set_text(sigRssi, buf);
    lv_obj_align_to(sigUnit, sigRssi, LV_ALIGN_OUT_RIGHT_BOTTOM, 6, -6);
    lv_label_set_text(sigQuality, quality);
    setColor(sigRssi, color);
    setColor(sigQuality, color);
    snprintf(buf, sizeof(buf), "%.1f dB", m.snr);
    lv_label_set_text(sigSnr, buf);
    if (m.stratum == 0)        lv_label_set_text(sigSource, "GPS");
    else if (m.stratum == 255) lv_label_set_text(sigSource, "Unknown");
    else lv_label_set_text_fmt(sigSource, "%u hop%s from GPS", m.stratum, m.stratum == 1 ? "" : "s");
    lv_label_set_text_fmt(sigAge, "%u s ago", (unsigned)m.beaconAgeS);
    lv_label_set_text(sigButton, m.joined ? "My node" : "Join network");

    // My node
    lv_label_set_text(nodeState, m.radioAsleep ? "Paused" : "Joined");
    setColor(nodeState, m.radioAsleep ? C_WARN : C_GOOD);
    if (m.radioAsleep) lv_label_set_text(nodeNext, "--");
    else lv_label_set_text_fmt(nodeNext, "in %u s", (unsigned)m.nextSendS);
    lv_label_set_text_fmt(nodeSent, "%u", (unsigned)m.sentCount);
    lv_label_set_text_fmt(nodeId, "%04X", (unsigned)(m.nodeId & 0xFFFFu));
}

void uiShowRadioError(int code) {
    lv_obj_t *s = makeScreen();
    makeLabel(s, "LoRa init failed", &lv_font_montserrat_22, C_BAD, LV_ALIGN_CENTER, 0, -16);
    lv_obj_t *l = makeLabel(s, "", &lv_font_montserrat_14, C_MUTED, LV_ALIGN_CENTER, 0, 18);
    lv_label_set_text_fmt(l, "Error code %d", code);
    lv_obj_align(l, LV_ALIGN_CENTER, 0, 18);
    lv_scr_load(s);
    failed = true;
}

void uiLoop() {
    if (!failed && screenOn && lv_disp_get_inactive_time(nullptr) > cfg.screenOffS * 1000UL) {
        screenOn = false;
        hooks.setBacklight(0);
        lv_scr_load(home());
    }
    lv_timer_handler();
}
