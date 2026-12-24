/*
 * EuroMeshNode — Beacon RX, registration and telemetry
 * Hardware : LILYGO T-Watch-S3  (ESP32-S3 + SX1262 LoRa + ST7789 LCD + AXP2101)
 *
 * What it does
 * ────────────
 * • Listens continuously for EuroMesh beacon frames from any gateway.
 * • Transmits nothing until the user taps JOIN.  It then registers with the
 *   strongest gateway (node_reg.h) and, while registered, sends telemetry as
 *   a broadcast DATA frame every TX_INTERVAL_S seconds.
 * • Encrypted chat (read, canned replies) and remote commands (node_app.h).
 *   The screens are in ui.cpp.  The chat key is set over USB serial:
 *   "KEY <64 hex>", "KEYCLEAR", "KEYID".
 *
 * Radio parameters — must match EuroMeshGateway exactly:
 *   869.525 MHz · SF7 · BW 125 kHz · CR 4/5 · 8-symbol preamble
 *   Non-inverted IQ · CRC on · Sync word 0x12 (private LoRa network)
 *
 * SPI buses (separate hardware peripherals, no conflict):
 *   Display  →  SPI   (FSPI / SPI2 hw)   SCK=18 MOSI=13 CS=12
 *   LoRa     →  loraSPI (HSPI / SPI3 hw) SCK=3  MISO=4  MOSI=1  CS=5
 */

#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <WiFi.h>
#include <time.h>
#include <RadioLib.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <XPowersLib.h>
#include <Preferences.h>
#include <esp_system.h>

#include "emesh_airtime.h"
#include "emesh_frame.h"
#include "emesh_node_caps.h"
#include "emesh_packet_types.h"
#include "emesh_telemetry.h"
#include "node_app.h"
#include "node_reg.h"
#include "ui.h"

// ── Display pins ──────────────────────────────────────────────────────────
#define TFT_SCLK   18
#define TFT_MOSI   13
#define TFT_CS     12
#define TFT_DC     38
#define TFT_BL     45

// ── PMU (AXP2101) I2C ─────────────────────────────────────────────────────
#define PMU_SDA    10
#define PMU_SCL    11

// ── Touch/Haptic I2C (CST816 + DRV2605) ──────────────────────────────────
#define TOUCH_SDA  39
#define TOUCH_SCL  40
#define TOUCH_INT  16

// ── SX1262 LoRa pins ──────────────────────────────────────────────────────
static constexpr int LORA_SCK  = 3;
static constexpr int LORA_MISO = 4;
static constexpr int LORA_MOSI = 1;
static constexpr int LORA_NSS  = 5;
static constexpr int LORA_RST  = 8;
static constexpr int LORA_DIO1 = 9;
static constexpr int LORA_BUSY = 7;
static constexpr uint8_t TOUCH_I2C_ADDR = 0x38; // FT6336U (T-Watch-S3)
static constexpr uint8_t DRV2605_I2C_ADDR = 0x5A;

// ── Radio parameters ──────────────────────────────────────────────────────
static constexpr float    FREQ_MHZ      = 869.525f;
static constexpr float    BW_KHZ        = 125.0f;
static constexpr uint8_t  SF            = 7;
static constexpr uint8_t  CR            = 5;       // 4/5 → RadioLib value 5
static constexpr uint8_t  SYNC_WORD     = 0x12;    // private LoRa (non-LoRaWAN)
static constexpr uint16_t PREAMBLE_SYMS = 8;
static constexpr float    TCXO_V        = 3.0f;    // LilyGo SX1262 examples use 3.0V
static constexpr int8_t   TX_POWER_DBM  = 14;
static constexpr float    CURRENT_LIMIT_MA = 140.0f;

// ── TX behaviour ──────────────────────────────────────────────────────────
// Send telemetry this often while registered (seconds).  The SET_INTERVAL
// command changes it until the next reboot.
static constexpr uint32_t TX_INTERVAL_S = 30U;

// ── Beacon payload (EuroMeshGateway/src/beacon_packet.h) ──────────────────
#define BEACON_PAYLOAD_MIN      16U
#define BEACON_PAYLOAD_FULL     24U
#define BEACON_SYNC_UTC_VALID   0x01U
#define BEACON_NET_REG_OPEN     0x01U
#define BEACON_TELEM_UPTIME     0x08U

static constexpr uint8_t BL_CHANNEL = 0;   // backlight PWM

// ── Hardware objects ──────────────────────────────────────────────────────
SPIClass         loraSPI(HSPI);
SX1262           radio = new Module(LORA_NSS, LORA_DIO1, LORA_RST, LORA_BUSY, loraSPI);
Adafruit_ST7789  tft(&SPI, TFT_CS, TFT_DC, /*rst=*/-1);
XPowersAXP2101   pmu;
Preferences      uiPrefs;          // namespace "euromesh": screen settings
TwoWire          touchWire = TwoWire(1);
bool             pmuOk = false;

// ── Node identity (derived from ESP32-S3 eFuse MAC) ───────────────────────
static uint32_t NODE_ID = 0;

// ── Radio state ───────────────────────────────────────────────────────────
enum class RadioMode { RX, TX, SLEEP };
static RadioMode radioMode = RadioMode::RX;

// ── State ─────────────────────────────────────────────────────────────────
static uint32_t lastBeaconMs  = 0;
static uint32_t lastTxMs      = 0;
static bool     beaconSeen    = false;
static uint64_t utcBaseMs     = 0;   // UTC epoch ms at last beacon sync
static uint32_t milliBase     = 0;   // millis() at last beacon sync
static uint16_t txSeq         = 0;   // shared by all frames we send
static uint16_t telemSeq      = 0;   // seq of the last telemetry frame
static uint32_t txCount       = 0;
static uint16_t rxSeq         = 0;  // seq of last received beacon
static uint8_t  lowBattHits   = 0;  // debounce for low-battery sleep
static node_reg_t     reg;             // TX stays locked until JOIN
static emesh_bucket_t airtime;         // duty-cycle budget, all TX
static uint32_t txIntervalS   = TX_INTERVAL_S;
static node_app_t  app;
static Preferences prefs;              // namespace "emesh"
static uint8_t  buzzLeft      = 0;
static uint32_t buzzNextMs    = 0;

static bool     vibrationOn   = true;
static bool     hapticOk      = false;
static bool     touchOk       = false;
static volatile bool txDoneFlag = false;

struct TouchPoint {
    bool     pressed;
    uint16_t x;
    uint16_t y;
};

struct BeaconInfo {
    uint32_t src_id;
    float    rssi, snr;
    uint8_t  stratum;
    uint64_t utc_ms;
    bool     reg_open, has_telem;
    int8_t   tx_power;
    uint8_t  node_count;
    uint32_t uptime_s;
};
static BeaconInfo last = {};

// Every sender heard, so the watch can list what is in range.
struct Heard {
    uint32_t id;
    float    rssi, snr;
    uint8_t  stratum;
    uint32_t atMs;
};
static Heard heard[UI_MAX_GATEWAYS];
static int   heardCount = 0;

static void rememberSender(const BeaconInfo &b) {
    int slot = 0;
    while (slot < heardCount && heard[slot].id != b.src_id) slot++;
    if (slot == heardCount) {
        if (heardCount < UI_MAX_GATEWAYS) {
            heardCount++;
        } else {                        // full: replace the longest silent one
            uint32_t now = millis();
            slot = 0;
            for (int i = 1; i < heardCount; i++)
                if (now - heard[i].atMs > now - heard[slot].atMs) slot = i;
        }
    }
    heard[slot] = {b.src_id, b.rssi, b.snr, b.stratum, (uint32_t)millis()};
}

static void publishUi();


// ── Little-endian read helpers ────────────────────────────────────────────
static inline uint32_t u32le(const uint8_t *b) {
    return (uint32_t)b[0] | ((uint32_t)b[1]<<8)
         | ((uint32_t)b[2]<<16) | ((uint32_t)b[3]<<24);
}
static inline uint64_t u64le(const uint8_t *b) {
    return (uint64_t)b[0]        | ((uint64_t)b[1]<<8)
         | ((uint64_t)b[2]<<16)  | ((uint64_t)b[3]<<24)
         | ((uint64_t)b[4]<<32)  | ((uint64_t)b[5]<<40)
         | ((uint64_t)b[6]<<48)  | ((uint64_t)b[7]<<56);
}

static bool i2cPing(TwoWire &bus, uint8_t addr) {
    bus.beginTransmission(addr);
    return bus.endTransmission() == 0;
}

static bool i2cReadReg(TwoWire &bus, uint8_t addr, uint8_t reg, uint8_t *dst, uint8_t len) {
    bus.beginTransmission(addr);
    bus.write(reg);
    if (bus.endTransmission(false) != 0) return false;
    uint8_t n = bus.requestFrom((int)addr, (int)len);
    if (n != len) return false;
    for (uint8_t i = 0; i < len; ++i) dst[i] = bus.read();
    return true;
}

static bool i2cWriteReg(TwoWire &bus, uint8_t addr, uint8_t reg, uint8_t value) {
    bus.beginTransmission(addr);
    bus.write(reg);
    bus.write(value);
    return bus.endTransmission() == 0;
}

static bool initDrv2605() {
    // DRV2605: internal trigger mode + 1-click waveform sequence.
    // Register map:
    // 0x01 MODE, 0x02 RTP_INPUT, 0x03 LIB_SEL, 0x04.. WAVESEQ, 0x0C GO.
    bool ok = true;
    ok &= i2cWriteReg(Wire, DRV2605_I2C_ADDR, 0x01, 0x00); // MODE: internal trigger
    ok &= i2cWriteReg(Wire, DRV2605_I2C_ADDR, 0x02, 0x00); // RTP_INPUT: unused
    ok &= i2cWriteReg(Wire, DRV2605_I2C_ADDR, 0x03, 0x01); // LIB_SEL: library 1
    ok &= i2cWriteReg(Wire, DRV2605_I2C_ADDR, 0x1A, 0xB6); // FEEDBACK: ERM defaults
    ok &= i2cWriteReg(Wire, DRV2605_I2C_ADDR, 0x04, 0x47); // Waveform slot #1
    ok &= i2cWriteReg(Wire, DRV2605_I2C_ADDR, 0x05, 0x00); // End of sequence
    return ok;
}

static void hapticPulse() {
    if (!hapticOk || !vibrationOn) return;
    // GO register: 1 starts playback of configured waveform.
    i2cWriteReg(Wire, DRV2605_I2C_ADDR, 0x0C, 0x01);
}

static TouchPoint readTouchPoint() {
    // CST816: reg 0x02 = number of touch points, 0x03..0x06 = XH, XL, YH, YL
    uint8_t pcount = 0;
    if (!i2cReadReg(touchWire, TOUCH_I2C_ADDR, 0x02, &pcount, 1) || pcount == 0) {
        return {false, 0, 0};
    }

    uint8_t xy[4];
    if (!i2cReadReg(touchWire, TOUCH_I2C_ADDR, 0x03, xy, 4)) {
        return {false, 0, 0};
    }

    uint16_t x = ((uint16_t)(xy[0] & 0x0F) << 8) | xy[1];
    uint16_t y = ((uint16_t)(xy[2] & 0x0F) << 8) | xy[3];

    // Display rotation is 2, so mirror touch coordinates.
    if (x < 240 && y < 240) {
        x = 239 - x;
        y = 239 - y;
    }

    return {true, x, y};
}

static bool waitRadioReady(uint32_t timeoutMs);
static void setTxDoneFlag(void);

static bool startReceiveSafe() {
    if (!waitRadioReady(50)) {
        Serial.println("[Radio] BUSY timeout before startReceive");
        return false;
    }
    // Ensure we re-enter RX from a clean state.
    (void)radio.standby();
    (void)radio.clearIrqFlags(RADIOLIB_SX126X_IRQ_ALL);
    radio.invertIQ(false);  // keep gateway-matching IQ mode
    int16_t err = radio.startReceive();
    if (err != RADIOLIB_ERR_NONE) {
        Serial.printf("[Radio] startReceive() failed: %d\n", err);
        return false;
    }
    radioMode = RadioMode::RX;
    return true;
}

static inline bool rxPacketPending() {
    // SPI-poll radio IRQ flags instead of relying on GPIO edge timing.
    int16_t rxDone = radio.checkIrq(RADIOLIB_IRQ_RX_DONE);
    return rxDone == 1;
}

static bool waitRadioReady(uint32_t timeoutMs) {
    uint32_t start = millis();
    while (digitalRead(LORA_BUSY) == HIGH) {
        if ((millis() - start) > timeoutMs) return false;
        delay(1);
    }
    return true;
}

static void setTxDoneFlag(void) {
    txDoneFlag = true;
}

static bool recoverRadio(const char *reason) {
    Serial.printf("[Radio] Recovering (%s)\n", reason);

    int16_t err = radio.reset();
    if (err != RADIOLIB_ERR_NONE) {
        Serial.printf("[Radio] reset() failed: %d\n", err);
        return false;
    }

    err = radio.begin(FREQ_MHZ, BW_KHZ, SF, CR, SYNC_WORD,
                      TX_POWER_DBM, PREAMBLE_SYMS, TCXO_V);
    if (err != RADIOLIB_ERR_NONE) {
        Serial.printf("[Radio] re-begin failed: %d\n", err);
        return false;
    }

    radio.invertIQ(false);
    return startReceiveSafe();
}

// ── Transmit one frame, then return to RX ─────────────────────────────────
// The only place that keys the radio.  SUBSCRIPTION always goes out but is
// charged to the airtime budget; everything else needs budget.
static bool sendFrame(const uint8_t *frame, uint8_t total) {
    if (radioMode == RadioMode::SLEEP) return false;

    uint32_t us = emesh_airtime_us(total);
    if (frame[0] == EMESH_PACKET_TYPE_SUBSCRIPTION) {
        emesh_bucket_charge(&airtime, us, millis());
    } else if (!emesh_bucket_try(&airtime, us, millis())) {
        Serial.println("[TX] airtime budget exhausted — not sent");
        return false;
    }

    // ── Stop RX, transmit, restart RX ──────────────────────────────────
    radioMode = RadioMode::TX;
    int16_t err = RADIOLIB_ERR_NONE;
    if (!waitRadioReady(80)) {
        err = RADIOLIB_ERR_SPI_CMD_TIMEOUT;
    } else {
        txDoneFlag = false;
        err = radio.startTransmit(frame, total);
        if (err == RADIOLIB_ERR_NONE) {
            // Give enough margin over ToA for callback/IRQ latency.
            uint32_t txTimeoutMs = (uint32_t)((radio.getTimeOnAir(total) * 3UL) / 1000UL) + 80UL;
            uint32_t t0 = millis();
            while (!txDoneFlag && (millis() - t0) < txTimeoutMs) {
                delay(1);
            }
            if (!txDoneFlag) {
                err = RADIOLIB_ERR_TX_TIMEOUT;
            }
            int16_t fin = radio.finishTransmit();
            if (err == RADIOLIB_ERR_NONE && fin != RADIOLIB_ERR_NONE) {
                err = fin;
            }
        }
    }

    if (err != RADIOLIB_ERR_NONE) {
        Serial.printf("[TX] ERROR %d\n", err);
        (void)recoverRadio("TX error");
        return false;
    }

    delay(2); // let SX1262 settle between TX and RX mode switches
    // Re-enter continuous RX after successful TX
    if (!startReceiveSafe()) {
        (void)recoverRadio("startReceive after TX");
    }
    return true;
}

static void readSensors(emesh_telemetry_t &t) {
    if (pmuOk) {
        t.batt_mv  = (uint16_t)pmu.getBattVoltage();  // already in mV
        t.flags   |= EMESH_TELEM_FLAG_BATT;
        if (pmu.isCharging()) t.flags |= EMESH_TELEM_FLAG_CHARGING;
    }

    // ESP32-S3 internal die temperature (rough; ~10-30°C above ambient)
    float die_c = temperatureRead();
    if (!isnan(die_c)) {
        t.temp_cdeg  = (int16_t)(die_c * 100.0f);
        t.flags     |= EMESH_TELEM_FLAG_TEMP;
    }
}

// ── Build and transmit a telemetry DATA frame ─────────────────────────────
static void sendTelemetryPacket() {
    // ── Read sensors ────────────────────────────────────────────────────
    emesh_telemetry_t t = {};

    readSensors(t);

    // ── Header + 5-byte telemetry payload ────────────────────────────
    uint8_t frame[EMESH_FRAME_HEADER_SIZE + EMESH_TELEM_PAYLOAD_SIZE];
    emesh_frame_header_t hdr = {};
    hdr.type    = EMESH_PACKET_TYPE_DATA;
    hdr.flags   = EMESH_FRAME_FLAG_BROADCAST;
    hdr.ttl     = EMESH_FRAME_DEFAULT_TTL;
    hdr.src_id  = NODE_ID;
    hdr.dest_id = EMESH_DEST_BROADCAST;
    hdr.seq     = ++txSeq;
    hdr.op      = EMESH_OP_TELEMETRY_NODE;
    hdr.length  = EMESH_TELEM_PAYLOAD_SIZE;
    emesh_frame_encode_header(&hdr, frame);
    emesh_telemetry_encode(&t, frame + EMESH_FRAME_HEADER_SIZE);

    lastTxMs = millis();
    if (sendFrame(frame, (uint8_t)sizeof(frame))) {
        telemSeq = hdr.seq;
        txCount++;
        Serial.printf("[TX] TELEMETRY src=0x%08X  seq=%u"
                      "  batt=%u mV  temp=%.2f C\n",
                      (unsigned)NODE_ID, telemSeq,
                      t.batt_mv, (double)t.temp_cdeg / 100.0);
    }
}

// True if a frame of len bytes starting now stays clear of the beacon window.
static bool clearOfBeacons(uint8_t len) {
    if (utcBaseMs == 0) return true;           // no valid UTC: no restriction
    uint64_t utc = utcBaseMs + (uint64_t)(uint32_t)(millis() - milliBase);
    return emesh_phase_ok(utc, emesh_airtime_us(len));
}

// ── Chat and command glue (node_app.h) ────────────────────────────────────
static uint64_t utcNowMs() {
    if (utcBaseMs == 0) return 0;
    return utcBaseMs + (uint64_t)(uint32_t)(millis() - milliBase);
}

static bool appSend(void *, const uint8_t *frame, uint8_t len, bool reply) {
    if (reply) {
        delay(40);                       // let the other radio get back to RX
    } else if (node_reg_busy(&reg) || !clearOfBeacons(len)) {
        return false;
    }
    return sendFrame(frame, len);
}
static bool appCanTx(void *) {
    return node_reg_is_registered(&reg) && radioMode != RadioMode::SLEEP;
}
static uint64_t appUtcMs(void *)   { return utcNowMs(); }
static uint32_t appRandom(void *)  { return esp_random(); }
static uint16_t appNextSeq(void *) { return ++txSeq; }
static bool appNvsGet(void *, const char *name, uint32_t *v) {
    if (!prefs.isKey(name)) return false;
    *v = prefs.getUInt(name, 0);
    return true;
}
static bool appNvsPut(void *, const char *name, uint32_t v) {
    return prefs.putUInt(name, v) == sizeof(v);
}
static void appBuzz(void *) {
    buzzLeft   = 5;
    buzzNextMs = millis();
}
static void appSetInterval(void *, uint16_t seconds) {
    txIntervalS = seconds;
    Serial.printf("[CMD] telemetry interval %u s\n", (unsigned)seconds);
}
static void appGetStatus(void *, emesh_telemetry_t *t, uint32_t *uptime_s) {
    readSensors(*t);
    *uptime_s = millis() / 1000u;
}

static const node_app_ops_t APP_OPS = {
    appSend, appCanTx, appUtcMs, appRandom, appNextSeq, appNvsGet, appNvsPut,
    appBuzz, appSetInterval, appGetStatus
};

// ── Key over USB serial.  The key itself is never echoed. ─────────────────
static void handleSerialLine(const char *line) {
    uint8_t key[32];

    if (strncmp(line, "KEY ", 4) == 0) {
        if (!emesh_key_parse_hex(line + 4, key)) {
            Serial.println("[KEY] rejected: need 64 hex characters");
        } else if (prefs.putBytes("key", key, sizeof(key)) != sizeof(key)) {
            Serial.println("[KEY] NVS write failed");
        } else {
            node_app_set_key(&app, key);
            Serial.println("[KEY] stored");
        }
    } else if (strcmp(line, "KEYCLEAR") == 0) {
        prefs.remove("key");
        node_app_set_key(&app, nullptr);
        Serial.println("[KEY] cleared");
    } else if (strcmp(line, "KEYID") == 0) {
        if (!app.have_key) {
            Serial.println("[KEY] none");
        } else {
            uint8_t id[4];
            emesh_key_fingerprint(app.key, id);
            Serial.printf("[KEY] id %02x%02x%02x%02x\n",
                          id[0], id[1], id[2], id[3]);
        }
    } else {
        return;
    }
    memset(key, 0, sizeof(key));
}

static void pollSerial() {
    static char    line[81];
    static uint8_t n = 0;
    static bool    overflow = false;

    while (Serial.available() > 0) {
        int c = Serial.read();
        if (c == '\r' || c == '\n') {
            line[n] = '\0';
            if (!overflow && n > 0) handleSerialLine(line);
            memset(line, 0, sizeof(line));
            n = 0;
            overflow = false;
        } else if (n < sizeof(line) - 1) {
            line[n++] = (char)c;
        } else {
            overflow = true;
        }
    }
}

// ── Received beacon ───────────────────────────────────────────────────────
static void handleBeacon(const emesh_frame_header_t &hdr, const uint8_t *p,
                         float rssi, float snr) {
    if (hdr.length < BEACON_PAYLOAD_MIN || p[0] != EMESH_PACKET_TYPE_BEACON) {
        Serial.printf("[RX] malformed beacon (length=%u) — ignored\n", hdr.length);
        return;
    }

    BeaconInfo b = {};
    b.src_id   = hdr.src_id;
    b.rssi     = rssi;
    b.snr      = snr;
    b.utc_ms   = (p[1] & BEACON_SYNC_UTC_VALID) ? u64le(p + 2) : 0ULL;
    b.stratum  = p[14];
    b.reg_open = (p[15] & BEACON_NET_REG_OPEN) != 0u;
    rxSeq      = hdr.seq;

    bool hasUptime = false;
    if (hdr.length >= BEACON_PAYLOAD_FULL) {
        b.has_telem  = true;
        b.tx_power   = (int8_t)p[17];
        b.node_count = p[19];
        b.uptime_s   = u32le(p + 20);
        hasUptime    = (p[16] & BEACON_TELEM_UPTIME) != 0u;
    }

    last         = b;
    rememberSender(b);
    lastBeaconMs = millis();
    beaconSeen   = true;
    if (b.utc_ms > 0) {
        utcBaseMs = b.utc_ms;
        milliBase = lastBeaconMs;
    }

    float clamped = rssi < -127.0f ? -127.0f : rssi > 127.0f ? 127.0f : rssi;
    node_reg_on_beacon(&reg, b.src_id, (int8_t)clamped, b.stratum, b.reg_open,
                       b.uptime_s, hasUptime, lastBeaconMs, esp_random());

    Serial.printf("[BEACON] src=0x%08X  rssi=%.1fdBm  snr=%.1fdB"
                  "  stratum=%u  reg=%s\n",
                  (unsigned)b.src_id, rssi, snr, b.stratum,
                  b.reg_open ? "open" : "closed");
    if (b.has_telem)
        Serial.printf("         txPwr=%ddBm  nodes=%u  uptime=%us\n",
                      (int)b.tx_power, b.node_count, (unsigned)b.uptime_s);

    publishUi();
}

// ── Received registration response ────────────────────────────────────────
static void handleRegResponse(const emesh_frame_header_t &hdr,
                              const uint8_t *payload) {
    bool wasJoined = node_reg_is_registered(&reg);
    node_reg_event_t ev = node_reg_on_response(&reg, &hdr, payload, hdr.length,
                                               millis());
    if (ev == NODE_REG_EV_JOINED) {
        Serial.printf("[REG] Registered with 0x%08X\n", (unsigned)hdr.src_id);
        if (!wasJoined) {
            lastTxMs = millis();  // start the telemetry interval from here
            hapticPulse();
        }
        publishUi();
    } else if (ev == NODE_REG_EV_REFUSED) {
        Serial.printf("[REG] Refused by 0x%08X (status %u)\n",
                      (unsigned)hdr.src_id, payload[1]);
        publishUi();
    }
}

// ── Process a received packet ─────────────────────────────────────────────
static void handlePacket() {
    size_t  len = radio.getPacketLength();
    if (len == 0 || len > 255) {
        Serial.printf("[RX] bad len=%u\n", (unsigned)len);
        return;
    }

    uint8_t buf[255];
    int16_t err  = radio.readData(buf, len);
    float   rssi = radio.getRSSI();
    float   snr  = radio.getSNR();

    if (err == RADIOLIB_ERR_CRC_MISMATCH) {
        Serial.printf("[RX] CRC error  len=%u  rssi=%.1fdBm\n", (unsigned)len, rssi);
        return;
    }
    if (err != RADIOLIB_ERR_NONE) {
        Serial.printf("[RX] readData err=%d  len=%u\n", err, (unsigned)len);
        return;
    }

    if (len < EMESH_FRAME_HEADER_SIZE) {
        Serial.printf("[RX] too short (%u) — ignored\n", (unsigned)len);
        return;
    }
    emesh_frame_header_t hdr;
    emesh_frame_decode_header(buf, &hdr);

    // Print raw frame summary for all received frames
    Serial.printf("[RX] len=%u  rssi=%.1fdBm  snr=%.1fdB  type=0x%02X  "
                  "src=0x%08X  flags=0x%02X\n",
                  (unsigned)len, rssi, snr, hdr.type,
                  (unsigned)hdr.src_id, hdr.flags);

    if (hdr.length > len - EMESH_FRAME_HEADER_SIZE) {
        Serial.printf("[RX] truncated (length=%u) — ignored\n", hdr.length);
        return;
    }

    const uint8_t *payload = buf + EMESH_FRAME_HEADER_SIZE;
    switch (hdr.type) {
    case EMESH_PACKET_TYPE_BEACON:
        handleBeacon(hdr, payload, rssi, snr);
        break;
    case EMESH_PACKET_TYPE_REG_RESPONSE:
        handleRegResponse(hdr, payload);
        break;
    case EMESH_PACKET_TYPE_DATA:
        if (node_app_on_data(&app, &hdr, payload, millis())) {
            hapticPulse();
            publishUi();                // shows an unread count, keeps the screen
        }
        break;
    case EMESH_PACKET_TYPE_ACK:
        node_app_on_ack(&app, &hdr, payload);
        break;
    default:
        break;
    }
}

// ── UI hooks ──────────────────────────────────────────────────────────────
static bool hookReadTouch(uint16_t &x, uint16_t &y) {
    if (!touchOk) return false;
    TouchPoint tp = readTouchPoint();
    x = tp.x;
    y = tp.y;
    return tp.pressed;
}

static void hookBacklight(uint8_t pct) {
    ledcWrite(BL_CHANNEL, (uint32_t)pct * 255U / 100U);
}

static void hookSetJoined(bool joined) {
    if (joined) {
        node_reg_join(&reg, millis());
        Serial.println("[REG] Join tapped: waiting for a beacon.");
    } else {
        node_reg_init(&reg, NODE_ID);       // back to idle: never transmits
        Serial.println("[REG] Left the network");
    }
}

static bool hookReply(const char *text) {
    const node_app_msg_t *m = node_app_message(&app, 0);
    uint32_t dest = m != nullptr ? m->from : EMESH_DEST_BROADCAST;
    bool ok = node_app_send_text(&app, dest, text, millis());
    if (!ok) Serial.println("[CHAT] cannot send (not joined, no key or busy)");
    return ok;
}

static void hookSaveSettings(const UiSettings &s) {
    vibrationOn = s.vibration;
    uiPrefs.putUChar("off", s.screenOffS);
    uiPrefs.putUChar("bright", s.brightnessPct);
    uiPrefs.putBool("vib", s.vibration);
}

// ── Glue between the radio state and the UI ───────────────────────────────
static int  batteryPct = -1;
static bool charging   = false;

static const char *sendStatus() {
    switch (app.out) {
    case NODE_APP_OUT_SENDING:   return "Reply: sending";
    case NODE_APP_OUT_DELIVERED: return "Reply: delivered";
    case NODE_APP_OUT_SENT:      return "Reply: sent to all";
    case NODE_APP_OUT_FAILED:    return "Reply: failed";
    case NODE_APP_OUT_REJECTED:  return "Reply: rejected";
    default:                     return "";
    }
}

static void publishUi() {
    uint32_t now = millis();
    UiModel m = {};
    m.beaconSeen  = beaconSeen;
    m.radioAsleep = radioMode == RadioMode::SLEEP;

    for (int i = 0; i < heardCount; i++) {
        UiGateway g = {heard[i].id, heard[i].rssi, heard[i].snr, heard[i].stratum,
                       (now - heard[i].atMs) / 1000U};
        // Insertion sort: in range by signal, then quiet ones by age.
        int at = m.gatewayCount++;
        while (at > 0) {
            const UiGateway &o = m.gateways[at - 1];
            bool gIn = g.ageS < UI_IN_RANGE_S, oIn = o.ageS < UI_IN_RANGE_S;
            bool before = gIn != oIn ? gIn : gIn ? g.rssi > o.rssi : g.ageS < o.ageS;
            if (!before) break;
            m.gateways[at] = o;
            at--;
        }
        m.gateways[at] = g;
    }
    m.linked = m.gatewayCount > 0 && m.gateways[0].ageS < UI_IN_RANGE_S
               && !m.radioAsleep;
    m.utc         = utcBaseMs > 0 ? (time_t)((utcBaseMs + (now - milliBase)) / 1000ULL) : 0;
    m.batteryPct  = batteryPct;
    m.charging    = charging;
    m.joined      = reg.state != NODE_REG_IDLE;
    m.registered  = node_reg_is_registered(&reg);
    m.parentId    = reg.parent_id;
    m.haveKey     = app.have_key;
    m.received    = app.received;
    m.sendStatus  = sendStatus();
    for (unsigned i = 0; i < UI_MAX_MESSAGES; i++) {       // newest first
        const node_app_msg_t *msg = node_app_message(&app, i);
        if (msg == nullptr) break;
        m.messages[i] = {msg->from, msg->utc_s, msg->text};
        m.messageCount++;
    }
    uint32_t since = (now - lastTxMs) / 1000U;
    m.nextSendS   = since < txIntervalS ? txIntervalS - since : 0;
    m.sentCount   = txCount;
    m.nodeId      = NODE_ID;
    uiUpdate(m);
}

// ─────────────────────────────────────────────────────────────────────────

void setup() {
    Serial.begin(115200);
    Serial.setTxTimeoutMs(0);   // never stall when no serial monitor is attached
    delay(1500);

    // Node ID from ESP32-S3 eFuse MAC
    {
        uint64_t mac = ESP.getEfuseMac();
        NODE_ID = (uint32_t)(mac ^ (mac >> 32));
    }

    node_reg_init(&reg, NODE_ID);
    if (!prefs.begin("emesh", false)) {
        Serial.println("[NVS] unavailable: chat cannot send");
    }
    node_app_init(&app, NODE_ID, &APP_OPS, nullptr);
    {
        uint8_t key[32];
        if (prefs.getBytesLength("key") == sizeof(key) &&
            prefs.getBytes("key", key, sizeof(key)) == sizeof(key)) {
            node_app_set_key(&app, key);
        }
        memset(key, 0, sizeof(key));
    }
    emesh_bucket_init(&airtime, millis());
    // Random start, so a reboot does not repeat remembered sequence numbers.
    txSeq = (uint16_t)esp_random();

    // Backlight (PWM for the brightness setting; off until the UI starts)
    ledcSetup(BL_CHANNEL, 5000, 8);
    ledcAttachPin(TFT_BL, BL_CHANNEL);
    ledcWrite(BL_CHANNEL, 0);

    // Display (FSPI / SPI2)
    SPI.begin(TFT_SCLK, /*miso=*/-1, TFT_MOSI, TFT_CS);
    tft.init(240, 240);
    tft.setRotation(2);
    tft.setSPISpeed(40000000);
    tft.fillScreen(0x0000);

    // Disable WiFi and BT — not needed, saves ~80 mA
    WiFi.mode(WIFI_OFF);
    Serial.println("[Power] WiFi off");

    // PMU
    Wire.begin(PMU_SDA, PMU_SCL);
    pmuOk = pmu.begin(Wire, AXP2101_SLAVE_ADDRESS, PMU_SDA, PMU_SCL);
    Serial.printf("[PMU] AXP2101 %s\n", pmuOk ? "OK" : "not found");
    if (pmuOk) {
        // Match LilyGo PMU power rails required for stable LoRa TX on T-Watch-S3.
        pmu.setALDO3Voltage(3300);  // display/touch rail
        pmu.setALDO4Voltage(3300);  // LoRa rail
        pmu.enableALDO3();
        pmu.enableALDO4();
        pmu.setBLDO2Voltage(3300);  // DRV2605 enable rail
        pmu.enableBLDO2();
        delay(20);
        Serial.println("[PMU] Rails: ALDO3/ALDO4/BLDO2 enabled @3.3V");
    }

    // Touch + haptic share a dedicated I2C bus on T-Watch-S3
    pinMode(TOUCH_INT, INPUT_PULLUP);
    touchWire.begin(TOUCH_SDA, TOUCH_SCL, 400000U);
    touchOk = i2cPing(touchWire, TOUCH_I2C_ADDR);
    Serial.printf("[TOUCH] FT6336U %s @0x%02X on SDA=%d SCL=%d INT=%d\n",
                  touchOk ? "OK" : "not found",
                  TOUCH_I2C_ADDR, TOUCH_SDA, TOUCH_SCL, TOUCH_INT);
    hapticOk = initDrv2605();
    Serial.printf("[HAPTIC] DRV2605 %s (0x%02X)\n",
                  hapticOk ? "OK" : "init failed", DRV2605_I2C_ADDR);

    // UI (needs the PMU rails and the touch controller)
    uiPrefs.begin("euromesh", false);
    UiSettings settings;
    settings.screenOffS    = uiPrefs.getUChar("off", 10);
    settings.brightnessPct = uiPrefs.getUChar("bright", 60);
    settings.vibration     = uiPrefs.getBool("vib", true);
    vibrationOn = settings.vibration;
    uiBegin(tft, {hookReadTouch, hookBacklight, hapticPulse, hookSetJoined, hookReply,
                  hookSaveSettings},
            settings);
    uiLoop();

    // LoRa (HSPI / SPI3)
    loraSPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_NSS);
    pinMode(LORA_DIO1, INPUT);
    pinMode(LORA_BUSY, INPUT);

    Serial.print("[Radio] Init SX1262... ");
    int16_t err = radio.begin(FREQ_MHZ, BW_KHZ, SF, CR, SYNC_WORD,
                              TX_POWER_DBM, PREAMBLE_SYMS, TCXO_V);
    if (err != RADIOLIB_ERR_NONE) {
        Serial.printf("FAILED (code %d)\n", err);
        uiShowRadioError(err);
        while (true) { uiLoop(); delay(5); }
    }
    Serial.println("OK");
    // Match LilyGo reference examples for SX1262 stability on T-Watch-S3.
    err = radio.setTCXO(TCXO_V);
    if (err != RADIOLIB_ERR_NONE) {
        Serial.printf("[Radio] setTCXO(%.1fV) failed: %d\n", TCXO_V, err);
    }
    err = radio.setDio2AsRfSwitch();
    if (err != RADIOLIB_ERR_NONE) {
        Serial.printf("[Radio] setDio2AsRfSwitch failed: %d\n", err);
    }
    err = radio.setCurrentLimit(CURRENT_LIMIT_MA);
    if (err != RADIOLIB_ERR_NONE) {
        Serial.printf("[Radio] setCurrentLimit(%.0fmA) failed: %d\n", CURRENT_LIMIT_MA, err);
    }

    radio.setPacketSentAction(setTxDoneFlag);

    Serial.printf("[Node] ID=0x%08X\n", (unsigned)NODE_ID);
    Serial.printf("[Radio] %.3f MHz  SF%d  BW%.0f kHz  CR4/%d  SW=0x%02X\n",
                  FREQ_MHZ, SF, BW_KHZ, CR, SYNC_WORD);
    Serial.printf("[TX] Telemetry every %u s once registered\n", (unsigned)TX_INTERVAL_S);
    Serial.println("[TX] Locked on boot. Join from a gateway screen.");

    radio.invertIQ(false);  // non-inverted — matches gateway
    startReceiveSafe();

    publishUi();
    Serial.println("[EuroMeshNode] Running.");
}

// ── Periodic refresh timers ───────────────────────────────────────────────
static uint32_t lastPmuMs = 0;
static uint32_t lastUiMs  = 0;

void loop() {
    uint32_t now = millis();

    uiLoop();   // touch, drawing and screen timeout

    pollSerial();

    // ── BUZZ command: 5 pulses, 300 ms apart ────────────────────────────
    if (buzzLeft > 0 && (int32_t)(now - buzzNextMs) >= 0) {
        hapticPulse();
        buzzLeft--;
        buzzNextMs = now + 300u;
    }

    // ── PMU poll every 5 s ───────────────────────────────────────────────
    if (pmuOk && (lastPmuMs == 0 || now - lastPmuMs > 5000u)) {
        lastPmuMs  = now;
        batteryPct = pmu.getBatteryPercent();
        charging   = pmu.isCharging();

        // ── Low-battery radio power save ─────────────────────────────────
        float batV = pmu.getBattVoltage() / 1000.0f;
        if (batV > 2.0f && batV < 3.0f) {
            if (lowBattHits < 255) lowBattHits++;
        } else {
            lowBattHits = 0;
        }

        // Debounce low-battery protection to avoid false PMU reads that can
        // permanently park the radio after one good packet.
        if (lowBattHits >= 3 && radioMode != RadioMode::SLEEP) {
            radio.sleep();
            radioMode = RadioMode::SLEEP;
            Serial.printf("[Radio] Sleeping — battery critical (%.2fV)\n", batV);
        } else if (batV >= 3.1f && radioMode == RadioMode::SLEEP) {
            if (startReceiveSafe())
                Serial.printf("[Radio] Woke — battery recovered (%.2fV)\n", batV);
        }
    }

    // ── UI values refresh ────────────────────────────────────────────────
    if (now - lastUiMs >= 250u) {
        lastUiMs = now;
        publishUi();
    }

    // ── RX poll (no interrupt handler; poll DIO1 packet-ready line) ───────
    // Before any TX, so a waiting packet is not lost.
    if (radioMode == RadioMode::RX && rxPacketPending()) {
        handlePacket();
        // Always restart receive after reading (in case it didn't auto-restart)
        if (!startReceiveSafe()) {
            (void)recoverRadio("startReceive after RX");
        }
    }

    // ── Registration timers ───────────────────────────────────────────────
    {
        uint8_t frame[NODE_REG_FRAME_SIZE];
        bool wasJoined = node_reg_is_registered(&reg);
        uint8_t n = node_reg_poll(&reg, millis(), esp_random(), &txSeq, frame);
        if (n > 0 && sendFrame(frame, n)) {
            Serial.printf("[REG] SUBSCRIPTION to 0x%08X  try %u\n",
                          (unsigned)reg.target_id, reg.tries);
        }
        if (wasJoined && !node_reg_is_registered(&reg)) {
            Serial.println("[REG] Gateway lost — joining again");
        }
    }

    // ── Outgoing chat ────────────────────────────────────────────────────
    node_app_tick(&app, millis());

    // ── Periodic telemetry, only while registered ─────────────────────────
    // Held back while a registration answer is pending.
    if (node_reg_is_registered(&reg) && !node_reg_busy(&reg) &&
        radioMode != RadioMode::SLEEP &&
        (millis() - lastTxMs) >= txIntervalS * 1000u &&
        clearOfBeacons(EMESH_FRAME_HEADER_SIZE + EMESH_TELEM_PAYLOAD_SIZE)) {
        sendTelemetryPacket();
    }

    delay(2);
}
