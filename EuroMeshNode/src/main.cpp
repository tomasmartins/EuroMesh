/*
 * EuroMeshNode — Beacon RX + test DATA TX
 * Hardware : LILYGO T-Watch-S3  (ESP32-S3 + SX1262 LoRa + ST7789 LCD + AXP2101)
 *
 * What it does
 * ────────────
 * • Listens continuously for EuroMesh beacon frames from any gateway.
 * • Every TX_INTERVAL_S seconds sends a short DATA frame (broadcast).
 *   The gateway prints the payload when it receives it.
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
// Send a test DATA packet this often (seconds after last TX / startup).
static constexpr uint32_t TX_INTERVAL_S = 30U;

// ── EuroMesh wire constants ───────────────────────────────────────────────
#define EMESH_TYPE_BEACON       0x01U
#define EMESH_TYPE_DATA         0x04U
#define EMESH_HEADER_SIZE       16U
#define BEACON_PAYLOAD_MIN      16U
#define BEACON_PAYLOAD_FULL     24U
#define EMESH_DEST_BROADCAST    0xFFFFFFFFUL
#define EMESH_FLAG_BROADCAST    0x20U

// ── Telemetry op: class=0x01 (TELEMETRY), cmd=0x01 → op LE = [0x01, 0x01] ──
#define TELEM_OP_CMD            0x01U
#define TELEM_OP_CLASS          0x01U
#define TELEM_PAYLOAD_SIZE      5U
#define TELEM_FLAG_BATT         0x01U
#define TELEM_FLAG_CHARGING     0x02U
#define TELEM_FLAG_TEMP         0x04U

static constexpr uint8_t BL_CHANNEL = 0;

static void publishUi();

// ── Hardware objects ──────────────────────────────────────────────────────
SPIClass         loraSPI(HSPI);
SX1262           radio = new Module(LORA_NSS, LORA_DIO1, LORA_RST, LORA_BUSY, loraSPI);
Adafruit_ST7789  tft(&SPI, TFT_CS, TFT_DC, /*rst=*/-1);
XPowersAXP2101   pmu;
Preferences      prefs;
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
static uint16_t txSeq         = 0;
static uint32_t txCount       = 0;
static uint16_t rxSeq         = 0;  // seq of last received beacon
static uint8_t  lowBattHits   = 0;  // debounce for low-battery sleep
static bool     subscribed    = false;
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
static inline void put_u16le(uint8_t *b, uint16_t v) {
    b[0] = (uint8_t)(v);  b[1] = (uint8_t)(v>>8);
}
static inline void put_u32le(uint8_t *b, uint32_t v) {
    b[0]=(uint8_t)v; b[1]=(uint8_t)(v>>8);
    b[2]=(uint8_t)(v>>16); b[3]=(uint8_t)(v>>24);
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

// ── Build and transmit a telemetry DATA frame ─────────────────────────────
static void sendTelemetryPacket() {
    // ── Read sensors ────────────────────────────────────────────────────
    uint8_t  tflags   = 0U;
    uint16_t batt_mv  = 0U;
    int16_t  temp_cd  = 0;

    if (pmuOk) {
        batt_mv  = (uint16_t)pmu.getBattVoltage();  // already in mV
        tflags  |= TELEM_FLAG_BATT;
        if (pmu.isCharging()) tflags |= TELEM_FLAG_CHARGING;
    }

    // ESP32-S3 internal die temperature (rough; ~10-30°C above ambient)
    float die_c = temperatureRead();
    if (!isnan(die_c)) {
        temp_cd  = (int16_t)(die_c * 100.0f);
        tflags  |= TELEM_FLAG_TEMP;
    }

    // ── Build 5-byte telemetry payload ───────────────────────────────
    uint8_t payload[TELEM_PAYLOAD_SIZE];
    payload[0] = tflags;
    payload[1] = (uint8_t)(batt_mv);
    payload[2] = (uint8_t)(batt_mv >> 8);
    payload[3] = (uint8_t)((uint16_t)temp_cd);
    payload[4] = (uint8_t)((uint16_t)temp_cd >> 8);

    // ── Build the 16-byte EuroMesh header ────────────────────────────
    uint8_t  frame[EMESH_HEADER_SIZE + TELEM_PAYLOAD_SIZE];
    memset(frame, 0, sizeof(frame));

    frame[0]  = EMESH_TYPE_DATA;
    frame[1]  = EMESH_FLAG_BROADCAST;
    frame[2]  = 7;
    put_u32le(frame + 3,  NODE_ID);
    put_u32le(frame + 7,  EMESH_DEST_BROADCAST);
    put_u16le(frame + 11, ++txSeq);
    frame[13] = TELEM_OP_CMD;    // op low byte  (command)
    frame[14] = TELEM_OP_CLASS;  // op high byte (class = TELEMETRY)
    frame[15] = TELEM_PAYLOAD_SIZE;
    memcpy(frame + EMESH_HEADER_SIZE, payload, TELEM_PAYLOAD_SIZE);

    uint8_t total = EMESH_HEADER_SIZE + TELEM_PAYLOAD_SIZE;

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

    lastTxMs = millis();
    txCount++;

    if (err == RADIOLIB_ERR_NONE) {
        delay(2); // let SX1262 settle between TX and RX mode switches
        // Re-enter continuous RX after successful TX
        if (!startReceiveSafe()) {
            (void)recoverRadio("startReceive after TX");
        }
        Serial.printf("[TX] TELEMETRY src=0x%08X  seq=%u"
                      "  batt=%u mV  temp=%.2f C\n",
                      (unsigned)NODE_ID, txSeq,
                      batt_mv, (double)temp_cd / 100.0);
    } else {
        Serial.printf("[TX] ERROR %d\n", err);
        (void)recoverRadio("TX error");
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
    subscribed = joined;
    lastTxMs = millis();   // first send one full interval after joining
    Serial.printf("[TX] %s the network\n", joined ? "Joined" : "Left");
}

static void hookSaveSettings(const UiSettings &s) {
    vibrationOn = s.vibration;
    prefs.putUChar("off", s.screenOffS);
    prefs.putUChar("bright", s.brightnessPct);
    prefs.putBool("vib", s.vibration);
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

    // Print raw frame summary for all received frames
    Serial.printf("[RX] len=%u  rssi=%.1fdBm  snr=%.1fdB  type=0x%02X  "
                  "src=0x%02X%02X%02X%02X  flags=0x%02X\n",
                  (unsigned)len, rssi, snr, buf[0],
                  buf[6], buf[5], buf[4], buf[3], buf[1]);

    if (len < EMESH_HEADER_SIZE + BEACON_PAYLOAD_MIN) {
        Serial.printf("[RX] too short for beacon (%u < %u) — ignored\n",
                      (unsigned)len,
                      (unsigned)(EMESH_HEADER_SIZE + BEACON_PAYLOAD_MIN));
        return;
    }
    if (buf[0] != EMESH_TYPE_BEACON) {
        Serial.printf("[RX] not a beacon (type=0x%02X) — ignored\n", buf[0]);
        return;
    }

    const uint8_t *p = buf + EMESH_HEADER_SIZE;
    if (p[0] != EMESH_TYPE_BEACON) {
        Serial.printf("[RX] beacon payload type mismatch (p[0]=0x%02X) — ignored\n", p[0]);
        return;
    }

    BeaconInfo b = {};
    b.src_id   = u32le(buf + 3);
    b.rssi     = rssi;
    b.snr      = snr;
    b.utc_ms   = u64le(p + 2);
    b.stratum  = p[14];
    b.reg_open = (p[15] & 0x01u) != 0u;
    rxSeq      = (uint16_t)buf[11] | ((uint16_t)buf[12]<<8);

    if (len >= EMESH_HEADER_SIZE + BEACON_PAYLOAD_FULL) {
        b.has_telem  = true;
        b.tx_power   = (int8_t)p[17];
        b.node_count = p[19];
        b.uptime_s   = u32le(p + 20);
    }

    last         = b;
    rememberSender(b);
    lastBeaconMs = millis();
    beaconSeen   = true;
    if (b.utc_ms > 0) {
        utcBaseMs = b.utc_ms;
        milliBase = lastBeaconMs;
    }

    Serial.printf("[BEACON] src=0x%08X  rssi=%.1fdBm  snr=%.1fdB"
                  "  stratum=%u  reg=%s\n",
                  (unsigned)b.src_id, rssi, snr, b.stratum,
                  b.reg_open ? "open" : "closed");
    if (b.has_telem)
        Serial.printf("         txPwr=%ddBm  nodes=%u  uptime=%us\n",
                      (int)b.tx_power, b.node_count, b.uptime_s);

    publishUi();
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
    prefs.begin("euromesh", false);
    UiSettings settings;
    settings.screenOffS    = prefs.getUChar("off", 10);
    settings.brightnessPct = prefs.getUChar("bright", 60);
    settings.vibration     = prefs.getBool("vib", true);
    vibrationOn = settings.vibration;
    uiBegin(tft, {hookReadTouch, hookBacklight, hapticPulse, hookSetJoined, hookSaveSettings},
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
        Serial.printf("FAILED (code %d) - try TCXO_V = 1.6 or 0.0\n", err);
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
    Serial.printf("[TX] Will send DATA every %u s\n", TX_INTERVAL_S);
    Serial.println("[TX] Not joined on boot. Join from the Signal screen.");

    radio.invertIQ(false);  // non-inverted — matches gateway
    startReceiveSafe();

    publishUi();
    Serial.println("[EuroMeshNode] Running.");
}

// ── Glue between the radio state and the UI ───────────────────────────────
static int  batteryPct = -1;
static bool charging   = false;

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
    m.joined      = subscribed;
    uint32_t since = (now - lastTxMs) / 1000U;
    m.nextSendS   = since < TX_INTERVAL_S ? TX_INTERVAL_S - since : 0;
    m.sentCount   = txCount;
    m.nodeId      = NODE_ID;
    uiUpdate(m);
}

// ── Periodic refresh timers ───────────────────────────────────────────────
static uint32_t lastPmuMs = 0;
static uint32_t lastUiMs  = 0;

void loop() {
    uint32_t now = millis();

    uiLoop();   // touch, drawing and screen timeout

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

    // ── Periodic TX ──────────────────────────────────────────────────────
    if (subscribed && radioMode != RadioMode::SLEEP &&
        (now - lastTxMs) >= TX_INTERVAL_S * 1000u) {
        sendTelemetryPacket();
    }

    // ── RX poll (no interrupt handler; poll DIO1 packet-ready line) ───────
    if (radioMode == RadioMode::RX && rxPacketPending()) {
        handlePacket();
        // Always restart receive after reading (in case it didn't auto-restart)
        if (!startReceiveSafe()) {
            (void)recoverRadio("startReceive after RX");
        }
    }

    delay(2);
}
