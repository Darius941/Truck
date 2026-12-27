#include <Arduino.h>
#include <esp_now.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_task_wdt.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "secrets.h"

#define DEBUG_ENABLE 1

static uint8_t TRUCK_MASTER_MAC[6] = TRUCK_MASTER_MAC_ADDR;

// Pins
#define HC165_LOAD      32
#define HC165_CLK       33
#define HC165_DATA      35

#define POT_STEERING    39
#define POT_THROTTLE    36
#define POT_RETARDER    34

#define L_IND_LED       16
#define R_IND_LED       17

// Intentionally swapped vs KiCad schematic to match reversed PCB silkscreen.
#define OLED_SDA        21
#define OLED_SCL        22
#define OLED_ADDR       0x3C
#define OLED_WIDTH      128
#define OLED_HEIGHT     64
#define OLED_RESET      -1

#define SEND_INTERVAL_MS    20
#define DISPLAY_INTERVAL_MS 80
#define COMMS_TIMEOUT_MS    800

// Throttle joystick calibration
#define THROTTLE_MIN        0
#define THROTTLE_CENTER     458
#define THROTTLE_MAX        1023
#define THROTTLE_DEADBAND   20

static inline float throttleMagNorm(uint16_t raw) {
    int32_t dev = (int32_t)raw - THROTTLE_CENTER;
    if (abs(dev) < THROTTLE_DEADBAND) return 0.0f;
    if (dev > 0) return constrain((float)dev / (float)(THROTTLE_MAX - THROTTLE_CENTER), 0.0f, 1.0f);
    else         return constrain((float)(-dev) / (float)(THROTTLE_CENTER - THROTTLE_MIN), 0.0f, 1.0f);
}

// 74HC165 shift register bit mapping
#define PHYS_HORN             0
#define PHYS_UPSHIFT          1
#define PHYS_DOWNSHIFT        2
#define PHYS_FLASH            3
#define PHYS_START_STOP       4
#define PHYS_OLED_UP          5
#define PHYS_OLED_DOWN        6
#define PHYS_OLED_OK          7
#define PHYS_HAZARD           8
#define PHYS_LOW_BEAM         9
#define PHYS_HIGH_BEAM        10
#define PHYS_POS_LIGHTS       11
#define PHYS_PROJECTORS       12
#define PHYS_FOG_LIGHTS       13
#define PHYS_INDICATOR_R      14
#define PHYS_INDICATOR_L      15

// Radio protocol button bits
#define BTN_FLASH            0
#define BTN_LOW_BEAM         1
#define BTN_HAZARD           2
#define BTN_HIGH_BEAM        3
#define BTN_POS_LIGHTS       4
#define BTN_FOG_LIGHTS       5
#define BTN_HORN             6
#define BTN_INDICATOR_L      7
#define BTN_INDICATOR_R      8
#define BTN_PROJECTORS       9
#define BTN_START_STOP       10
#define BTN_UPSHIFT          11
#define BTN_DOWNSHIFT        12
#define BTN_SMOKE_ENABLE     13  // Virtual bit (set from OLED menu)

typedef struct __attribute__((packed)) RemotePacket {
    uint16_t steering;
    uint16_t throttle;
    uint16_t retarder;
    uint16_t buttons;
    uint8_t  engineVolume;
    uint8_t  seq;
} RemotePacket;

typedef struct __attribute__((packed)) TelemetryPacket {
    uint16_t rpm;
    uint16_t speed_cms;
    uint16_t vBatt_mV;
    uint8_t  faultFlags;
    uint8_t  seq;
    uint8_t  gear;           // 0=R2, 1=R1, 2=N, 3=G1..8=G6
    uint16_t masterHeapKB;
    uint16_t secondaryHeapKB;
    uint16_t motorCurrentMA; // From BTS7960 IS pin
    uint8_t  statusFlags;    // bit0 = parking brake engaged
} TelemetryPacket;

#define STATUS_PARKING_BRAKE  0x01

// Must match master and secondary
#define GEAR_R2      0
#define GEAR_R1      1
#define GEAR_NEUTRAL 2
#define GEAR_FIRST   3

#define FAULT_NONE           0x00
#define FAULT_COMMS_LOSS     0x08
static const char* faultNames[] = { "TPS LED DRV1", "TPS LED DRV2", "MOTOR RUNAWAY", "COMMS LOSS" };

enum MenuPage : uint8_t { PAGE_DASHBOARD = 0, PAGE_ENGINE_VOL, PAGE_SMOKE, PAGE_STATUS, PAGE_MEMORY, PAGE_FAULTS, PAGE_COUNT };

static Adafruit_SSD1306 display(OLED_WIDTH, OLED_HEIGHT, &Wire, OLED_RESET);
static volatile TelemetryPacket latestTelemetry = {};
static RemotePacket outPkt = {};
static uint16_t rawButtons = 0;
static uint16_t prevButtons = 0;
static uint16_t toggleState = 0;

static MenuPage currentPage = PAGE_DASHBOARD;
static uint8_t  engineVolume = 5;
static bool     smokeEnabled = false;
static uint32_t lastSendMs = 0;
static uint32_t lastDisplayMs = 0;
static uint32_t lastRxMs = 0;
static uint8_t  localFaults = 0;

// 74HC165 parallel-in shift registers (active-low buttons)
static uint16_t hc165Read() {
    digitalWrite(HC165_LOAD, LOW); delayMicroseconds(5);
    digitalWrite(HC165_LOAD, HIGH); delayMicroseconds(5);
    uint16_t data = 0;
    for (int8_t i = 15; i >= 0; i--) {
        if (digitalRead(HC165_DATA)) data |= (1u << i);
        digitalWrite(HC165_CLK, HIGH); delayMicroseconds(5);
        digitalWrite(HC165_CLK, LOW); delayMicroseconds(5);
    }
    return ~data;
}

static inline bool btnRising(uint8_t physBit) { return (rawButtons & (1u << physBit)) && !(prevButtons & (1u << physBit)); }
static inline bool btnHeld(uint8_t physBit)   { return (rawButtons & (1u << physBit)) != 0; }
static void applyToggle(uint8_t physBit, uint8_t protoBit) { if (btnRising(physBit)) toggleState ^= (1u << protoBit); }

static void processButtons() {
    auto setMomentary = [&](uint8_t physBit, uint8_t protoBit) {
        if (btnHeld(physBit)) toggleState |=  (1u << protoBit); else toggleState &= ~(1u << protoBit);
    };

    setMomentary(PHYS_HORN,       BTN_HORN);
    setMomentary(PHYS_FLASH,      BTN_FLASH);
    setMomentary(PHYS_UPSHIFT,    BTN_UPSHIFT);
    setMomentary(PHYS_DOWNSHIFT,  BTN_DOWNSHIFT);
    setMomentary(PHYS_INDICATOR_L, BTN_INDICATOR_L);
    setMomentary(PHYS_INDICATOR_R, BTN_INDICATOR_R);

    applyToggle(PHYS_LOW_BEAM,    BTN_LOW_BEAM);
    applyToggle(PHYS_HAZARD,      BTN_HAZARD);
    applyToggle(PHYS_HIGH_BEAM,   BTN_HIGH_BEAM);
    applyToggle(PHYS_POS_LIGHTS,  BTN_POS_LIGHTS);
    applyToggle(PHYS_FOG_LIGHTS,  BTN_FOG_LIGHTS);
    applyToggle(PHYS_PROJECTORS,  BTN_PROJECTORS);
    // 200 ms debounce on Start/Stop
    {
        static uint32_t lastStartStopMs = 0;
        uint32_t nowMs = millis();
        if (btnRising(PHYS_START_STOP) && (nowMs - lastStartStopMs > 200)) {
            toggleState ^= (1u << BTN_START_STOP);
            lastStartStopMs = nowMs;
        }
    }

    if (toggleState & (1u << BTN_HAZARD)) {
        toggleState &= ~(1u << BTN_INDICATOR_L);
        toggleState &= ~(1u << BTN_INDICATOR_R);
    }
}

static void handleOledNav() {
    if (btnRising(PHYS_OLED_OK)) currentPage = (MenuPage)((currentPage + 1) % PAGE_COUNT);

    if (currentPage == PAGE_ENGINE_VOL) {
        if (btnRising(PHYS_OLED_UP)) {
            if (engineVolume <= 95) engineVolume += 5; else engineVolume = 100;
        }
        if (btnRising(PHYS_OLED_DOWN)) {
            if (engineVolume >= 5) engineVolume -= 5; else engineVolume = 0;
        }
    } else if (currentPage == PAGE_SMOKE) {
        if (btnRising(PHYS_OLED_UP))   smokeEnabled = true;
        if (btnRising(PHYS_OLED_DOWN)) smokeEnabled = false;
    }
}

static void drawHeader(const char* title) {
    display.fillRect(0, 0, 128, 11, SSD1306_WHITE);
    display.setTextColor(SSD1306_BLACK); display.setTextSize(1);
    int16_t x = (128 - (int16_t)strlen(title) * 6) / 2;
    display.setCursor(x, 2); display.print(title);
    display.setTextColor(SSD1306_WHITE);
}

static void drawDashboard() {
    TelemetryPacket t;
    noInterrupts(); memcpy(&t, (void*)&latestTelemetry, sizeof(t)); interrupts();

    float thrN = throttleMagNorm((uint16_t)(analogRead(POT_THROTTLE) >> 2));
    uint16_t vRPM = (uint16_t)(t.rpm * 0.7f + thrN * 3000.0f * 0.3f);
    bool commOk = (lastRxMs > 0) && ((millis() - lastRxMs) < COMMS_TIMEOUT_MS);

    display.clearDisplay(); drawHeader("DASHBOARD");

    display.setTextSize(1); display.setCursor(2, 14); display.print("SPD:");
    display.setTextSize(2); display.setCursor(30, 12); display.print(t.speed_cms / 10);
    display.setTextSize(1); display.setCursor(56, 18); display.print("dm/s");

    display.setCursor(82, 14); display.print("B:"); display.print(t.vBatt_mV / 1000.0, 1); display.print("v");
    display.setCursor(82, 24); display.print("G:");
    if (!commOk) {
        display.print("--");
    } else if (t.gear == GEAR_R2)                                     display.print("R2");
    else if (t.gear == GEAR_R1)                                       display.print("R1");
    else if (t.gear == GEAR_NEUTRAL)                                  display.print(" N");
    else if (t.gear >= GEAR_FIRST && t.gear <= GEAR_FIRST + 5)     { display.print('G'); display.print(t.gear - GEAR_FIRST + 1); }
    else                                                              display.print("??");

    display.setCursor(2,  34); display.print("vRPM:"); display.print(vRPM);
    display.setCursor(82, 34); display.print("I:"); display.print(t.motorCurrentMA / 1000.0f, 1); display.print("A");

    display.setCursor(2, 45); display.print("VOL:"); display.print(engineVolume); display.print('%');
    display.setCursor(65, 45); display.print("PG:"); display.print((uint8_t)currentPage + 1); display.print('/'); display.print((uint8_t)PAGE_COUNT);

    if (commOk && (t.statusFlags & STATUS_PARKING_BRAKE)) {
        display.fillCircle(115, 48, 6, SSD1306_WHITE);
        display.setTextColor(SSD1306_BLACK);
    } else {
        display.drawCircle(115, 48, 6, SSD1306_WHITE);
    }
    display.setCursor(112, 44); display.print('P');
    display.setTextColor(SSD1306_WHITE);

    if ((t.faultFlags | localFaults) != FAULT_NONE) {
        display.fillRect(0, 55, 128, 9, SSD1306_WHITE);
        display.setTextColor(SSD1306_BLACK); display.setCursor(20, 56); display.print("! FAULT - PG 3");
        display.setTextColor(SSD1306_WHITE);
    } else {
        display.setCursor(2, 56); display.print("LINK:"); display.print(commOk ? "OK  " : "LOST");
    }
    display.display();
}

static void drawEngineVol() {
    display.clearDisplay(); drawHeader("ENGINE VOLUME");
    display.setTextSize(3); char buf[5]; snprintf(buf, sizeof(buf), "%3d", engineVolume);
    display.setCursor(18, 16); display.print(buf);
    display.setTextSize(2); display.setCursor(92, 22); display.print('%');
    display.drawRect(4, 48, 120, 10, SSD1306_WHITE);
    display.fillRect(4, 48, engineVolume * 120 / 100, 10, SSD1306_WHITE);
    display.setTextSize(1); display.setCursor(4, 38); display.print("Up=+  Down=-  OK=Pg");
    display.display();
}

static void drawFaults() {
    TelemetryPacket t; noInterrupts(); memcpy(&t, (void*)&latestTelemetry, sizeof(t)); interrupts();
    uint8_t allFaults = t.faultFlags | localFaults;
    display.clearDisplay(); drawHeader("FAULT CODES");

    if (allFaults == FAULT_NONE) {
        display.setCursor(18, 30); display.print("No faults  :)");
    } else {
        int16_t y = 13;
        for (uint8_t i = 0; i < 4; i++) {
            if (allFaults & (1u << i)) {
                display.setCursor(2, y); display.print("! "); display.print(faultNames[i]);
                y += 10;
            }
        }
    }
    display.display();
}

static void drawSmoke() {
    display.clearDisplay(); drawHeader("SMOKE GEN");
    display.setTextSize(2);
    display.setCursor(28, 22);
    display.print(smokeEnabled ? "ON" : "OFF");
    display.setTextSize(1);
    display.setCursor(2, 48);
    display.print("Up=On  Down=Off  OK=Pg");
    display.display();
}

static void drawButtonStatus() {
    display.clearDisplay(); drawHeader("BTN STATUS");

    display.setTextSize(1);
    display.setCursor(8, 13);
    for (int i = 13; i >= 0; i--) display.print((toggleState >> i) & 1);

    static const char* names[14] = {
        "FLS","LOW","HAZ","HIB","POS","FOG","HRN","INL",
        "INR","PRJ","SST","UPS","DNS","SMK"
    };
    static const int colX[4] = {0, 32, 64, 96};
    for (int i = 0; i < 14; i++) {
        int row = i / 4, col = i % 4;
        display.setCursor(colX[col], 24 + row * 9);
        display.print(names[i]);
        display.print((toggleState >> i) & 1);
    }
    display.display();
}

#define LOW_HEAP_WARN_KB 20
static void drawMemory() {
    TelemetryPacket t;
    noInterrupts(); memcpy(&t, (void*)&latestTelemetry, sizeof(t)); interrupts();

    uint32_t remoteHeapKB = ESP.getFreeHeap() / 1024;

    display.clearDisplay(); drawHeader("Free RAM");

    display.setTextSize(1);
    display.setCursor(2, 16);  display.print("Remote   : "); display.print(remoteHeapKB);     display.print(" KB");
    display.setCursor(2, 28);  display.print("Master   : "); display.print(t.masterHeapKB);    display.print(" KB");
    display.setCursor(2, 40);  display.print("Secondary: "); display.print(t.secondaryHeapKB); display.print(" KB");

    bool anyLow = (remoteHeapKB < LOW_HEAP_WARN_KB) || (t.masterHeapKB < LOW_HEAP_WARN_KB) || (t.secondaryHeapKB < LOW_HEAP_WARN_KB);
    if (anyLow) {
        display.fillRect(0, 54, 128, 10, SSD1306_WHITE);
        display.setTextColor(SSD1306_BLACK);
        display.setCursor(4, 55);
        display.print("! RAM scazut undeva <");
        display.print(LOW_HEAP_WARN_KB);
        display.print("KB");
        display.setTextColor(SSD1306_WHITE);
    }
    display.display();
}

static void updateDisplay() {
    if (currentPage == PAGE_DASHBOARD) drawDashboard();
    else if (currentPage == PAGE_ENGINE_VOL) drawEngineVol();
    else if (currentPage == PAGE_SMOKE) drawSmoke();
    else if (currentPage == PAGE_STATUS) drawButtonStatus();
    else if (currentPage == PAGE_MEMORY) drawMemory();
    else drawFaults();
}

// ESP-NOW callbacks
static void IRAM_ATTR onDataSent(const wifi_tx_info_t* tx_info, esp_now_send_status_t status) {}
static void IRAM_ATTR onDataRecv(const esp_now_recv_info_t* recv_info, const uint8_t* data, int len) {
    if (len == sizeof(TelemetryPacket)) {
        memcpy((void*)&latestTelemetry, data, len);
        lastRxMs = millis(); localFaults &= ~FAULT_COMMS_LOSS;
    }
}

void setup() {
    Serial.begin(115200);
    pinMode(HC165_CLK, OUTPUT); pinMode(HC165_LOAD, OUTPUT); pinMode(HC165_DATA, INPUT);
    digitalWrite(HC165_CLK, LOW); digitalWrite(HC165_LOAD, HIGH);
    pinMode(L_IND_LED, OUTPUT); pinMode(R_IND_LED, OUTPUT);

    Wire.begin(OLED_SDA, OLED_SCL);
    if (display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
        display.clearDisplay(); display.setTextSize(2); display.setTextColor(SSD1306_WHITE);
        display.setCursor(8, 12); display.print("RC TRUCK"); display.display(); delay(1500);
    }
    WiFi.mode(WIFI_STA); WiFi.disconnect();
    esp_wifi_set_ps(WIFI_PS_NONE);
    if (esp_now_init() == ESP_OK) {
        esp_now_register_send_cb(onDataSent); esp_now_register_recv_cb(onDataRecv);
        esp_now_peer_info_t peer = {}; memcpy(peer.peer_addr, TRUCK_MASTER_MAC, 6);
        esp_now_add_peer(&peer);
    }

    // 5 s Task Watchdog
    #define WDT_TIMEOUT_S 5
    esp_task_wdt_config_t wdt_config = {
        .timeout_ms = WDT_TIMEOUT_S * 1000,
        .idle_core_mask = (1 << portNUM_PROCESSORS) - 1,
        .trigger_panic = true
    };
    esp_task_wdt_init(&wdt_config);
    esp_task_wdt_add(NULL);
}

void loop() {
    esp_task_wdt_reset();
    uint32_t now = millis();
    prevButtons = rawButtons; rawButtons = hc165Read();
    handleOledNav(); processButtons();

    bool blinkState = (now / 400) % 2;
    digitalWrite(L_IND_LED, (toggleState & (1u<<BTN_HAZARD) || toggleState & (1u<<BTN_INDICATOR_L)) ? blinkState : LOW);
    digitalWrite(R_IND_LED, (toggleState & (1u<<BTN_HAZARD) || toggleState & (1u<<BTN_INDICATOR_R)) ? blinkState : LOW);

    if (lastRxMs > 0 && (now - lastRxMs) > COMMS_TIMEOUT_MS) localFaults |= FAULT_COMMS_LOSS;

    if (now - lastSendMs >= SEND_INTERVAL_MS) {
        lastSendMs = now;
        outPkt.steering = (uint16_t)(analogRead(POT_STEERING) >> 2);
        outPkt.throttle = (uint16_t)(analogRead(POT_THROTTLE) >> 2);
        outPkt.retarder = (uint16_t)(analogRead(POT_RETARDER) >> 2);
        if (smokeEnabled) toggleState |=  (1u << BTN_SMOKE_ENABLE);
        else               toggleState &= ~(1u << BTN_SMOKE_ENABLE);
        outPkt.buttons = toggleState;
        outPkt.engineVolume = engineVolume;
        outPkt.seq++;
        esp_now_send(TRUCK_MASTER_MAC, (uint8_t*)&outPkt, sizeof(outPkt));
    }
    if (now - lastDisplayMs >= DISPLAY_INTERVAL_MS) {
        lastDisplayMs = now; updateDisplay();
    }
}
