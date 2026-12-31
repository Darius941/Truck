#include <Arduino.h>
#include <esp_now.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_task_wdt.h>
#include <driver/pcnt.h>
#include <Meccanoid.h>
#include <TruckProtocol.h>
#include "secrets.h"

#define DEBUG_ENABLE 1

static uint8_t REMOTE_MAC[6] = REMOTE_MAC_ADDR;

// Pins
// IBT-2 (2x BTS7960):
//   Drive: EN=full, RPWM=duty, LPWM=0 (swapped for reverse)
//   Brake: EN=PWM,  RPWM=0,    LPWM=0
//   Coast: EN=0,    RPWM=0,    LPWM=0
#define MOTOR_RPWM      25
#define MOTOR_LPWM      26
#define MOTOR_EN        27
#define MTR_SENSE       35
#define HALL_PIN        33
#define SERVO_PIN       32
#define BATT_LV         36

// Config
#define PWM_FREQ_HZ     20000
#define PWM_EN_FREQ_HZ  5000   // EN brake PWM
#define PWM_RESOLUTION  10
#define PWM_MAX         1023
#define PCNT_UNIT       PCNT_UNIT_0
#define PCNT_CHANNEL    PCNT_CHANNEL_0
#define RPM_MAGNETS     20
#define RPM_SAMPLE_MS   200
#define WHEEL_CIRC_CM   25
#define GEAR_RATIO      10

#define SERVO_MIN_ANGLE   70
#define SERVO_MAX_ANGLE   160
#define SERVO_CENTER      ((SERVO_MIN_ANGLE + SERVO_MAX_ANGLE) / 2)

#define SLAVE_SERIAL    Serial2
#define SLAVE_TX        17
#define SLAVE_RX        16
#define SLAVE_BAUD      115200
#define SLAVE_SEND_INTERVAL 20

#define RUNAWAY_RPM_THRESH  50
#define COMMS_TIMEOUT_MS    700   // 35 missed 20 ms packets before failsafe
// Effective R_IS = 7 kOhm; D501 clamps V_IS above 3.3 V (I > 4 A).
// 3800 counts (~3.06 V) trips only near clamp saturation.
#define CURRENT_SENSE_MAX   3800
#define STARTUP_GRACE_MS    2000

// Virtual gearbox limits: forward stick = throttle (direction set by gear); back stick = brake.
#define RETARDER_MAX_BRAKE_PCT  0.60f
#define ACCEL_RAMP_STEP  20  // Max duty increment per ~100 Hz motorDrive call
static const uint16_t GEAR_MAX_PWM[GEAR_LAST + 1] = {
    (uint16_t)(PWM_MAX * 1.00f),  // R2 (0)
    (uint16_t)(PWM_MAX * 0.20f),  // R1 (1)
    (uint16_t)(PWM_MAX * 0.15f),  // N  (2)
    (uint16_t)(PWM_MAX * 0.15f),  // G1 (3)
    (uint16_t)(PWM_MAX * 0.30f),  // G2 (4)
    (uint16_t)(PWM_MAX * 0.45f),  // G3 (5)
    (uint16_t)(PWM_MAX * 0.60f),  // G4 (6)
    (uint16_t)(PWM_MAX * 0.75f),  // G5 (7)
    (uint16_t)(PWM_MAX * 1.00f),  // G6 (8)
};

// Parking brake hold gesture
#define PARK_HOLD_MS          2000
#define PARK_BRAKE_THRESHOLD  0.98f

// Battery voltage divider calibration
#define BATT_DIV_R_TOP_OHM   46840.0f   // R201 to +Vbat
#define BATT_DIV_R_BOT_OHM   11300.0f   // R202 to GND
#define ADC_VREF_MV          3300.0f
#define ADC_MAX_COUNTS       4095.0f
#define BATT_CALIBRATION_FACTOR  0.99f

static inline uint8_t steeringToServoAngle(uint16_t rawSteering) {
    uint32_t span = (uint32_t)(SERVO_MAX_ANGLE - SERVO_MIN_ANGLE);
    return (uint8_t)( SERVO_MAX_ANGLE - (rawSteering * span) / 1023UL);
}

static inline uint16_t battRawToMv(uint16_t raw) {
    float adcMv  = raw * ADC_VREF_MV / ADC_MAX_COUNTS;
    float battMv = adcMv * (BATT_DIV_R_TOP_OHM + BATT_DIV_R_BOT_OHM) / BATT_DIV_R_BOT_OHM;
    return (uint16_t)(battMv * BATT_CALIBRATION_FACTOR);
}

// BTS7960 IS pin current conversion: I_motor = (V_IS / R_IS) * K_ILIS
// R_IS total = internal module resistance (~6 kOhm) + external R503 (1 kOhm)
#define MTR_IS_R_SENSE_OHM   7000.0f
#define MTR_IS_K_RATIO       8500.0f

// Quiescent ADC offset captured at boot (motor off)
static uint16_t mtrBaseline = 0;

static inline uint16_t mtrRawToMilliAmps(uint16_t raw) {
    uint16_t cal = (raw > mtrBaseline) ? (raw - mtrBaseline) : 0;
    float v_is_mv = (float)cal * ADC_VREF_MV / ADC_MAX_COUNTS;
    float i_ma    = v_is_mv / MTR_IS_R_SENSE_OHM * MTR_IS_K_RATIO;
    return (uint16_t)constrain(i_ma, 0.0f, 65000.0f);
}

static portMUX_TYPE dataMux = portMUX_INITIALIZER_UNLOCKED;
static RemotePacket latestRemote = {};
static volatile uint32_t lastRemoteMs = 0;

static inline void getLatestRemote(RemotePacket& dst) {
    portENTER_CRITICAL(&dataMux);
    dst = latestRemote;
    portEXIT_CRITICAL(&dataMux);
}
static volatile uint16_t measuredRpm = 0;
static volatile uint16_t measuredSpeedCms = 0;
static volatile uint8_t masterFaults = 0;
static volatile uint8_t slaveFaults = 0;
static volatile uint16_t secondaryHeapKB = 0;
static volatile uint32_t lastRpmSampleMs = 0;
static uint8_t telSeq = 0;
static volatile uint8_t virtualGear = GEAR_NEUTRAL; // Updated on Core 0 only
static volatile bool    parkingBrake = false;

static inline bool remoteCommsOk(uint32_t now) {
    if (lastRemoteMs > 0) return (now - lastRemoteMs) <= COMMS_TIMEOUT_MS;
    return now < STARTUP_GRACE_MS;
}

Chain chain(SERVO_PIN);
MeccanoServo steeringServo = chain.getServo(0);

static void pcntInit() {
    pcnt_config_t cfg = {};
    cfg.pulse_gpio_num = HALL_PIN;
    cfg.ctrl_gpio_num = PCNT_PIN_NOT_USED;
    cfg.unit = PCNT_UNIT;
    cfg.channel = PCNT_CHANNEL;
    cfg.pos_mode = PCNT_COUNT_INC;
    cfg.neg_mode = PCNT_COUNT_DIS;
    cfg.lctrl_mode = PCNT_MODE_KEEP;
    cfg.hctrl_mode = PCNT_MODE_KEEP;
    cfg.counter_h_lim = 30000;
    cfg.counter_l_lim = 0;
    pcnt_unit_config(&cfg);
    pcnt_counter_clear(PCNT_UNIT);
    pcnt_counter_resume(PCNT_UNIT);
}

static uint16_t updateRpm() {
    uint32_t now = millis();
    uint32_t dt = now - lastRpmSampleMs;
    if (dt < RPM_SAMPLE_MS) return measuredRpm;
    int16_t count = 0; pcnt_get_counter_value(PCNT_UNIT, &count);
    pcnt_counter_clear(PCNT_UNIT); lastRpmSampleMs = now;
    measuredRpm = (uint16_t)((uint32_t)count * 60000UL / ((uint32_t)RPM_MAGNETS * dt));
    measuredSpeedCms = (uint16_t)((uint32_t)measuredRpm * WHEEL_CIRC_CM / (60UL * GEAR_RATIO));
    return measuredRpm;
}

// Motor state priority: 1) Brake  2) Drive (ramped accel, instant decel)  3) Retarder  4) Coast
static volatile uint16_t s_rampedDuty  = 0;
static bool              s_lastReverse = false;

static void motorDrive(uint16_t thrFwd, uint16_t brakePWM, uint16_t retarder, uint8_t gear) {
    bool inReverse = (gear == GEAR_R1 || gear == GEAR_R2);
    uint16_t gearMax = GEAR_MAX_PWM[constrain((int)gear, 0, (int)GEAR_LAST)];

    if (inReverse != s_lastReverse) { s_rampedDuty = 0; s_lastReverse = inReverse; }

    if (brakePWM > 0) {
        s_rampedDuty = 0;
        ledcWrite(MOTOR_RPWM, 0);
        ledcWrite(MOTOR_LPWM, 0);
        ledcWrite(MOTOR_EN,   brakePWM);
    } else if (thrFwd > 0) {
        uint16_t targetDuty = (uint16_t)((uint32_t)thrFwd * gearMax / PWM_MAX);
        if (targetDuty > s_rampedDuty) {
            s_rampedDuty = (uint16_t)min((uint32_t)s_rampedDuty + ACCEL_RAMP_STEP,
                                         (uint32_t)targetDuty);
        } else {
            s_rampedDuty = targetDuty;
        }
        ledcWrite(MOTOR_EN, PWM_MAX);
        if (!inReverse) {
            ledcWrite(MOTOR_RPWM, s_rampedDuty);
            ledcWrite(MOTOR_LPWM, 0);
        } else {
            ledcWrite(MOTOR_RPWM, 0);
            ledcWrite(MOTOR_LPWM, s_rampedDuty);
        }
    } else if (retarder > 0) {
        s_rampedDuty = 0;
        ledcWrite(MOTOR_RPWM, 0);
        ledcWrite(MOTOR_LPWM, 0);
        ledcWrite(MOTOR_EN,   (uint16_t)((float)retarder * RETARDER_MAX_BRAKE_PCT));
    } else {
        s_rampedDuty = 0;
        ledcWrite(MOTOR_EN,   0);
        ledcWrite(MOTOR_RPWM, 0);
        ledcWrite(MOTOR_LPWM, 0);
    }
}

static void motorStop() {
    s_rampedDuty = 0;
    ledcWrite(MOTOR_EN,   0);
    ledcWrite(MOTOR_RPWM, 0);
    ledcWrite(MOTOR_LPWM, 0);
}

static void sendSlaveCommand(const RemotePacket& r) {
    SlaveCommand cmd; cmd.header = SLAVE_CMD_HEADER;
    cmd.buttons = parkingBrake ? (r.buttons | (1u << BTN_PARKING_BRAKE))
                               : (r.buttons & ~(1u << BTN_PARKING_BRAKE));
    cmd.throttle = r.throttle; cmd.retarder = r.retarder;
    cmd.rpm = measuredRpm; cmd.engineVolume = r.engineVolume; cmd.faultFlags = masterFaults | slaveFaults;
    cmd.gear = virtualGear;
    cmd.checksum = xorChecksum((const uint8_t*)&cmd, sizeof(cmd));
    SLAVE_SERIAL.write((uint8_t*)&cmd, sizeof(cmd));
}

// 5-byte slave reply: [0xBB][faultFlags][heapKB_lo][heapKB_hi][xorChecksum]
static void parseSlaveReply() {
    static uint8_t rxBuf[sizeof(SlaveReply)];
    static uint8_t rxIdx = 0;
    while (SLAVE_SERIAL.available()) {
        uint8_t b = SLAVE_SERIAL.read();
        if (rxIdx == 0 && b != SLAVE_REPLY_HEADER) continue;
        rxBuf[rxIdx++] = b;
        if (rxIdx == sizeof(SlaveReply)) {
            rxIdx = 0;
            if (xorChecksum(rxBuf, sizeof(SlaveReply)) == rxBuf[sizeof(SlaveReply) - 1]) {
                SlaveReply reply;
                memcpy(&reply, rxBuf, sizeof(SlaveReply));
                slaveFaults     = reply.faultFlags;
                secondaryHeapKB = reply.heapKB;
            }
        }
    }
}

// ESP-NOW callbacks (run in Wi-Fi task context, not ISR)
static void onDataRecv(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
    if (info == nullptr || memcmp(info->src_addr, REMOTE_MAC, 6) != 0) return;
    if (len == sizeof(RemotePacket)) {
        portENTER_CRITICAL(&dataMux);
        memcpy(&latestRemote, data, len);
        lastRemoteMs = millis();
        portEXIT_CRITICAL(&dataMux);
    }
}
static void onDataSent(const wifi_tx_info_t* info, esp_now_send_status_t status) {}

// Core 0: RPM, comms, gear/parking logic, telemetry, UART bridge
static void core0Task(void* param) {
    esp_task_wdt_add(NULL);
    uint32_t lastSlaveSendMs = 0, lastTelSendMs = 0, lastDebugMs = 0;
    uint16_t prevButtons = 0;
    for (;;) {
        esp_task_wdt_reset();
        uint32_t now = millis(); updateRpm();
        RemotePacket r; getLatestRemote(r);

#if DEBUG_ENABLE
        if (now - lastDebugMs >= 500) {
            lastDebugMs = now;
            Serial.printf("[MASTER] Thr: %4d | Ret: %4d | Str: %4d | Vol: %3d | Gear: %d | Btn: ", r.throttle, r.retarder, r.steering, r.engineVolume, virtualGear);
            for(int i=12; i>=0; i--) Serial.print((r.buttons >> i) & 1);
            Serial.printf(" | Servo: %s\n", steeringServo.isConnected() ? "OK" : "---");
        }
#endif

        // Virtual gear shift on rising edge only
        bool upshiftEdge   = (r.buttons & (1u << BTN_UPSHIFT))   && !(prevButtons & (1u << BTN_UPSHIFT));
        bool downshiftEdge = (r.buttons & (1u << BTN_DOWNSHIFT)) && !(prevButtons & (1u << BTN_DOWNSHIFT));
        if (upshiftEdge   && virtualGear < GEAR_LAST) virtualGear++;
        if (downshiftEdge && virtualGear > GEAR_R2)   virtualGear--;
        prevButtons = r.buttons;

        // Parking brake toggle: hold full brake while stationary for PARK_HOLD_MS
        static uint32_t brakeFullSince = 0;
        static bool     parkArmed      = true;
        bool parkGesture = (throttleNorm(r.throttle) <= -PARK_BRAKE_THRESHOLD)
                           && (measuredSpeedCms == 0);
        if (!parkGesture) {
            brakeFullSince = 0; parkArmed = true;
        } else if (brakeFullSince == 0) {
            brakeFullSince = now;
        } else if (parkArmed && (now - brakeFullSince) >= PARK_HOLD_MS) {
            parkingBrake = !parkingBrake;
            parkArmed = false;
        }

        if (abs((int)r.throttle - THROTTLE_CENTER) <= THROTTLE_DEADBAND && measuredRpm > RUNAWAY_RPM_THRESH) masterFaults |= FAULT_MOTOR_RUNAWAY;
        else masterFaults &= ~FAULT_MOTOR_RUNAWAY;

        if (analogRead(MTR_SENSE) > CURRENT_SENSE_MAX) { motorStop(); masterFaults |= FAULT_MOTOR_RUNAWAY; }

        bool commsOk = remoteCommsOk(now);
        if (!commsOk) masterFaults |= FAULT_COMMS_LOSS;
        else masterFaults &= ~FAULT_COMMS_LOSS;

        if (now - lastSlaveSendMs >= SLAVE_SEND_INTERVAL) { lastSlaveSendMs = now; sendSlaveCommand(r); }
        parseSlaveReply();

        // IS pin reading scales with PWM duty and is affected by PWM-wire EMI
        static float mtrCurrentLp = 0.0f;
        mtrCurrentLp += ((float)mtrRawToMilliAmps((uint16_t)analogRead(MTR_SENSE)) - mtrCurrentLp) * 0.15f;

        if (commsOk && (now - lastTelSendMs >= SLAVE_SEND_INTERVAL)) {
            lastTelSendMs = now; TelemetryPacket tel; tel.rpm = measuredRpm; tel.speed_cms = measuredSpeedCms;
            tel.vBatt_mV = battRawToMv((uint16_t)analogRead(BATT_LV)); tel.faultFlags = masterFaults | slaveFaults; tel.seq = ++telSeq;
            tel.gear = virtualGear;
            tel.masterHeapKB = (uint16_t)(ESP.getFreeHeap() / 1024);
            tel.secondaryHeapKB = secondaryHeapKB;
            tel.motorCurrentMA = (uint16_t)mtrCurrentLp;
            tel.statusFlags = parkingBrake ? STATUS_PARKING_BRAKE : 0;
            esp_now_send(REMOTE_MAC, (uint8_t*)&tel, sizeof(tel));
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

// Core 1: motor drive and steering servo
static void core1Task(void* param) {
    esp_task_wdt_add(NULL);
    for (;;) {
        esp_task_wdt_reset();
        chain.update();

        if (steeringServo.justConnected()) {
            Serial.println("[MASTER] Steering servo connected - centering");
            steeringServo.setPosition(SERVO_CENTER);
        }

        if (!remoteCommsOk(millis())) { motorStop(); vTaskDelay(pdMS_TO_TICKS(10)); continue; }

        RemotePacket r; getLatestRemote(r);

        // Interlock: motor and steering disabled until Start/Stop is toggled on
        bool engineStarted = (r.buttons & (1u << BTN_START_STOP)) != 0;
        if (!engineStarted) {
            motorStop();
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }

        float    thr      = throttleNorm(r.throttle);
        uint16_t thrFwd   = (thr > 0.0f && virtualGear != GEAR_NEUTRAL && !parkingBrake) ? (uint16_t)( thr * PWM_MAX) : 0;
        uint16_t brakePWM = (thr < 0.0f) ? (uint16_t)(-thr * PWM_MAX) : 0;
        uint16_t retarder = (uint16_t)((uint32_t)r.retarder * PWM_MAX / 1023UL);
        motorDrive(thrFwd, brakePWM, retarder, virtualGear);

        if (steeringServo.isConnected()) {
            steeringServo.setPosition(steeringToServoAngle(r.steering));
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

void setup() {
    Serial.begin(115200);
    ledcAttach(MOTOR_RPWM, PWM_FREQ_HZ,    PWM_RESOLUTION); ledcWrite(MOTOR_RPWM, 0);
    ledcAttach(MOTOR_LPWM, PWM_FREQ_HZ,    PWM_RESOLUTION); ledcWrite(MOTOR_LPWM, 0);
    ledcAttach(MOTOR_EN,   PWM_EN_FREQ_HZ, PWM_RESOLUTION); ledcWrite(MOTOR_EN,   0);

    // Capture IS pin quiescent offset with motor stopped before enabling Wi-Fi
    { uint32_t s = 0; for (int i = 0; i < 16; i++) { s += analogRead(MTR_SENSE); delay(5); } mtrBaseline = (uint16_t)(s / 16); }
    Serial.printf("[MASTER] MTR_SENSE baseline: %u counts\n", mtrBaseline);

    WiFi.mode(WIFI_STA); WiFi.disconnect();
    // Disable Wi-Fi power save to avoid ESP-NOW latency/packet drops
    esp_wifi_set_ps(WIFI_PS_NONE);
    pcntInit(); SLAVE_SERIAL.begin(SLAVE_BAUD, SERIAL_8N1, SLAVE_RX, SLAVE_TX);

    // Safe neutral init before the first ESP-NOW packet (0 would mean full brake)
    {
        RemotePacket safeInit = {};
        safeInit.throttle = THROTTLE_CENTER;
        safeInit.steering = 512;
        portENTER_CRITICAL(&dataMux);
        latestRemote = safeInit;
        portEXIT_CRITICAL(&dataMux);
    }

    if (esp_now_init() == ESP_OK) {
        esp_now_register_recv_cb(onDataRecv); esp_now_register_send_cb(onDataSent);
        esp_now_peer_info_t peer = {}; memcpy(peer.peer_addr, REMOTE_MAC, 6); esp_now_add_peer(&peer);
    }

    // 5 s Task Watchdog
    #define WDT_TIMEOUT_S 5
    esp_task_wdt_config_t wdt_config = {
        .timeout_ms = WDT_TIMEOUT_S * 1000,
        .idle_core_mask = (1 << portNUM_PROCESSORS) - 1,
        .trigger_panic = true
    };
    if (esp_task_wdt_init(&wdt_config) == ESP_ERR_INVALID_STATE) {
        esp_task_wdt_reconfigure(&wdt_config);
    }

    xTaskCreatePinnedToCore(core0Task, "c0", 4096, nullptr, 2, nullptr, 0);
    xTaskCreatePinnedToCore(core1Task, "c1", 4096, nullptr, 2, nullptr, 1);
}
void loop() { vTaskDelete(nullptr); }
