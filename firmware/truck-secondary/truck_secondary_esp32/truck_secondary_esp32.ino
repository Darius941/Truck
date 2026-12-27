#include <Arduino.h>
#include <driver/i2s.h>
#include <driver/ledc.h>
#include <math.h>
#include "idle_sound_data.h"
#include "rev_mid_sound_data.h"
#include "start_sound_data.h"
#include "stop_sound_data.h"
#include "retarder_sound_data.h"
#include "shift_sound_data.h"
#include "sound_data.h"
#include "airbrake_sound_data.h"
#include "parkbrake_sound_data.h"

#define DEBUG_ENABLE 1

// Lighting shift registers (74HCT595) and TPS92630 fault input
#define HC595_SER       23
#define HC595_RCLK      19
#define HC595_SRCLK     18
// Both 74HCT595 OE pins are tied to GND via R302/R303 on the PCB
#define HC595_NOE       2
#define TPS_FAULT_PIN   13
// High beam bypasses U301 and drives U403 Pwm3 directly
#define HIGH_BEAM_PIN   14

// I2S audio (PCM5102 DAC)
#define I2S_PORT        I2S_NUM_0
#define I2S_BCK         27
#define I2S_LRCK        25
#define I2S_DIN         26
#define I2S_SAMPLE_RATE 16000

// Smoke generator PWM
#define SMOKE_ELEMENT_PIN   32
#define SMOKE_BLOWER_PIN    33
#define SMOKE_ELEMENT_PWM_FREQ 1000
// Keep blower >= 70 Hz; lower freq motor pulses corrupt I2S DMA via shared rail
#define SMOKE_BLOWER_PWM_FREQ   70
#define SMOKE_PWM_RES        10
#define SMOKE_PWM_MAX        ((1u << SMOKE_PWM_RES) - 1u)
#define SMOKE_ELEMENT_IDLE_PCT      10
#define SMOKE_START_BOOST_MS      3500
#define SMOKE_BLOWER_IDLE_DUTY_PCT   0.3f
#define SMOKE_BLOWER_MAX_DUTY_PCT   10
#define SMOKE_BLOWER_DELAY_MS       500
#define SMOKE_BLOWER_KICK_MS        150
#define SMOKE_BLOWER_KICK_PCT       1.0f

// UART2: Master ESP32 link
#define MASTER_SERIAL   Serial2
#define MASTER_RX       16
#define MASTER_TX       17
#define MASTER_BAUD     115200

// UART1: interim trailer light link (planned migration to CAN 2.0B)
#define TRAILER_SERIAL  Serial1
#define TRAILER_TX      21
#define TRAILER_RX      22
#define TRAILER_BAUD    9600
#define TRL_POS_LIGHTS  (1u << 0)
#define TRL_LOW_BEAM    (1u << 1)
#define TRL_FOG         (1u << 2)
#define TRL_BRAKE       (1u << 3)
#define TRL_REVERSE     (1u << 4)
#define TRL_IND_LEFT    (1u << 5)
#define TRL_IND_RIGHT   (1u << 6)

// Button bits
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
#define BTN_PARKING_BRAKE    14  // Set by master in SlaveCommand

// Virtual engine pitch tuning (wavetable cycle frequency, not physical RPM)
// Idle WAV = 550 RPM, rev WAV = 1380 RPM -> native 1.0x speed at VENGINE_REV_HZ
#define VENGINE_IDLE_HZ      80.0f
#define VENGINE_REV_HZ       (VENGINE_IDLE_HZ * (1380.0f / 550.0f))
#define VENGINE_RPM_RANGE_HZ 120.0f
#define VENGINE_THR_BLIP_HZ  20.0f
#define VENGINE_MAX_RPM      3000.0f
#define ENABLE_REV_LAYER 1

// Throttle calibration
#define THROTTLE_MIN        0
#define THROTTLE_CENTER     448
#define THROTTLE_MAX        1023
#define THROTTLE_DEADBAND   20

// Normalized deviation magnitude [0..1] regardless of direction
static inline float throttleMagNorm(uint16_t raw) {
    int32_t dev = (int32_t)raw - THROTTLE_CENTER;
    if (abs(dev) < THROTTLE_DEADBAND) return 0.0f;
    if (dev > 0) return constrain((float)dev / (float)(THROTTLE_MAX - THROTTLE_CENTER), 0.0f, 1.0f);
    else         return constrain((float)(-dev) / (float)(THROTTLE_CENTER - THROTTLE_MIN), 0.0f, 1.0f);
}

// U301 bits requiring the +10 V rail (bit 4 = EN10V; bit 5 = audio amp excluded)
#define U301_MASK_NEEDS_10V \
    ((1u<<0) /*LowBeam*/ | (1u<<1) /*Fog*/ | (1u<<2) /*Projectors*/ | \
     (1u<<3) /*Reverse*/ | (1u<<6) /*DLR*/  | (1u<<7) /*Brake*/)

typedef struct __attribute__((packed)) SlaveCommand {
    uint8_t  header;
    uint16_t buttons;
    uint16_t throttle;
    uint16_t retarder;
    uint16_t rpm;
    uint8_t  engineVolume;
    uint8_t  faultFlags;
    uint8_t  gear;
    uint8_t  checksum;
} SlaveCommand;

// Must match truck_master_esp32.ino
#define GEAR_R2       0
#define GEAR_R1       1
#define GEAR_NEUTRAL  2
#define GEAR_FIRST    3
#define NUM_GEARS     6
static const float GEAR_PITCH_SCALE[NUM_GEARS] = {1.0f, 0.85f, 0.72f, 0.60f, 0.50f, 0.42f};

#define REVERSE_PITCH_RATIO  0.95f
#define LP_ALPHA_REVERSE     0.7f
#define LP_ALPHA_REV_LAYER   1.0f  // 1.0 = bypass low-pass

static SlaveCommand cmd = {};
static uint32_t lastCmdMs = 0;
static uint8_t slaveFaults = 0;

// Shared state: Core 0 (serial/lights/smoke) -> Core 1 (audio)
static SemaphoreHandle_t audioDataMutex;
static volatile uint16_t sharedRpm           = 0;
static volatile uint16_t sharedThrottle      = THROTTLE_CENTER;
static volatile uint16_t sharedRetarder      = 0;
static volatile uint8_t  sharedEngineVolume  = 0;
static volatile bool     sharedCommsOk       = false;
static volatile uint16_t sharedButtons       = 0;
static volatile bool     sharedEngineStarted = false;
static volatile uint8_t  sharedGear          = GEAR_NEUTRAL;

// Turn-signal sweep animation (U302: L4..L1 = bits 7..4, R4..R1 = bits 3..0)
#define INDICATOR_STEP_MS 150
static uint8_t indFrame = 0;
static uint32_t lastIndMs = 0;
static const uint8_t L_FRAMES[] = { 0x00, 0x10, 0x30, 0x70, 0xF0 };
static const uint8_t R_FRAMES[] = { 0x00, 0x01, 0x03, 0x07, 0x0F };

static void buildWavetables() {}

static inline int16_t readTableInterp(const int16_t* table, int len, float pos) {
    int i0 = (int)pos;
    int i1 = i0 + 1; if (i1 >= len) i1 = 0;
    float frac = pos - (float)i0;
    return (int16_t)((float)table[i0] * (1.0f - frac) + (float)table[i1] * frac);
}

#define AUDIO_BUF_SAMPLES 256
static int16_t audioBuf[AUDIO_BUF_SAMPLES * 2];  // Stereo interleaved (L=R)

static float   idlePhase   = 0.0f;
static float   revPhase    = 0.0f;
static float   hornPhase   = 0.0f;
static float   audioFreqHz = 80.0f;
static float   masterGain  = 0.0f;
static float   lpRevState      = 0.0f;
static float   lpRevLayerState = 0.0f;
static float   retarderPhase = 0.0f;
static float   retarderGain  = 0.0f;

// Pitch transient on gear change
#define SHIFT_UP_DIP_HZ    -25.0f
#define SHIFT_DOWN_BLIP_HZ  35.0f
#define SHIFT_TRANSIENT_DECAY 0.92f
static float   shiftTransientHz = 0.0f;

// One-shot sample player (start, stop, shift, airbrake, parking brake)
static const int16_t* oneShotTable    = nullptr;
static int             oneShotLen     = 0;
static int             oneShotPos     = -1;
static float           oneShotPhase   = 0.0f;
static float           oneShotStep    = 1.0f;
static float           oneShotGain    = 1.0f;

#define START_GAIN      1.5f
#define SHIFT_GAIN      0.8f
#define HORN_GAIN       1.4f
#define AIRBRAKE_GAIN   1.0f
#define PARKBRAKE_GAIN  1.0f

static inline void triggerOneShot(const int16_t* table, int len,
                                  float nativeSampleRate = 0.0f, float gain = 1.0f) {
    oneShotTable = table;
    oneShotLen   = len;
    oneShotPhase = 0.0f;
    oneShotPos   = 0;
    oneShotGain  = gain;
    oneShotStep  = (nativeSampleRate > 0.0f)
                   ? (nativeSampleRate / (float)I2S_SAMPLE_RATE)
                   : 1.0f;
}

static float hornGain     = 0.0f;
#define HORN_PITCH_RATIO  1.0f

enum EngineSeqState : uint8_t { SEQ_NONE = 0, SEQ_STARTING, SEQ_STOPPING };
static EngineSeqState engineSeq = SEQ_NONE;
#define SHUTDOWN_DURATION_S  0.8f
static float engineSeqElapsed = 0.0f;

static void hct595Write(uint8_t u301_lights, uint8_t u302_indicators) {
    digitalWrite(HC595_NOE, HIGH);
    shiftOut(HC595_SER, HC595_SRCLK, MSBFIRST, u301_lights);
    shiftOut(HC595_SER, HC595_SRCLK, MSBFIRST, u302_indicators);
    digitalWrite(HC595_RCLK, HIGH); delayMicroseconds(1);
    digitalWrite(HC595_RCLK, LOW); digitalWrite(HC595_NOE, LOW);
}

// 3-byte trailer frame at 20 Hz: [0xA5][lights][0xA5 ^ lights]
static void trailerSend(uint8_t lights) {
    static uint32_t lastTrlMs = 0;
    uint32_t t = (uint32_t)millis();
    if (t - lastTrlMs < 50) return;
    lastTrlMs = t;
    uint8_t pkt[3] = { 0xA5, lights, (uint8_t)(0xA5 ^ lights) };
    TRAILER_SERIAL.write(pkt, sizeof(pkt));
}

// Use stereo L=R instead of ONLY_LEFT; legacy ESP-IDF mono mode can stall i2s_write()
static void i2sInit() {
    i2s_config_t cfg = {};
    cfg.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX);
    cfg.sample_rate = I2S_SAMPLE_RATE; cfg.bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT;
    cfg.channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT; cfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
    cfg.dma_buf_count = 8; cfg.dma_buf_len = 64; cfg.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1;
    i2s_driver_install(I2S_PORT, &cfg, 0, nullptr);
    i2s_pin_config_t pins = { .bck_io_num = I2S_BCK, .ws_io_num = I2S_LRCK, .data_out_num = I2S_DIN, .data_in_num = I2S_PIN_NO_CHANGE };
    i2s_set_pin(I2S_PORT, &pins); i2s_zero_dma_buffer(I2S_PORT);
}

// Real-time wavetable mixer (idle/rev crossfade + additive horn/retarder + one-shots)
static void audioUpdate(uint16_t rpm, uint16_t throttle, uint8_t volume, uint16_t retarder,
                         bool engineStarted, uint16_t buttons, uint8_t gear) {

    // Hold start/stop state until the active one-shot finishes
    static bool prevEngineStarted = false;
    bool engineStartedEff = engineStarted;
    if (engineSeq == SEQ_STARTING) engineStartedEff = true;
    if (engineSeq == SEQ_STOPPING) engineStartedEff = false;

    if (engineStartedEff && !prevEngineStarted) {
        engineSeq = SEQ_STARTING;
        engineSeqElapsed = 0.0f;
        triggerOneShot(startTable, START_TABLE_LEN, (float)START_NATIVE_SAMPLE_RATE, START_GAIN);
    }
    if (!engineStartedEff && prevEngineStarted) {
        engineSeq = SEQ_STOPPING;
        engineSeqElapsed = 0.0f;
        masterGain = 0.0f;
        triggerOneShot(stopTable, STOP_TABLE_LEN, (float)STOP_NATIVE_SAMPLE_RATE, START_GAIN);
    }
    prevEngineStarted = engineStartedEff;

    static uint16_t prevButtons = 0;
    bool upshiftEdge   = (buttons & (1u << BTN_UPSHIFT))   && !(prevButtons & (1u << BTN_UPSHIFT));
    bool downshiftEdge = (buttons & (1u << BTN_DOWNSHIFT)) && !(prevButtons & (1u << BTN_DOWNSHIFT));
    prevButtons = buttons;
    if (upshiftEdge && engineStarted) {
        triggerOneShot(shiftTable, SHIFT_TABLE_LEN, (float)SHIFT_NATIVE_SAMPLE_RATE, SHIFT_GAIN);
        shiftTransientHz = SHIFT_UP_DIP_HZ;
    }
    if (downshiftEdge && engineStarted) {
        triggerOneShot(shiftTable, SHIFT_TABLE_LEN, (float)SHIFT_NATIVE_SAMPLE_RATE, SHIFT_GAIN);
        shiftTransientHz = SHIFT_DOWN_BLIP_HZ;
    }

    // Parking brake triggers on both edges
    static bool prevParkBrake = false;
    bool parkBrake = (buttons & (1u << BTN_PARKING_BRAKE)) != 0;
    if (parkBrake != prevParkBrake && engineStarted) {
        triggerOneShot(parkBrakeTable, PARKBRAKE_TABLE_LEN, (float)PARKBRAKE_NATIVE_SAMPLE_RATE, PARKBRAKE_GAIN);
    }
    prevParkBrake = parkBrake;

    // Air brake vents on pedal release; skip if parking brake sound owns the one-shot slot
    static bool prevBraking = false;
    bool braking = (((int32_t)throttle - (int32_t)THROTTLE_CENTER) < -(int32_t)THROTTLE_DEADBAND);
    bool parkSoundBusy = (oneShotPos >= 0 && oneShotTable == parkBrakeTable);
    if (prevBraking && !braking && engineStarted && !parkSoundBusy) {
        triggerOneShot(airBrakeTable, AIRBRAKE_TABLE_LEN, (float)AIRBRAKE_NATIVE_SAMPLE_RATE, AIRBRAKE_GAIN);
    }
    prevBraking = braking;

    float targetHz, targetGain, crossfade;
    bool  inReverse = false;

    if (engineSeq == SEQ_STARTING) {
        // Overlap idle fade-in with the last ~500 ms (8000 samples) of startTable
        targetHz  = VENGINE_IDLE_HZ;
        crossfade = 0.0f;
        if (oneShotPos < 0) {
            engineSeq = SEQ_NONE;
            if (masterGain < (volume / 100.0f) * 0.5f) masterGain = (volume / 100.0f) * 0.5f;
            targetGain = volume / 100.0f;
        } else if (oneShotLen - oneShotPos < 8000) {
            targetGain = volume / 100.0f;
        } else {
            targetGain = 0.0f;
        }

    } else if (engineSeq == SEQ_STOPPING) {
        targetHz   = VENGINE_IDLE_HZ;
        targetGain = 0.0f;
        crossfade  = 0.0f;
        if (oneShotPos < 0) engineSeq = SEQ_NONE;

    } else if (!engineStarted) {
        targetHz   = VENGINE_IDLE_HZ;
        targetGain = 0.0f;
        crossfade  = 0.0f;

    } else {
        int32_t thrDev = (int32_t)throttle - THROTTLE_CENTER;
        float   thrMag = throttleMagNorm(throttle);
        targetGain = volume / 100.0f;

        if (gear <= GEAR_R1) {
            float revAccel = (thrDev > THROTTLE_DEADBAND)
                ? constrain((float)(thrDev) / (float)(THROTTLE_MAX - THROTTLE_CENTER), 0.0f, 1.0f)
                : 0.0f;
            targetHz  = VENGINE_IDLE_HZ * REVERSE_PITCH_RATIO + revAccel * 50.0f;
            crossfade = 0.0f;
            inReverse = true;

        } else if (gear == GEAR_NEUTRAL) {
            if (thrDev > THROTTLE_DEADBAND) {
                targetHz  = VENGINE_IDLE_HZ + thrMag * VENGINE_RPM_RANGE_HZ * 0.6f
                            + thrMag * VENGINE_THR_BLIP_HZ;
                crossfade = fminf(1.0f, thrMag * 1.5f);
            } else {
                targetHz  = VENGINE_IDLE_HZ;
                crossfade = 0.0f;
            }
#if !ENABLE_REV_LAYER
            crossfade = 0.0f;
#endif

        } else {
            float rpmN_real = constrain(rpm, 0, (int)VENGINE_MAX_RPM) / VENGINE_MAX_RPM;
            float gearScale = GEAR_PITCH_SCALE[constrain((int)gear - GEAR_FIRST, 0, NUM_GEARS - 1)];
            float rpmN = rpmN_real * gearScale;

            float thrBlip;
            if (thrDev > THROTTLE_DEADBAND) {
                crossfade = fminf(1.0f, thrMag * 2.0f);  // Full rev by 50% throttle
                thrBlip   = thrMag * VENGINE_THR_BLIP_HZ;
            } else if (thrDev < -THROTTLE_DEADBAND) {
                crossfade = thrMag * 0.35f;
                thrBlip   = -thrMag * (VENGINE_THR_BLIP_HZ * 0.5f);
            } else {
                crossfade = 0.0f; thrBlip = 0.0f;
            }
#if !ENABLE_REV_LAYER
            crossfade = 0.0f;
#endif

            targetHz = VENGINE_IDLE_HZ + rpmN * VENGINE_RPM_RANGE_HZ + thrBlip;

            float retN = retarder / 1023.0f;
            if (retN > 0.1f) {
                float floorHz = VENGINE_IDLE_HZ + rpmN * VENGINE_RPM_RANGE_HZ * 0.6f;
                if (targetHz < floorHz) targetHz = floorHz;
            }
        }
    }

    shiftTransientHz *= SHIFT_TRANSIENT_DECAY;
    if (fabsf(shiftTransientHz) < 0.5f) shiftTransientHz = 0.0f;

    audioFreqHz += ((targetHz + shiftTransientHz) - audioFreqHz) * 0.1f;
    float rateMultiplier  = audioFreqHz / VENGINE_IDLE_HZ;
    float idlePhaseStep   = rateMultiplier * ((float)IDLE_NATIVE_SAMPLE_RATE  / (float)I2S_SAMPLE_RATE);
    float revPhaseStep    = (audioFreqHz / VENGINE_REV_HZ) * ((float)REVMID_NATIVE_SAMPLE_RATE / (float)I2S_SAMPLE_RATE);
    float hornPhaseStep   = HORN_PITCH_RATIO * ((float)HORN_NATIVE_SAMPLE_RATE / (float)I2S_SAMPLE_RATE);
    float retarderPhStep  = (float)RETARDER_NATIVE_SAMPLE_RATE / (float)I2S_SAMPLE_RATE;

    bool hornActive = (buttons & (1u << BTN_HORN)) != 0;
    float hornTargetGain = hornActive ? (HORN_GAIN * volume / 100.0f) : 0.0f;

    float retN = retarder / 1023.0f;
    float retarderTargetGain = (retN > 0.1f) ? (retN * volume / 100.0f) : 0.0f;

    for (int i = 0; i < AUDIO_BUF_SAMPLES; i++) {
        masterGain += (targetGain  - masterGain)  * 0.003f;
        hornGain   += (hornTargetGain - hornGain) * 0.1f;

        int16_t idleS    = readTableInterp(idleTable, IDLE_TABLE_LEN, idlePhase);
        int16_t revS_raw = readTableInterp(revMidTable, REVMID_TABLE_LEN, revPhase);
        lpRevLayerState += ((float)revS_raw - lpRevLayerState) * LP_ALPHA_REV_LAYER;
        int16_t revS = (int16_t)lpRevLayerState;
        float mixed = (float)idleS * (1.0f - crossfade) + (float)revS * crossfade;
        int32_t s32 = (int32_t)(mixed * masterGain);

        if (oneShotPos >= 0) {
            int idx = (int)oneShotPhase;
            if (idx < oneShotLen) {
                int idx1 = idx + 1; if (idx1 >= oneShotLen) idx1 = oneShotLen - 1;
                float frac = oneShotPhase - (float)idx;
                int16_t osS = (int16_t)((float)oneShotTable[idx] * (1.0f - frac) +
                                        (float)oneShotTable[idx1] * frac);
                s32 += (int32_t)((float)osS * oneShotGain * (volume / 100.0f));
                oneShotPhase += oneShotStep;
                oneShotPos = (int)oneShotPhase;
                if (oneShotPos >= oneShotLen) { oneShotPos = -1; oneShotPhase = 0.0f; }
            } else {
                oneShotPos = -1; oneShotPhase = 0.0f;
            }
        }

        if (hornGain > 0.001f) {
            int16_t hornS = readTableInterp(hornTable, HORN_TABLE_LEN, hornPhase);
            s32 += (int32_t)((float)hornS * hornGain);
        }

        retarderGain += (retarderTargetGain - retarderGain) * 0.003f;
        if (retarderGain > 0.001f) {
            int16_t retS = readTableInterp(retarderTable, RETARDER_TABLE_LEN, retarderPhase);
            s32 += (int32_t)((float)retS * retarderGain);
        }

        int16_t s16 = (int16_t)constrain(s32, -32000, 32000);

        if (inReverse) {
            lpRevState += ((float)s16 - lpRevState) * LP_ALPHA_REVERSE;
            s16 = (int16_t)lpRevState;
        }

        audioBuf[i * 2]     = s16;
        audioBuf[i * 2 + 1] = s16;

        idlePhase += idlePhaseStep;
        if (idlePhase >= IDLE_TABLE_LEN) idlePhase -= IDLE_TABLE_LEN;

        revPhase += revPhaseStep;
        if (revPhase >= REVMID_TABLE_LEN) revPhase -= REVMID_TABLE_LEN;

        hornPhase += hornPhaseStep;
        if (hornPhase >= HORN_TABLE_LEN) hornPhase -= HORN_TABLE_LEN;

        retarderPhase += retarderPhStep;
        if (retarderPhase >= RETARDER_TABLE_LEN) retarderPhase -= RETARDER_TABLE_LEN;
    }

    size_t written = 0;
    i2s_write(I2S_PORT, audioBuf, sizeof(audioBuf), &written, portMAX_DELAY);
}

static bool parseMasterSerial() {
    bool gotCmd = false; static uint8_t rxBuf[sizeof(SlaveCommand)], rxIdx = 0;
    while (MASTER_SERIAL.available()) {
        uint8_t b = MASTER_SERIAL.read();
        if (rxIdx == 0 && b != 0xAA) continue;
        rxBuf[rxIdx++] = b;
        if (rxIdx == sizeof(SlaveCommand)) {
            rxIdx = 0; uint8_t cs = 0;
            for (uint8_t i = 1; i < sizeof(SlaveCommand) - 1; i++) cs ^= rxBuf[i];
            if (cs == rxBuf[sizeof(SlaveCommand) - 1]) { memcpy(&cmd, rxBuf, sizeof(SlaveCommand)); lastCmdMs = millis(); gotCmd = true; }
        }
    }
    return gotCmd;
}

// 4-byte reply to master: [0xBB][faultFlags][heapKB_lo][heapKB_hi]
static void sendFaultReply() {
    uint16_t heapKB = (uint16_t)(ESP.getFreeHeap() / 1024);
    MASTER_SERIAL.write((uint8_t)0xBB);
    MASTER_SERIAL.write(slaveFaults);
    MASTER_SERIAL.write((uint8_t)(heapKB & 0xFF));
    MASTER_SERIAL.write((uint8_t)(heapKB >> 8));
}

// Core 0: UART bridge, lighting shift registers, smoke generator
static void core0Task(void* param) {
    for (;;) {
        uint32_t now = millis();
        bool newCmd = parseMasterSerial();

#ifdef DEBUG_ENABLE
        static uint32_t lastDebugMs = 0;
        bool doDebug = (now - lastDebugMs >= 500);
        if (doDebug) {
            lastDebugMs = now;
            Serial.printf("[SLAVE] Thr: %4d | Ret: %4d | RPM: %4d | Vol: %3d | Gear: %d | Btn: ",
                           cmd.throttle, cmd.retarder, cmd.rpm, cmd.engineVolume, cmd.gear);
            for(int i=13; i>=0; i--) Serial.print((cmd.buttons >> i) & 1);
            Serial.println();
        }
#endif

        bool commsOk = (lastCmdMs > 0) && ((now - lastCmdMs) <= 800);

        if (!commsOk) {
            hct595Write(0, 0); ledcWrite(SMOKE_ELEMENT_PIN, 0); ledcWrite(SMOKE_BLOWER_PIN, 0);
            digitalWrite(HIGH_BEAM_PIN, LOW);

            xSemaphoreTake(audioDataMutex, portMAX_DELAY);
            sharedCommsOk = false;
            sharedEngineStarted = false;
            xSemaphoreGive(audioDataMutex);

            if (newCmd || (now % 200 < 5)) { sendFaultReply(); }
            vTaskDelay(pdMS_TO_TICKS(5));
            continue;
        }

        if (digitalRead(TPS_FAULT_PIN) == LOW) slaveFaults |= 0x03; else slaveFaults &= ~0x03;

        bool engineStarted = (cmd.buttons & (1u << BTN_START_STOP)) != 0;

        // Keep amp enabled (U301 bit 5) for 5.5 s after stop so stopTable plays out
        static bool  prevEngStartC0        = false;
        static uint32_t audioGraceUntil   = 0;
        static uint32_t smokeBoostUntil   = 0;
        static uint32_t blowerStartAt     = 0;
        static uint32_t blowerKickUntil   = 0;
        static bool     prevSmokeActive   = false;
        if (!prevEngStartC0 && engineStarted)  smokeBoostUntil  = now + SMOKE_START_BOOST_MS;
        if (prevEngStartC0  && !engineStarted && cmd.engineVolume > 0) audioGraceUntil = now + 5500;
        prevEngStartC0 = engineStarted;
        bool audioGrace    = (now < audioGraceUntil);
        bool smokeStarting = (now < smokeBoostUntil);
        bool smokeEnabled = (cmd.buttons & (1u << BTN_SMOKE_ENABLE)) != 0;
        bool smokeActive  = engineStarted && smokeEnabled;
        if (!prevSmokeActive && smokeActive) {
            blowerStartAt   = now + SMOKE_BLOWER_DELAY_MS;
            blowerKickUntil = blowerStartAt + SMOKE_BLOWER_KICK_MS;
        }
        if (prevSmokeActive && !smokeActive) { blowerStartAt = 0; blowerKickUntil = 0; }
        prevSmokeActive = smokeActive;

        bool isReverse = (cmd.gear <= GEAR_R1);
        int32_t thrDevBrk = (int32_t)cmd.throttle - (int32_t)THROTTLE_CENTER;
        bool isBrake  = (thrDevBrk < -(int32_t)THROTTLE_DEADBAND) || (cmd.retarder > 100);
        bool audioOn  = (cmd.engineVolume > 0);
        bool flashHeld = (cmd.buttons & (1u << BTN_FLASH)) != 0;
        if (now - lastIndMs >= INDICATOR_STEP_MS) { lastIndMs = now; indFrame = (indFrame + 1) % 5; }
        bool hz  = (cmd.buttons & (1u << BTN_HAZARD)) != 0;
        bool lft = (cmd.buttons & (1u << BTN_INDICATOR_L)) != 0;
        bool rgt = (cmd.buttons & (1u << BTN_INDICATOR_R)) != 0;
        if (!(hz || lft || rgt)) indFrame = 0;
        uint8_t u302 = 0;
        if (hz || lft) u302 |= L_FRAMES[indFrame];
        if (hz || rgt) u302 |= R_FRAMES[indFrame];
        uint8_t trailerLights = 0;
        if (cmd.buttons & (1u << BTN_POS_LIGHTS)) trailerLights |= TRL_POS_LIGHTS;
        if (cmd.buttons & (1u << BTN_LOW_BEAM))   trailerLights |= TRL_LOW_BEAM;
        if (cmd.buttons & (1u << BTN_FOG_LIGHTS)) trailerLights |= TRL_FOG;
        if (isBrake)     trailerLights |= TRL_BRAKE;
        if (isReverse)   trailerLights |= TRL_REVERSE;
        if (u302 & 0xF0) trailerLights |= TRL_IND_LEFT;
        if (u302 & 0x0F) trailerLights |= TRL_IND_RIGHT;

        if (!engineStarted) {
            ledcWrite(SMOKE_ELEMENT_PIN, 0);
            ledcWrite(SMOKE_BLOWER_PIN, 0);
            digitalWrite(HIGH_BEAM_PIN, LOW);
            uint8_t u301g = audioGrace ? (1u << 5) : 0;
            hct595Write(u301g, 0);

            xSemaphoreTake(audioDataMutex, portMAX_DELAY);
            sharedRpm = cmd.rpm; sharedThrottle = cmd.throttle; sharedRetarder = cmd.retarder;
            sharedEngineVolume = cmd.engineVolume; sharedCommsOk = true;
            sharedButtons = cmd.buttons; sharedEngineStarted = false; sharedGear = cmd.gear;
            xSemaphoreGive(audioDataMutex);

            if (newCmd) { sendFaultReply(); }
            trailerSend(trailerLights);
            vTaskDelay(pdMS_TO_TICKS(5));
            continue;
        }

        // U301 outputs
        uint8_t u301 = 0;
        if (cmd.buttons & (1u << BTN_LOW_BEAM))   u301 |= (1u << 0);
        if (cmd.buttons & (1u << BTN_FOG_LIGHTS)) u301 |= (1u << 1);
        if ((cmd.buttons & (1u << BTN_PROJECTORS)) || flashHeld) u301 |= (1u << 2);
        if (isReverse)                            u301 |= (1u << 3);
        if (audioOn)                              u301 |= (1u << 5);
        if (cmd.buttons & (1u << BTN_POS_LIGHTS)) u301 |= (1u << 6);
        if (isBrake)                              u301 |= (1u << 7);

        // EN10V enabled by smoke, 10V lights, indicators, or high beam (not audio)
        bool highBeamActive = ((cmd.buttons & (1u << BTN_HIGH_BEAM)) || flashHeld);
        if (smokeEnabled || (u301 & U301_MASK_NEEDS_10V) != 0 || (u302 != 0) || highBeamActive)
            u301 |= (1u << 4);

#ifdef DEBUG_ENABLE
        if (doDebug) {
            Serial.printf("[SLAVE] u301=0x%02X EN10V=%d <- LowB=%d Fog=%d Proj=%d Rev=%d Audio=%d(vol=%d) DLR=%d Brake=%d\n",
                u301, (u301 >> 4) & 1,
                (int)((cmd.buttons >> BTN_LOW_BEAM) & 1), (int)((cmd.buttons >> BTN_FOG_LIGHTS) & 1),
                (int)((cmd.buttons >> BTN_PROJECTORS) & 1), (int)isReverse, (int)audioOn, cmd.engineVolume,
                (int)((cmd.buttons >> BTN_POS_LIGHTS) & 1), (int)isBrake);
        }
#endif

        hct595Write(u301, u302);
        trailerSend(trailerLights);

        digitalWrite(HIGH_BEAM_PIN, ((cmd.buttons & (1u << BTN_HIGH_BEAM)) || flashHeld) ? HIGH : LOW);

        if (smokeEnabled) {
            float thrN = throttleMagNorm(cmd.throttle);
            float rpmN = constrain(cmd.rpm, 0, (int)VENGINE_MAX_RPM) / VENGINE_MAX_RPM;
            if (smokeStarting) {
                ledcWrite(SMOKE_ELEMENT_PIN, SMOKE_PWM_MAX);
            } else {
                float elemFrac = constrain(thrN * 0.8f + rpmN * 0.2f, 0.0f, 1.0f);
                float elemMin  = SMOKE_ELEMENT_IDLE_PCT / 100.0f;
                ledcWrite(SMOKE_ELEMENT_PIN, (uint32_t)((elemMin + elemFrac * (1.0f - elemMin)) * SMOKE_PWM_MAX));
            }
            if (now < blowerStartAt) {
                ledcWrite(SMOKE_BLOWER_PIN, 0);
            } else if (now < blowerKickUntil) {
                ledcWrite(SMOKE_BLOWER_PIN, (uint32_t)(SMOKE_BLOWER_KICK_PCT / 100.0f * SMOKE_PWM_MAX));
            } else {
                float blowFrac = constrain(thrN * 0.6f + rpmN * 0.4f, 0.0f, 1.0f);
                float minDuty  = SMOKE_BLOWER_IDLE_DUTY_PCT / 100.0f;
                float maxDuty  = SMOKE_BLOWER_MAX_DUTY_PCT  / 100.0f;
                ledcWrite(SMOKE_BLOWER_PIN, (uint32_t)((minDuty + blowFrac * (maxDuty - minDuty)) * SMOKE_PWM_MAX));
            }
        } else {
            ledcWrite(SMOKE_ELEMENT_PIN, 0);
            ledcWrite(SMOKE_BLOWER_PIN, 0);
        }

        xSemaphoreTake(audioDataMutex, portMAX_DELAY);
        sharedRpm           = cmd.rpm;
        sharedThrottle      = cmd.throttle;
        sharedRetarder      = cmd.retarder;
        sharedEngineVolume  = cmd.engineVolume;
        sharedCommsOk       = true;
        sharedButtons       = cmd.buttons;
        sharedEngineStarted = true;
        sharedGear          = cmd.gear;
        xSemaphoreGive(audioDataMutex);

        if (newCmd) { sendFaultReply(); }

        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

// Core 1: isolated I2S audio synthesis so DMA stalls cannot freeze lighting
static void core1Task(void* param) {
    for (;;) {
        uint16_t rpm, throttle, retarder, buttons; uint8_t vol, gear; bool commsOk, engineStarted;

        xSemaphoreTake(audioDataMutex, portMAX_DELAY);
        rpm = sharedRpm; throttle = sharedThrottle; retarder = sharedRetarder;
        vol = sharedEngineVolume; commsOk = sharedCommsOk;
        buttons = sharedButtons; engineStarted = sharedEngineStarted; gear = sharedGear;
        xSemaphoreGive(audioDataMutex);

        audioUpdate(rpm, throttle, commsOk ? vol : 0, retarder,
                    commsOk && engineStarted, buttons, gear);
    }
}

void setup() {
    Serial.begin(115200);
    pinMode(HC595_SER, OUTPUT); pinMode(HC595_RCLK, OUTPUT); pinMode(HC595_SRCLK, OUTPUT); pinMode(HC595_NOE, OUTPUT);
    digitalWrite(HC595_NOE, HIGH); hct595Write(0, 0);
    pinMode(TPS_FAULT_PIN, INPUT_PULLUP);
    pinMode(HIGH_BEAM_PIN, OUTPUT); digitalWrite(HIGH_BEAM_PIN, LOW);
    ledcAttach(SMOKE_ELEMENT_PIN, SMOKE_ELEMENT_PWM_FREQ, SMOKE_PWM_RES); ledcWrite(SMOKE_ELEMENT_PIN, 0);
    ledcAttach(SMOKE_BLOWER_PIN, SMOKE_BLOWER_PWM_FREQ, SMOKE_PWM_RES); ledcWrite(SMOKE_BLOWER_PIN, 0);
    TRAILER_SERIAL.begin(TRAILER_BAUD, SERIAL_8N1, TRAILER_RX, TRAILER_TX);
    i2sInit(); buildWavetables(); MASTER_SERIAL.begin(MASTER_BAUD, SERIAL_8N1, MASTER_RX, MASTER_TX);

    audioDataMutex = xSemaphoreCreateMutex();
    if (!audioDataMutex) { Serial.println("[SLAVE] Mutex creation failed - halting"); while (1); }

    xTaskCreatePinnedToCore(core0Task, "lights_fum", 4096, nullptr, 2, nullptr, 0);
    xTaskCreatePinnedToCore(core1Task, "audio",       4096, nullptr, 2, nullptr, 1);
}

void loop() { vTaskDelete(nullptr); }
