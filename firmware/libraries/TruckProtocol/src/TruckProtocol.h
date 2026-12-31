#pragma once
#include <Arduino.h>

// Throttle joystick calibration (shared across Remote, Master, and Secondary)
#define THROTTLE_MIN        0
#define THROTTLE_CENTER     458
#define THROTTLE_MAX        1023
#define THROTTLE_DEADBAND   20

// Normalized deviation magnitude [0..1] regardless of direction
static inline float throttleMagNorm(uint16_t raw) {
    int32_t dev = (int32_t)raw - THROTTLE_CENTER;
    if (abs(dev) < THROTTLE_DEADBAND) return 0.0f;
    if (dev > 0) return constrain((float)dev / (float)(THROTTLE_MAX - THROTTLE_CENTER), 0.0f, 1.0f);
    else         return constrain((float)(-dev) / (float)(THROTTLE_CENTER - THROTTLE_MIN), 0.0f, 1.0f);
}

// Signed normalized throttle [-1..1] (positive = forward, negative = brake)
static inline float throttleNorm(uint16_t raw) {
    int32_t dev = (int32_t)raw - THROTTLE_CENTER;
    if (abs(dev) < THROTTLE_DEADBAND) return 0.0f;
    if (dev > 0) return constrain((float)dev / (float)(THROTTLE_MAX - THROTTLE_CENTER), 0.0f, 1.0f);
    else         return constrain((float)dev / (float)(THROTTLE_CENTER - THROTTLE_MIN), -1.0f, 0.0f);
}

// XOR checksum over payload bytes [1 .. len-2] (excludes header at [0] and checksum at [len-1])
static inline uint8_t xorChecksum(const uint8_t* buf, size_t len) {
    uint8_t cs = 0;
    for (size_t i = 1; i + 1 < len; i++) cs ^= buf[i];
    return cs;
}

// Radio / UART protocol button bit indices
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

// Virtual gearbox: R2(0) -> R1(1) -> N(2) -> G1(3)..G6(8)
#define GEAR_R2       0    // Reverse high (100%)
#define GEAR_R1       1    // Reverse low (20%)
#define GEAR_NEUTRAL  2
#define GEAR_FIRST    3    // G1
#define NUM_GEARS     6    // G1..G6
#define GEAR_LAST     (GEAR_FIRST + NUM_GEARS - 1)   // = 8

// Status & fault flags
#define STATUS_PARKING_BRAKE  0x01

#define FAULT_NONE            0x00
#define FAULT_TPS_DRV1        0x01
#define FAULT_TPS_DRV2        0x02
#define FAULT_MOTOR_RUNAWAY   0x04
#define FAULT_COMMS_LOSS      0x08

// UART framing headers
#define SLAVE_CMD_HEADER      0xAA
#define SLAVE_REPLY_HEADER    0xBB

// ESP-NOW: Remote -> Master
typedef struct __attribute__((packed)) RemotePacket {
    uint16_t steering;
    uint16_t throttle;
    uint16_t retarder;
    uint16_t buttons;
    uint8_t  engineVolume;
    uint8_t  seq;
} RemotePacket;

// ESP-NOW: Master -> Remote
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

// UART2: Master -> Secondary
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

// UART2: Secondary -> Master (5 bytes with XOR checksum)
typedef struct __attribute__((packed)) SlaveReply {
    uint8_t  header;
    uint8_t  faultFlags;
    uint16_t heapKB;
    uint8_t  checksum;
} SlaveReply;
