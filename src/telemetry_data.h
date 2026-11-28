#pragma once

#include <Arduino.h>

#pragma pack(push, 1)
struct TelemetryData {
    uint8_t  ecuConnected; // Trạng thái kết nối ECU (1: Đang kết nối & đọc data, 0: Mất kết nối/Lỗi K-Line)
    uint16_t rpm;          // Engine Speed (RPM)
    uint8_t  speed;        // Vehicle Speed (km/h)
    uint8_t  tps;          // Throttle Position (%)
    int8_t   ect;          // Engine Coolant Temperature (deg C)
    int8_t   iat;          // Intake Air Temperature (deg C)
    uint16_t map;          // Manifold Absolute Pressure (kPa)
    float    batteryVolt;  // Battery Voltage (V)
    uint16_t injectorUs;   // Injector Pulse Width (us)
    uint8_t  dtcCount;     // Diagnostic Trouble Codes count
    uint32_t timestampMs;  // Milliseconds timestamp
};
#pragma pack(pop)
