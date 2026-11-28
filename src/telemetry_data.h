#pragma once

#include <Arduino.h>

#pragma pack(push, 1)

static const uint8_t KLINE_PACKET_MAGIC = 0xA5;

// Định danh loại gói tin trao đổi qua mạng không dây (ESP-NOW)
enum class KlinePacketType : uint8_t {
    HEARTBEAT_STATUS = 0x01,  // Trạng thái kết nối, nhịp tim Gateway
    RAW_ECU_FRAME    = 0x02,  // Dữ liệu RAW thực tế từ ECU trả về
    SEND_RAW_CMD     = 0x10,  // Lệnh RAW từ ngoài gửi tới ECU thông qua Reader
    CMD_RESPONSE     = 0x11   // Phản hồi của lệnh RAW từ ECU gửi ngược lại
};

// Cấu trúc gói tin truyền thông RAW hai chiều giữa Reader Node và Dashboard Node
struct KlinePacket {
    uint8_t  magic;          // Luôn là 0xA5 (KLINE_PACKET_MAGIC)
    uint8_t  type;           // KlinePacketType
    uint8_t  klineState;     // 0: DISCONNECTED, 1: WAKING, 2: STREAMING/CONNECTED, 3: ERROR
    uint8_t  length;         // Chiều dài thực tế của mảng raw (tối đa 64 bytes)
    uint8_t  raw[64];        // Dữ liệu frame RAW (Header + Cmd + Payload + Checksum)
    uint32_t timestampMs;    // Timestamp tại thời điểm Reader xử lý
};

// Cấu trúc dữ liệu đã giải mã để hiển thị lên Dashboard / Táp lô
struct TelemetryData {
    uint8_t  ecuConnected; // Trạng thái kết nối ECU (1: Đang đọc data, 0: Mất kết nối/Lỗi)
    uint16_t rpm;          // Engine Speed (RPM)
    uint8_t  speed;        // Vehicle Speed (km/h)
    uint8_t  tps;          // Throttle Position (%)
    int8_t   ect;          // Engine Coolant Temperature (deg C)
    int8_t   iat;          // Intake Air Temperature (deg C)
    uint16_t map;          // Manifold Absolute Pressure (kPa)
    float    batteryVolt;  // Battery Voltage (V)
    uint16_t injectorUs;   // Injector Pulse Width (us)
    uint8_t  gear;         // Số xe (0: Mo/Neutral, 1..6: Số 1..6, 0xFF: Chưa rõ)
    uint8_t  dtcCount;     // Số lượng mã lỗi động cơ DTC
    uint32_t timestampMs;  // Milliseconds timestamp
};

#pragma pack(pop)
