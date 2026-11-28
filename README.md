# EspHondaKLine

Thư viện Arduino / PlatformIO chuyên dụng cho **ESP32 / ESP32-C3 / ESP32-S3** để giao tiếp với **ECU xe máy Honda PGM-FI (Keihin / Shindengen)** qua chuẩn chẩn đoán **K-Line (L9637D)** và truyền thông số không dây qua **ESP-NOW** độ trễ cực thấp (<3ms).

Thư viện hỗ trợ mô hình **Cầu nối Không dây Thông minh (Intelligent RAW Bridge)**: Thiết bị đọc (Reader Node) có thể hạ xung nhịp CPU 80MHz và đóng kín trên xe, chuyển tiếp nguyên vẹn dữ liệu RAW 2 chiều giữa ECU và Dashboard / Thiết bị bên ngoài.

---

## 🚀 Tính năng nổi bật

- **Tương thích đa dòng xe Honda PGM-FI:**
  - **Honda Winner X v4 / CBR150 / Sonic 150:** Bảng dữ liệu chính **Table `0x11`** (25 bytes), **Table `0x20`** (8 bytes) và **Table `0xD1`** (11 bytes).
  - **Honda Air Blade 125 (2023) / Lead / Vario:** Bảng dữ liệu chính **Table `0x17`** (24 bytes).
- **Cầu nối RAW hai chiều (Bi-directional RAW Bridge):**
  - Reader bắt các frame RAW từ ECU và bắn ngay qua ESP-NOW dạng gói `KlinePacket` (`RAW_ECU_FRAME`).
  - Hỗ trợ thiết bị ngoài gửi lệnh RAW (`SEND_RAW_CMD`) đẩy trực tiếp tới ECU và nhận kết quả phản hồi (`CMD_RESPONSE`).
- **Quét luân phiên đa bảng thời gian thực (Multi-table Cycling):**
  - Tự động quét nối tiếp Table `0x11`, `0x20`, `0xD1` để cập nhật đồng thời cả thông số động cơ, tốc độ và cấp số.
- **Tối ưu năng lượng & Nhiệt độ:**
  - Hoạt động mượt mà ở xung nhịp CPU **80MHz** trên ESP32-C3, giúp chip chạy cực mát khi nằm trong hộp kín.
- **Triệt tiêu Echo phần cứng (Hardware Echo Filter):**
  - Tự động nhận diện và loại bỏ tiếng vọng phản hồi trên đường truyền Half-Duplex 1 dây.
- **Tự phục hồi thông minh (Non-blocking Self-Healing):**
  - Tự động thử lại chu trình Wake-up & Handshake khi mất kết nối hoặc tắt khóa điện mà không làm treo hệ thống.

---

## 🔌 Sơ đồ kết nối phần cứng (ESP32-C3 & L9637D)

| Chân L9637D | Tín hiệu | Kết nối vi điều khiển / Xe máy | Ghi chú kỹ thuật |
| :--- | :--- | :--- | :--- |
| **Pin 1 (RX)** | RX Out | **ESP32 GPIO 4** | Mức logic 3.3V an toàn (do cấp VCC 3.3V) |
| **Pin 4 (TX)** | TX In  | **ESP32 GPIO 5** | Mức logic 3.3V từ ESP32 |
| **Pin 3 (VCC)**| Logic VCC | **ESP32 3V3** | Dùng nguồn 3.3V từ ESP32 để đồng mức logic |
| **Pin 5 (GND)**| Ground | **GND chung** | Nối chung Mass với bình ắc quy xe |
| **Pin 7 (VS)** | Nguồn nuôi | **12V sau khóa (sau diode)** | Nguồn 12V xe qua diode 1N4007 / SS14 |
| **Pin 6 (K)**  | Đường K | **Dây K-Line giắc DLC** | Trở kéo $510\,\Omega$ lên chân 7 ($V_S$) |

---

## 📦 Cấu trúc dữ liệu

### 1. Gói tin truyền thông RAW qua ESP-NOW (`KlinePacket`):
```cpp
struct KlinePacket {
    uint8_t  magic;          // 0xA5 (KLINE_PACKET_MAGIC)
    uint8_t  type;           // RAW_ECU_FRAME (0x02), SEND_RAW_CMD (0x10), CMD_RESPONSE (0x11), HEARTBEAT (0x01)
    uint8_t  klineState;     // Trạng thái kết nối K-Line
    uint8_t  length;         // Chiều dài dữ liệu RAW thực tế (0 - 64 bytes)
    uint8_t  raw[64];        // Frame thô nhận từ ECU hoặc gửi tới ECU
    uint32_t timestampMs;    // Timestamp của Gateway
};
```

### 2. Dữ liệu đã giải mã (`TelemetryData`):
```cpp
struct TelemetryData {
    uint8_t  ecuConnected; // Trạng thái kết nối ECU (1: Kết nối, 0: Mất kết nối)
    uint16_t rpm;          // Vòng tua máy (RPM)
    uint8_t  speed;        // Tốc độ xe (km/h)
    uint8_t  tps;          // Độ mở bướm ga (%)
    int8_t   ect;          // Nhiệt độ nước làm mát động cơ (°C)
    int8_t   iat;          // Nhiệt độ khí nạp (°C)
    uint16_t map;          // Áp suất cổ hút khí nạp (kPa)
    float    batteryVolt;  // Điện áp bình ắc quy (V)
    uint16_t injectorUs;   // Thời gian mở kim phun (us)
    uint8_t  gear;         // Cấp số (0: Mo/N, 1..6: Số 1..6)
    uint8_t  dtcCount;     // Số mã lỗi động cơ
    uint32_t timestampMs;  // Thời gian ghi nhận
};
```

---

## 💻 Hướng dẫn sử dụng nhanh

### 1. Thiết bị Reader (Bridge Node):
```cpp
#include <EspHondaKLine.h>

HondaKLine kline(4, 5);      // RX=GPIO 4, TX=GPIO 5
EspNowService espNow;

void setup() {
    setCpuFrequencyMhz(80);  // Chạy 80MHz cực mát
    espNow.begin();

    // Bắn dữ liệu RAW từ ECU sang Dashboard
    kline.onRawFrame([](const uint8_t *raw, size_t length) {
        KlinePacket pkt = {};
        pkt.magic = KLINE_PACKET_MAGIC;
        pkt.type = (uint8_t)KlinePacketType::RAW_ECU_FRAME;
        pkt.length = length;
        memcpy(pkt.raw, raw, length);
        espNow.sendPacket(pkt);
    });

    kline.begin();
}

void loop() {
    kline.update();
}
```

### 2. Thiết bị Dashboard (Receiver Node):
```cpp
#include <EspHondaKLine.h>

EspNowService espNow;
TelemetryData telemetry;

void setup() {
    espNow.onPacket([](const KlinePacket &pkt) {
        if (pkt.type == (uint8_t)KlinePacketType::RAW_ECU_FRAME) {
            // Bóc tách dữ liệu RAW
            HondaKLine::parseTelemetryFromRaw(pkt.raw, pkt.length, telemetry);
            Serial.printf("RPM: %u | Speed: %u km/h | Bat: %.1fV\n",
                          telemetry.rpm, telemetry.speed, telemetry.batteryVolt);
        }
    });
    espNow.begin();
}

void loop() {
    // Vẽ UI lên màn hình OLED / LCD
}
```

---

## 👨‍💻 Tác giả & Bản quyền

- **Tác giả:** [Mạc Tân](https://github.com/mvtcode)
- **Giấy phép:** MIT License
