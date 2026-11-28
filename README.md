# EspHondaKLine

Thu vien ESP32 giao tiep ECU Honda PGM-FI qua K-Line (L9637D) va truyen Telemetry qua ESP-NOW.

## Tinh nang
- Giao thuc K-Line 10400 bps (8-N-1)
- Khoi dong non-blocking (70ms LOW, 120ms HIGH)
- Khu echo phan cung tu IC transceiver L9637D
- Tinh checksum va giai ma bang du lieu dong co Table 0x17
- Phat va nhan goi TelemetryData qua ESP-NOW do tre cuc thap (<5ms)
- Tu dong phuc hoi ket noi khi mat tin hieu (Self-healing)

## So do noi day (ESP32-C3 & L9637D)
- L9637D Pin 1 (RX) -> ESP32 GPIO 4
- L9637D Pin 4 (TX) -> ESP32 GPIO 5
- L9637D Pin 3 (VCC) -> ESP32 3V3
- L9637D Pin 5 (GND) -> Common GND
- L9637D Pin 7 (VS) -> 12V (sau diode)
- L9637D Pin 6 (K) -> K-Line (tro keo 510 Ohm len VS)

## Cau truc TelemetryData
```cpp
struct TelemetryData {
    uint16_t rpm;          // Vong tua may (RPM)
    uint8_t  speed;        // Toc do (km/h)
    uint8_t  tps;          // Buom ga (%)
    int8_t   ect;          // Nhiet do nuoc lam mat (do C)
    int8_t   iat;          // Nhiet do khi nap (do C)
    uint16_t map;          // Ap suat co hut (kPa)
    float    batteryVolt;  // Dien ap ac quy (V)
    uint16_t injectorUs;   // Thoi gian phun xang (us)
    uint8_t  dtcCount;     // So ma loi DTC
    uint32_t timestampMs;  // Thoi gian ghi nhan (ms)
};
```
