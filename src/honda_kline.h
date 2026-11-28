#pragma once

#include <Arduino.h>
#include <functional>
#include "telemetry_data.h"

enum class KLineState {
    DISCONNECTED,
    WAKING_IDLE,       // Giữ K-Line HIGH trong 300ms
    WAKING_LOW,        // Kéo K-Line LOW trong 70ms
    WAKING_HIGH,       // Thả K-Line HIGH trong 130ms & khởi tạo UART 10400
    HANDSHAKE_WAKEUP,  // Gửi gói FE 04 FF FF, kiểm tra Echo, chờ 200ms
    HANDSHAKE_INIT,    // Gửi gói 72 05 00 F0 99, chờ ECU phản hồi 02 04 00 FA
    SCANNING_TABLES,   // Quét các bảng 0x10..0xD1 để xác định bảng cảm biến (Table 0x17)
    STREAMING,         // Đang đọc luồng dữ liệu cảm biến định kỳ
    ERROR_RETRY        // Lỗi kết nối -> Chờ 2s rồi thử lại
};

typedef std::function<void(const TelemetryData &data)> KLineDataCallback;
typedef std::function<void(KLineState newState, KLineState oldState)> KLineStateCallback;

class HondaKLine {
public:
    HondaKLine(int rxPin = 4, int txPin = 5, uint8_t tableId = 0x11);
    ~HondaKLine();

    bool begin();
    void end();
    void update();

    bool isConnected() const { return _state == KLineState::STREAMING; }
    KLineState getState() const { return _state; }
    uint8_t getActiveTableId() const { return _tableId; }
    const TelemetryData& getLatestData() const { return _telemetry; }

    void onData(KLineDataCallback cb) { _onDataCb = cb; }
    void onStateChange(KLineStateCallback cb) { _onStateCb = cb; }

    void setTableId(uint8_t tableId) { _tableId = tableId; }
    void setQueryInterval(uint32_t intervalMs) { _queryIntervalMs = intervalMs; }
    void setRetryInterval(uint32_t intervalMs) { _retryIntervalMs = intervalMs; }
    void setResponseTimeout(uint32_t timeoutMs) { _responseTimeoutMs = timeoutMs; }

    static uint8_t calculateChecksum(const uint8_t *buffer, size_t length);
    static bool verifyChecksum(const uint8_t *buffer, size_t length);

private:
    void setState(KLineState newState);
    void startWakeup();
    bool sendFrame(const uint8_t *payload, size_t length);
    int readFrame(uint8_t *outBuffer, size_t maxLen, uint32_t timeoutMs);
    void scanTables();
    void parseTableResponse(const uint8_t *buffer, size_t length);

    int _rxPin;
    int _txPin;
    uint8_t _tableId;
    HardwareSerial *_serial;

    KLineState _state;
    TelemetryData _telemetry;

    KLineDataCallback _onDataCb;
    KLineStateCallback _onStateCb;

    uint32_t _stateTimer;
    uint32_t _lastQueryTime;
    uint32_t _queryIntervalMs;
    uint32_t _retryIntervalMs;
    uint32_t _responseTimeoutMs;
    uint8_t  _consecutiveErrors;
};
