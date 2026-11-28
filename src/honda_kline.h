#pragma once

#include <Arduino.h>
#include <functional>
#include "telemetry_data.h"

enum class KLineState {
    DISCONNECTED,
    WAKING_LOW,
    WAKING_HIGH,
    HANDSHAKE_WAKEUP,
    HANDSHAKE_INIT,
    STREAMING,
    ERROR_RETRY
};

typedef std::function<void(const TelemetryData &data)> KLineDataCallback;
typedef std::function<void(KLineState newState, KLineState oldState)> KLineStateCallback;

class HondaKLine {
public:
    HondaKLine(int rxPin = 4, int txPin = 5, uint8_t tableId = 0x10);
    ~HondaKLine();

    bool begin();
    void end();
    void update();

    bool isConnected() const { return _state == KLineState::STREAMING; }
    KLineState getState() const { return _state; }
    const TelemetryData& getLatestData() const { return _telemetry; }

    void onData(KLineDataCallback cb) { _onDataCb = cb; }
    void onStateChange(KLineStateCallback cb) { _onStateCb = cb; }

    void setQueryInterval(uint32_t intervalMs) { _queryIntervalMs = intervalMs; }
    void setRetryInterval(uint32_t intervalMs) { _retryIntervalMs = intervalMs; }
    void setResponseTimeout(uint32_t timeoutMs) { _responseTimeoutMs = timeoutMs; }

    static uint8_t calculateChecksum(const uint8_t *buffer, size_t length);
    static bool verifyChecksum(const uint8_t *buffer, size_t length);

private:
    void setState(KLineState newState);
    void startWakeup();
    bool sendPacket(const uint8_t *payload, size_t length);
    bool readPacket(uint8_t *outBuffer, size_t &outLength, size_t expectedMinLen, uint32_t timeoutMs);
    void discardEcho(size_t count, uint32_t timeoutMs);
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
