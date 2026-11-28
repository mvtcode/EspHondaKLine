#pragma once

#include <Arduino.h>

struct KLineTestResult {
    bool success;
    uint32_t latencyUs;
    size_t bytesSent;
    size_t bytesReceived;
    size_t errorCount;
};

class KLineTester {
public:
    KLineTester(int rxPin = 4, int txPin = 5, uint32_t baudrate = 10400);
    ~KLineTester();

    bool begin();
    void update();
    KLineTestResult sendTestPacket(const uint8_t *data, size_t length, const char *description = nullptr);
    void printStatistics() const;
    void resetStatistics();
    void setTestInterval(uint32_t intervalMs) { _testIntervalMs = intervalMs; }

private:
    int _rxPin;
    int _txPin;
    uint32_t _baudrate;
    uint32_t _testIntervalMs;
    uint32_t _lastTestTime;
    uint8_t  _patternIndex;
    bool _isInitialized;

    HardwareSerial *_serial;

    uint32_t _totalPacketsSent;
    uint32_t _totalPacketsSuccess;
    uint32_t _totalPacketsFailed;
    uint32_t _totalBytesSent;
    uint32_t _totalBytesReceived;
};
