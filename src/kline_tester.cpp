#include "kline_tester.h"

static const uint8_t PAT_SYNC[]     = {0x55};
static const uint8_t PAT_WAKEUP[]   = {0xFE, 0x04, 0x72, 0x8C};
static const uint8_t PAT_INIT[]     = {0x72, 0x05, 0x00, 0xF0, 0x99};
static const uint8_t PAT_TABLE17[]  = {0x72, 0x05, 0x71, 0x17, 0x01};
static const uint8_t PAT_STRESS[]   = {0xAA, 0x55, 0x00, 0xFF, 0x12, 0x34, 0x56, 0x78};

struct TestItem {
    const char *name;
    const uint8_t *data;
    size_t length;
};

static const TestItem ITEMS[] = {
    {"Bit Sync (0x55)", PAT_SYNC, sizeof(PAT_SYNC)},
    {"Honda Wakeup", PAT_WAKEUP, sizeof(PAT_WAKEUP)},
    {"Honda Init", PAT_INIT, sizeof(PAT_INIT)},
    {"Query Table 17", PAT_TABLE17, sizeof(PAT_TABLE17)},
    {"Stress Pattern", PAT_STRESS, sizeof(PAT_STRESS)}
};
static const size_t NUM_ITEMS = sizeof(ITEMS) / sizeof(ITEMS[0]);

KLineTester::KLineTester(int rxPin, int txPin, uint32_t baudrate)
    : _rxPin(rxPin),
      _txPin(txPin),
      _baudrate(baudrate),
      _testIntervalMs(1500),
      _lastTestTime(0),
      _patternIndex(0),
      _isInitialized(false),
      _serial(nullptr),
      _totalPacketsSent(0),
      _totalPacketsSuccess(0),
      _totalPacketsFailed(0),
      _totalBytesSent(0),
      _totalBytesReceived(0) {
}

KLineTester::~KLineTester() {
    if (_serial) {
        _serial->end();
        delete _serial;
        _serial = nullptr;
    }
}

bool KLineTester::begin() {
    _serial = new HardwareSerial(1);
    if (!_serial) return false;

    _serial->begin(_baudrate, SERIAL_8N1, _rxPin, _txPin);
    _serial->setTimeout(50);

    while (_serial->available()) {
        _serial->read();
    }

    _isInitialized = true;
    _lastTestTime = millis();
    return true;
}

KLineTestResult KLineTester::sendTestPacket(const uint8_t *data, size_t length, const char *description) {
    KLineTestResult res = {false, 0, length, 0, 0};
    if (!_isInitialized || !_serial || !data || length == 0) return res;

    while (_serial->available()) _serial->read();

    _totalPacketsSent++;
    _totalBytesSent += length;

    uint32_t startMicros = micros();
    _serial->write(data, length);
    _serial->flush();

    uint8_t rxBuffer[64];
    size_t rxCount = 0;
    uint32_t waitStart = millis();
    uint32_t timeoutMs = 30 + (length * 2);

    while (rxCount < length && (millis() - waitStart < timeoutMs)) {
        if (_serial->available()) {
            rxBuffer[rxCount++] = (uint8_t)_serial->read();
        } else {
            vTaskDelay(pdMS_TO_TICKS(1));
        }
    }

    uint32_t endMicros = micros();
    res.latencyUs = (endMicros >= startMicros) ? (endMicros - startMicros) : 0;
    res.bytesReceived = rxCount;
    _totalBytesReceived += rxCount;

    size_t err = 0;
    for (size_t i = 0; i < rxCount && i < length; i++) {
        if (rxBuffer[i] != data[i]) err++;
    }
    err += (length > rxCount) ? (length - rxCount) : 0;
    res.errorCount = err;
    res.success = (err == 0 && rxCount == length);

    if (res.success) {
        _totalPacketsSuccess++;
    } else {
        _totalPacketsFailed++;
    }

    return res;
}

void KLineTester::update() {
    if (!_isInitialized) return;

    if (millis() - _lastTestTime >= _testIntervalMs) {
        _lastTestTime = millis();
        const TestItem &item = ITEMS[_patternIndex];
        sendTestPacket(item.data, item.length, item.name);
        _patternIndex = (_patternIndex + 1) % NUM_ITEMS;
    }
}

void KLineTester::printStatistics() const {
    Serial.println("--- KLineTester Stats ---");
    Serial.printf("Sent: %u, Success: %u, Failed: %u\n", _totalPacketsSent, _totalPacketsSuccess, _totalPacketsFailed);
}

void KLineTester::resetStatistics() {
    _totalPacketsSent = 0;
    _totalPacketsSuccess = 0;
    _totalPacketsFailed = 0;
    _totalBytesSent = 0;
    _totalBytesReceived = 0;
}
