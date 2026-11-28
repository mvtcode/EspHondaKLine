#include "honda_kline.h"

#ifndef LOG_D
  #define LOG_D(tag, fmt, ...) Serial.printf("[%s][DEBUG] " fmt "\n", tag, ##__VA_ARGS__)
#endif
#ifndef LOG_I
  #define LOG_I(tag, fmt, ...) Serial.printf("[%s] " fmt "\n", tag, ##__VA_ARGS__)
#endif
#ifndef LOG_W
  #define LOG_W(tag, fmt, ...) Serial.printf("[%s][WARN] " fmt "\n", tag, ##__VA_ARGS__)
#endif
#ifndef LOG_E
  #define LOG_E(tag, fmt, ...) Serial.printf("[%s][ERROR] " fmt "\n", tag, ##__VA_ARGS__)
#endif

static const char *TAG = "HondaKLine";

static const uint8_t CMD_WAKEUP_REQ[] = {0xFE, 0x04, 0x72, 0x8C};
static const uint8_t CMD_INIT_REQ[]   = {0x72, 0x05, 0x00, 0xF0, 0x99};

HondaKLine::HondaKLine(int rxPin, int txPin, uint8_t tableId)
    : _rxPin(rxPin),
      _txPin(txPin),
      _tableId(tableId),
      _serial(nullptr),
      _state(KLineState::DISCONNECTED),
      _onDataCb(nullptr),
      _onStateCb(nullptr),
      _stateTimer(0),
      _lastQueryTime(0),
      _queryIntervalMs(50),
      _retryIntervalMs(5000),
      _responseTimeoutMs(500),
      _consecutiveErrors(0) {
    memset(&_telemetry, 0, sizeof(_telemetry));
}

HondaKLine::~HondaKLine() {
    end();
}

bool HondaKLine::begin() {
    end();
    setState(KLineState::DISCONNECTED);
    startWakeup();
    return true;
}

void HondaKLine::end() {
    if (_serial) {
        _serial->end();
        delete _serial;
        _serial = nullptr;
    }
    pinMode(_txPin, INPUT);
    setState(KLineState::DISCONNECTED);
}

void HondaKLine::setState(KLineState newState) {
    if (_state != newState) {
        KLineState old = _state;
        _state = newState;
        _stateTimer = millis();
        if (newState != KLineState::STREAMING) {
            _telemetry.ecuConnected = 0;
        }
        if (_onStateCb) {
            _onStateCb(newState, old);
        }
    }
}

void HondaKLine::startWakeup() {
    if (_serial) {
        _serial->end();
    }

    pinMode(_txPin, OUTPUT);
    digitalWrite(_txPin, LOW);
    setState(KLineState::WAKING_LOW);
    _stateTimer = millis();
    LOG_I(TAG, "-> [WAKE-UP] Keo chan TX (GPIO %d) LOW trong 70ms...", _txPin);
}

uint8_t HondaKLine::calculateChecksum(const uint8_t *buffer, size_t length) {
    uint32_t sum = 0;
    for (size_t i = 0; i < length; i++) {
        sum += buffer[i];
    }
    return (uint8_t)(0x100 - (sum & 0xFF));
}

bool HondaKLine::verifyChecksum(const uint8_t *buffer, size_t length) {
    if (length == 0 || !buffer) return false;
    uint32_t sum = 0;
    for (size_t i = 0; i < length; i++) {
        sum += buffer[i];
    }
    return ((sum & 0xFF) == 0);
}

void HondaKLine::discardEcho(size_t count, uint32_t timeoutMs) {
    if (!_serial) return;
    uint32_t start = millis();
    size_t discarded = 0;
    while (discarded < count && (millis() - start < timeoutMs)) {
        if (_serial->available()) {
            _serial->read();
            discarded++;
        } else {
            vTaskDelay(pdMS_TO_TICKS(1));
        }
    }
}

bool HondaKLine::sendPacket(const uint8_t *payload, size_t length) {
    if (!_serial || !payload || length == 0) return false;

    while (_serial->available()) {
        _serial->read();
    }

    size_t written = _serial->write(payload, length);
    _serial->flush();

    discardEcho(written, 30 + (written * 2));
    return written == length;
}

bool HondaKLine::readPacket(uint8_t *outBuffer, size_t &outLength, size_t expectedMinLen, uint32_t timeoutMs) {
    if (!_serial || !outBuffer) return false;

    uint32_t start = millis();
    size_t bytesRead = 0;
    size_t expectedTotal = 0;

    while (millis() - start < timeoutMs) {
        if (_serial->available()) {
            uint8_t b = (uint8_t)_serial->read();
            outBuffer[bytesRead++] = b;

            if (bytesRead == 2) {
                expectedTotal = b;
            }

            if (expectedTotal > 0 && bytesRead >= expectedTotal) {
                break;
            }
            if (expectedTotal == 0 && expectedMinLen > 0 && bytesRead >= expectedMinLen) {
                break;
            }
        } else {
            vTaskDelay(pdMS_TO_TICKS(1));
        }
    }

    outLength = bytesRead;

    if (bytesRead > 0) {
        char hexStr[128] = {0};
        size_t off = 0;
        for (size_t i = 0; i < bytesRead && off < sizeof(hexStr) - 4; i++) {
            off += snprintf(hexStr + off, sizeof(hexStr) - off, "%02X ", outBuffer[i]);
        }
        LOG_I(TAG, "<- RX (%u bytes): [ %s]", (unsigned int)bytesRead, hexStr);
    } else {
        LOG_W(TAG, "<- RX (0 bytes): Timeout %ums (ECU khong phan hoi)", timeoutMs);
    }

    return (bytesRead > 0 && verifyChecksum(outBuffer, bytesRead));
}

void HondaKLine::parseTableResponse(const uint8_t *buffer, size_t length) {
    _telemetry.ecuConnected = 1;
    _telemetry.timestampMs = millis();

    if (length >= 18) {
        _telemetry.rpm = ((uint16_t)buffer[4] << 8) | buffer[5];
        _telemetry.tps = buffer[7];
        _telemetry.ect = (int8_t)buffer[8] - 40;
        _telemetry.iat = (int8_t)buffer[10] - 40;
        _telemetry.map = ((uint16_t)buffer[12] << 8) | buffer[13];
        _telemetry.batteryVolt = buffer[14] / 10.0f;
        _telemetry.injectorUs = ((uint16_t)buffer[15] << 8) | buffer[16];
        _telemetry.speed = buffer[17];
        if (length >= 19) {
            _telemetry.dtcCount = buffer[18];
        }
    }

    if (_onDataCb) {
        _onDataCb(_telemetry);
    }
}

void HondaKLine::update() {
    uint32_t now = millis();

    switch (_state) {
        case KLineState::DISCONNECTED:
            break;

        case KLineState::WAKING_LOW:
            if (now - _stateTimer >= 70) {
                digitalWrite(_txPin, HIGH);
                setState(KLineState::WAKING_HIGH);
                LOG_I(TAG, "-> [WAKE-UP] Dua TX HIGH trong 120ms...");
            }
            break;

        case KLineState::WAKING_HIGH:
            if (now - _stateTimer >= 120) {
                if (!_serial) {
                    _serial = new HardwareSerial(1);
                }
                _serial->begin(10400, SERIAL_8N1, _rxPin, _txPin);
                _serial->setTimeout(50);
                while (_serial->available()) _serial->read();

                setState(KLineState::HANDSHAKE_WAKEUP);
                LOG_I(TAG, "-> [TX] Gui goi Wakeup Request: [ FE 04 72 8C ]");
                sendPacket(CMD_WAKEUP_REQ, sizeof(CMD_WAKEUP_REQ));
            }
            break;

        case KLineState::HANDSHAKE_WAKEUP: {
            uint8_t rxBuf[16];
            size_t rxLen = 0;
            if (readPacket(rxBuf, rxLen, 4, _responseTimeoutMs)) {
                if (rxBuf[0] == 0x0E && rxBuf[2] == 0x72) {
                    LOG_I(TAG, "✅ [HANDSHAKE] Wake-up thanh cong! Gui tiep Initial Code: [ 72 05 00 F0 99 ]");
                    setState(KLineState::HANDSHAKE_INIT);
                    sendPacket(CMD_INIT_REQ, sizeof(CMD_INIT_REQ));
                    return;
                }
            }
            LOG_W(TAG, "❌ [HANDSHAKE] Wake-up that bai -> Cho 5s de thu lai (ERROR_RETRY)...");
            setState(KLineState::ERROR_RETRY);
            break;
        }

        case KLineState::HANDSHAKE_INIT: {
            uint8_t rxBuf[16];
            size_t rxLen = 0;
            if (readPacket(rxBuf, rxLen, 4, _responseTimeoutMs)) {
                if (rxBuf[0] == 0x02 && rxBuf[2] == 0x00) {
                    _consecutiveErrors = 0;
                    LOG_I(TAG, "🎉 [CONNECTED] Khoi tao ECU thanh cong! Chon Table 0x%02X...", _tableId);
                    setState(KLineState::STREAMING);
                    _lastQueryTime = 0;
                    return;
                }
            }
            LOG_W(TAG, "❌ [HANDSHAKE] Initial Code that bai -> Cho 5s de thu lai (ERROR_RETRY)...");
            setState(KLineState::ERROR_RETRY);
            break;
        }

        case KLineState::STREAMING: {
            if (now - _lastQueryTime >= _queryIntervalMs) {
                _lastQueryTime = now;

                // 1. Gửi lệnh chọn bảng / truy vấn bảng (Table Select hoặc Read Data)
                uint8_t queryCmd[5] = {0x72, 0x05, 0x71, _tableId, 0x00};
                queryCmd[4] = calculateChecksum(queryCmd, 4);

                if (sendPacket(queryCmd, sizeof(queryCmd))) {
                    uint8_t respBuf[64];
                    size_t respLen = 0;
                    if (readPacket(respBuf, respLen, 5, _responseTimeoutMs)) {
                        _consecutiveErrors = 0;
                        _telemetry.ecuConnected = 1;

                        // Nếu nhận được gói ACK 5 bytes (0x02 0x05 0x71 0x17 0x71):
                        if (respLen == 5 && respBuf[2] == 0x71) {
                            // Kiểm tra xem ECU có gửi tiếp gói dữ liệu động cơ ngay sau đó không
                            uint8_t dataBuf[64];
                            size_t dataLen = 0;
                            if (readPacket(dataBuf, dataLen, 16, 150)) {
                                parseTableResponse(dataBuf, dataLen);
                            } else {
                                // Nếu không tự động gửi tiếp, gửi lệnh đọc dữ liệu bảng (Command 0x72: Read Active Table Data)
                                uint8_t readCmd[] = {0x72, 0x04, 0x72, 0x18};
                                if (sendPacket(readCmd, sizeof(readCmd))) {
                                    if (readPacket(dataBuf, dataLen, 16, 200)) {
                                        parseTableResponse(dataBuf, dataLen);
                                    } else {
                                        // Thử thêm định dạng 5 bytes: 72 05 72 17 00
                                        uint8_t readCmd5[] = {0x72, 0x05, 0x72, _tableId, 0x00};
                                        readCmd5[4] = calculateChecksum(readCmd5, 4);
                                        if (sendPacket(readCmd5, sizeof(readCmd5))) {
                                            if (readPacket(dataBuf, dataLen, 16, 200)) {
                                                parseTableResponse(dataBuf, dataLen);
                                            }
                                        }
                                    }
                                }
                            }
                        } else {
                            parseTableResponse(respBuf, respLen);
                        }
                    } else {
                        _consecutiveErrors++;
                        if (_consecutiveErrors >= 5) {
                            LOG_W(TAG, "Mat tin hieu ECU 5 lan lien tiep -> Chuyen sang ERROR_RETRY");
                            setState(KLineState::ERROR_RETRY);
                        }
                    }
                } else {
                    _consecutiveErrors++;
                    if (_consecutiveErrors >= 5) {
                        setState(KLineState::ERROR_RETRY);
                    }
                }
            }
            break;
        }

        case KLineState::ERROR_RETRY:
            if (now - _stateTimer >= _retryIntervalMs) {
                startWakeup();
            }
            break;
    }
}
