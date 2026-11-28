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

// Lệnh đánh thức & khởi tạo ECU theo chuẩn Honda Keihin / Shindengen PGM-FI
static const uint8_t CMD_WAKEUP_REQ[] = {0xFE, 0x04, 0xFF, 0xFF};
static const uint8_t CMD_INIT_REQ[]   = {0x72, 0x05, 0x00, 0xF0, 0x99};

HondaKLine::HondaKLine(int rxPin, int txPin, uint8_t tableId)
    : _rxPin(rxPin),
      _txPin(txPin),
      _tableId(tableId),
      _serial(nullptr),
      _state(KLineState::DISCONNECTED),
      _pollTableCount(3),
      _pollTableIndex(0),
      _onDataCb(nullptr),
      _onRawCb(nullptr),
      _onStateCb(nullptr),
      _stateTimer(0),
      _lastQueryTime(0),
      _queryIntervalMs(50),
      _retryIntervalMs(2000),
      _responseTimeoutMs(150),
      _consecutiveErrors(0) {
    memset(&_telemetry, 0, sizeof(_telemetry));
    _telemetry.gear = 0xFF; // Chưa xác định

    // Mặc định quét luân phiên 3 bảng dữ liệu chính của Winner X v4:
    // 0x11: Bảng cảm biến máy chính (RPM, TPS, ECT, IAT, MAP, Bat, Inj)
    // 0x20: Bảng tín hiệu tốc độ xe / khung sườn (Chassis / Speed)
    // 0xD1: Bảng trạng thái xe / số / chân chống (Gear / Status flags)
    _pollTables[0] = 0x11;
    _pollTables[1] = 0x20;
    _pollTables[2] = 0xD1;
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
        delete _serial;
        _serial = nullptr;
    }

    // 1. Giữ K-Line ở mức cao (nghỉ) ít nhất 300 ms
    pinMode(_txPin, OUTPUT);
    digitalWrite(_txPin, HIGH);
    setState(KLineState::WAKING_IDLE);
    _stateTimer = millis();
    LOG_I(TAG, "-> [WAKE-UP] Giu K-Line IDLE (HIGH) trong 300ms...");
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
    return ((uint8_t)(sum & 0xFF) == 0x00);
}

bool HondaKLine::sendFrame(const uint8_t *payload, size_t length) {
    if (!_serial || !payload || length == 0) return false;

    // Xóa sạch buffer nhận trước khi phát lệnh
    while (_serial->available()) {
        _serial->read();
    }

    _serial->write(payload, length);
    _serial->flush();

    // Kiểm tra Echo trên đường K-Line (Bus 1 dây)
    uint8_t echoBuf[64];
    size_t echoCount = 0;
    unsigned long start = millis();

    while (echoCount < length && (millis() - start < 60)) {
        if (_serial->available()) {
            echoBuf[echoCount++] = (uint8_t)_serial->read();
        } else {
            vTaskDelay(pdMS_TO_TICKS(1));
        }
    }

    if (echoCount == length && memcmp(echoBuf, payload, length) == 0) {
        return true;
    }

    char sentHex[64] = {0};
    char gotHex[64] = {0};
    for (size_t i = 0; i < length && i < 16; i++) {
        snprintf(sentHex + strlen(sentHex), sizeof(sentHex) - strlen(sentHex), "%02X ", payload[i]);
    }
    for (size_t i = 0; i < echoCount && i < 16; i++) {
        snprintf(gotHex + strlen(gotHex), sizeof(gotHex) - strlen(gotHex), "%02X ", echoBuf[i]);
    }

    LOG_W(TAG, "Echo mismatch! Gui: [ %s] | Nhan: [ %s]", sentHex, gotHex);
    return false;
}

int HondaKLine::readFrame(uint8_t *outBuffer, size_t maxLen, uint32_t timeoutMs) {
    if (!_serial || !outBuffer || maxLen < 3) return -1;

    size_t n = 0;
    unsigned long start = millis();

    while (millis() - start < timeoutMs) {
        if (!_serial->available()) {
            vTaskDelay(pdMS_TO_TICKS(1));
            continue;
        }

        outBuffer[n++] = (uint8_t)_serial->read();

        // Byte thứ 2 luôn là độ dài toàn bộ khung (length)
        if (n >= 2) {
            uint8_t expectedLen = outBuffer[1];
            if (expectedLen < 3 || expectedLen > maxLen) {
                return -1; // Độ dài không hợp lệ
            }
        }

        // Khi đã nhận đủ số byte dự kiến
        if (n >= 2 && n == outBuffer[1]) {
            uint8_t sum = 0;
            for (size_t i = 0; i < n; i++) {
                sum += outBuffer[i];
            }
            if (sum == 0) {
                return (int)n; // Checksum hợp lệ!
            } else {
                return -2; // Checksum sai
            }
        }

        start = millis(); // Reset timeout sau mỗi byte nhận được
    }

    return (n == 0) ? 0 : -3; // 0: Timeout, -3: Khung tin chưa hoàn chỉnh
}

void HondaKLine::scanTables() {
    const uint8_t tables[] = {0x00, 0x10, 0x11, 0x12, 0x13, 0x17, 0x20, 0x21, 0xD0, 0xD1};
    uint8_t buf[64];
    uint8_t bestTable = 0x11;

    LOG_I(TAG, "--- BAT DAU QUET BANG DU LIEU ECU (TABLE SCAN) ---");
    for (uint8_t t : tables) {
        uint8_t req[5] = {0x72, 0x05, 0x71, t, 0};
        req[4] = calculateChecksum(req, 4);

        if (sendFrame(req, sizeof(req))) {
            int n = readFrame(buf, sizeof(buf), 150);
            if (n > 0) {
                char hexStr[128] = {0};
                size_t off = 0;
                for (int i = 0; i < n && off < sizeof(hexStr) - 4; i++) {
                    off += snprintf(hexStr + off, sizeof(hexStr) - off, "%02X ", buf[i]);
                }
                LOG_I(TAG, "Table 0x%02X (%d bytes) -> [ %s]", t, n, hexStr);

                if ((t == 0x11 || t == 0x17) && n >= 20) {
                    bestTable = t;
                }
            } else {
                LOG_I(TAG, "Table 0x%02X -> Khong phan hoi (code=%d)", t, n);
            }
        }
        vTaskDelay(pdMS_TO_TICKS(40));
    }

    _tableId = bestTable;
    LOG_I(TAG, "--- KET THUC QUET BANG: Bang cam bien dong co chinh: Table 0x%02X ---", _tableId);
}

bool HondaKLine::parseTelemetryFromRaw(const uint8_t *buffer, size_t length, TelemetryData &out) {
    if (!buffer || length < 5) return false;

    out.ecuConnected = 1;
    out.timestampMs = millis();

    // 1. Table 0x11 (25 bytes) - Chuẩn cảm biến động cơ Honda Winner X / CBR150
    if (buffer[2] == 0x71 && buffer[3] == 0x11 && length >= 20) {
        const uint8_t *d = buffer + 4;

        out.rpm = ((uint16_t)d[0] << 8) | d[1];
        out.tps = d[3];
        out.iat = (int8_t)d[5] - 40;
        out.ect = (int8_t)d[7] - 40;
        out.map = d[9];
        out.batteryVolt = d[12] / 10.0f;
        out.injectorUs = ((uint16_t)d[14] << 8) | d[15];

        // Tạm thời nếu d[13] có giá trị
        if (d[13] > 0) {
            out.speed = d[13];
        }
        return true;
    }
    // 2. Table 0x20 (8 bytes) - Khung sườn / Tốc độ xe (Chassis / Speed sensor)
    else if (buffer[2] == 0x71 && buffer[3] == 0x20 && length >= 7) {
        const uint8_t *d = buffer + 4;
        // d[2] thường phản ánh tốc độ xe khi bánh quay
        if (d[2] > 0) {
            out.speed = d[2];
        }
        return true;
    }
    // 3. Table 0xD1 (11 bytes) - Trạng thái số / Chân chống (Gear & Status)
    else if (buffer[2] == 0x71 && buffer[3] == 0xD1 && length >= 10) {
        const uint8_t *d = buffer + 4;
        // Bit 2 của d[4] là đèn Neutral (Mo)
        if ((d[4] & 0x04) != 0) {
            out.gear = 0; // Số Mo (Neutral)
        } else {
            out.gear = 1; // Đang gài số
        }
        return true;
    }
    // 4. Table 0x17 (24 bytes) - Chuẩn Air Blade 125
    else if (buffer[2] == 0x71 && buffer[3] == 0x17 && length >= 20) {
        const uint8_t *d = buffer + 4;
        out.rpm = ((uint16_t)d[0] << 8) | d[1];
        out.tps = d[3];
        out.iat = (int8_t)d[7] - 40;
        out.ect = (int8_t)d[9] - 40;
        out.batteryVolt = d[10] / 10.0f;
        out.speed = d[15];
        return true;
    }

    return false;
}

void HondaKLine::parseTableResponse(const uint8_t *buffer, size_t length) {
    if (parseTelemetryFromRaw(buffer, length, _telemetry)) {
        if (_onDataCb) {
            _onDataCb(_telemetry);
        }
    }
}

bool HondaKLine::sendRawCommand(const uint8_t *cmd, size_t cmdLen,
                               uint8_t *respOut, size_t maxRespLen,
                               size_t *respLenOut, uint32_t timeoutMs) {
    if (!_serial || _state != KLineState::STREAMING || !cmd || cmdLen == 0) {
        return false;
    }

    if (!sendFrame(cmd, cmdLen)) {
        return false;
    }

    uint8_t respBuf[64];
    int n = readFrame(respBuf, sizeof(respBuf), timeoutMs);
    if (n > 0) {
        if (_onRawCb) {
            _onRawCb(respBuf, (size_t)n);
        }
        if (respOut && maxRespLen > 0) {
            size_t copyLen = ((size_t)n > maxRespLen) ? maxRespLen : (size_t)n;
            memcpy(respOut, respBuf, copyLen);
        }
        if (respLenOut) {
            *respLenOut = (size_t)n;
        }
        return true;
    }

    return false;
}

void HondaKLine::update() {
    uint32_t now = millis();

    switch (_state) {
        case KLineState::DISCONNECTED:
            break;

        case KLineState::WAKING_IDLE:
            if (now - _stateTimer >= 300) {
                digitalWrite(_txPin, LOW);
                setState(KLineState::WAKING_LOW);
                _stateTimer = millis();
                LOG_I(TAG, "-> [WAKE-UP] Keo K-Line LOW trong 70ms...");
            }
            break;

        case KLineState::WAKING_LOW:
            if (now - _stateTimer >= 70) {
                digitalWrite(_txPin, HIGH);
                if (!_serial) {
                    _serial = new HardwareSerial(1);
                }
                _serial->begin(10400, SERIAL_8N1, _rxPin, _txPin);
                _serial->setTimeout(50);
                while (_serial->available()) _serial->read();

                setState(KLineState::WAKING_HIGH);
                _stateTimer = millis();
                LOG_I(TAG, "-> [WAKE-UP] Tha K-Line HIGH trong 130ms...");
            }
            break;

        case KLineState::WAKING_HIGH:
            if (now - _stateTimer >= 130) {
                LOG_I(TAG, "-> [TX] Gui goi Wakeup: [ FE 04 FF FF ]...");
                if (!sendFrame(CMD_WAKEUP_REQ, sizeof(CMD_WAKEUP_REQ))) {
                    LOG_W(TAG, "❌ [WAKEUP] Echo that bai! Kiem tra day noi / nguon 12V -> Thu lai sau 2s...");
                    setState(KLineState::ERROR_RETRY);
                    return;
                }
                setState(KLineState::HANDSHAKE_WAKEUP);
                _stateTimer = millis();
            }
            break;

        case KLineState::HANDSHAKE_WAKEUP:
            if (now - _stateTimer >= 200) {
                LOG_I(TAG, "-> [TX] Gui tiep Initial Code: [ 72 05 00 F0 99 ]");
                if (sendFrame(CMD_INIT_REQ, sizeof(CMD_INIT_REQ))) {
                    setState(KLineState::HANDSHAKE_INIT);
                    _stateTimer = millis();
                } else {
                    setState(KLineState::ERROR_RETRY);
                }
            }
            break;

        case KLineState::HANDSHAKE_INIT: {
            uint8_t rxBuf[32];
            int n = readFrame(rxBuf, sizeof(rxBuf), _responseTimeoutMs);
            if (n > 0 && rxBuf[0] == 0x02 && rxBuf[2] == 0x00) {
                _consecutiveErrors = 0;
                LOG_I(TAG, "🎉 [CONNECTED] Khoi tao ECU thanh cong (INIT OK: 02 04 00 FA)!");
                setState(KLineState::SCANNING_TABLES);
                return;
            }
            if (now - _stateTimer >= 500) {
                LOG_W(TAG, "❌ [HANDSHAKE] ECU khong tra loi Init code -> Cho 2s thu lai (ERROR_RETRY)...");
                setState(KLineState::ERROR_RETRY);
            }
            break;
        }

        case KLineState::SCANNING_TABLES:
            scanTables();
            setState(KLineState::STREAMING);
            _lastQueryTime = 0;
            break;

        case KLineState::STREAMING: {
            if (now - _lastQueryTime >= _queryIntervalMs) {
                _lastQueryTime = now;

                // Quét luân phiên qua các bảng thời gian thực (0x11, 0x20, 0xD1)
                uint8_t targetTable = _pollTables[_pollTableIndex];
                _pollTableIndex = (_pollTableIndex + 1) % _pollTableCount;

                uint8_t queryCmd[5] = {0x72, 0x05, 0x71, targetTable, 0x00};
                queryCmd[4] = calculateChecksum(queryCmd, 4);

                if (sendFrame(queryCmd, sizeof(queryCmd))) {
                    uint8_t respBuf[64];
                    int n = readFrame(respBuf, sizeof(respBuf), _responseTimeoutMs);
                    if (n > 0) {
                        _consecutiveErrors = 0;

                        // 1. Bắn toàn bộ frame RAW tới subscriber (Reader Node chuyển tiếp qua ESP-NOW)
                        if (_onRawCb) {
                            _onRawCb(respBuf, (size_t)n);
                        }

                        // 2. Phân tích nội bộ TelemetryData
                        parseTableResponse(respBuf, (size_t)n);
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
