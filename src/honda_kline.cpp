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

// Lệnh đánh thức & khởi tạo ECU theo chuẩn Honda Keihin / Shindengen PGM-FI (Air Blade, Winner X, v.v.)
static const uint8_t CMD_WAKEUP_REQ[] = {0xFE, 0x04, 0xFF, 0xFF};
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
      _queryIntervalMs(80),
      _retryIntervalMs(2000),
      _responseTimeoutMs(150),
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
    return ((sum & 0xFF) == 0);
}

bool HondaKLine::sendFrame(const uint8_t *payload, size_t length) {
    if (!_serial || !payload || length == 0) return false;

    while (_serial->available()) {
        _serial->read();
    }

    _serial->write(payload, length);
    _serial->flush();

    // Vì K-Line là đường dây đơn (Half-Duplex), mọi byte gửi đi đều bị echo lại trên RX
    uint8_t echo[64];
    size_t got = 0;
    uint32_t start = millis();
    while (got < length && got < sizeof(echo) && (millis() - start < 50)) {
        if (_serial->available()) {
            echo[got++] = (uint8_t)_serial->read();
        } else {
            vTaskDelay(pdMS_TO_TICKS(1));
        }
    }

    if (got == length && memcmp(echo, payload, length) == 0) {
        return true;
    }

    LOG_W(TAG, "❌ Echo mismatch: Gui %u byte, nhan echo %u byte (Kiem tra nguon 12V / tro keo 510R / L9637D)",
          (unsigned int)length, (unsigned int)got);
    return false;
}

int HondaKLine::readFrame(uint8_t *outBuffer, size_t maxLen, uint32_t timeoutMs) {
    if (!_serial || !outBuffer || maxLen < 3) return 0;

    uint32_t start = millis();
    size_t n = 0;

    while (millis() - start < timeoutMs) {
        if (!_serial->available()) {
            vTaskDelay(pdMS_TO_TICKS(1));
            continue;
        }

        outBuffer[n++] = (uint8_t)_serial->read();

        // Byte thứ 1 chứa tổng chiều dài khung tin (packet length)
        if (n >= 2 && (outBuffer[1] < 3 || outBuffer[1] > maxLen)) {
            return -1; // Chiều dài không hợp lệ
        }

        // Đã nhận đủ số byte quy định bởi header
        if (n >= 2 && n == outBuffer[1]) {
            uint8_t sum = 0;
            for (size_t i = 0; i < n; i++) sum += outBuffer[i];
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
    uint8_t bestTable = 0x11; // Ưu tiên mặc định Table 0x11 trên Honda Winner X / CBR150
    size_t maxDataLen = 0;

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

                // Chỉ chọn các bảng cảm biến động cơ hợp lệ (Table 0x11 hoặc 0x17 có độ dài >= 20 bytes)
                if ((t == 0x11 || t == 0x17) && n >= 20) {
                    bestTable = t;
                    maxDataLen = n;
                }
            } else {
                LOG_I(TAG, "Table 0x%02X -> Khong phan hoi (code=%d)", t, n);
            }
        }
        vTaskDelay(pdMS_TO_TICKS(40));
    }

    _tableId = bestTable;
    LOG_I(TAG, "--- KET THUC QUET BANG: Khoa doc truc tiep Table 0x%02X (Live Sensor Data: %u bytes) ---",
          _tableId, (unsigned int)maxDataLen);
}

void HondaKLine::parseTableResponse(const uint8_t *buffer, size_t length) {
    _telemetry.ecuConnected = 1;
    _telemetry.timestampMs = millis();

    if (length < 14) {
        return;
    }

    // 1. Định dạng chuẩn Honda Winner X v4 / CBR150 (Table 0x11 - 25 bytes, length = 0x19)
    if (buffer[2] == 0x71 && buffer[3] == 0x11 && length >= 20) {
        const uint8_t *d = buffer + 4; // Bắt đầu payload dữ liệu cảm biến

        // d[0..1]: Vòng tua máy RPM (Big-Endian)
        _telemetry.rpm = ((uint16_t)d[0] << 8) | d[1];

        // d[3]: Độ mở bướm ga TPS
        _telemetry.tps = d[3];

        // d[5]: Nhiệt độ khí nạp IAT (°C = raw - 40, vi du 0x44 = 68 -> 28°C)
        _telemetry.iat = (int8_t)d[5] - 40;

        // d[7]: Nhiệt độ động cơ / nước làm mát ECT (°C = raw - 40, vi du 0x44 = 68 -> 28°C)
        _telemetry.ect = (int8_t)d[7] - 40;

        // d[9]: Áp suất khí quyển / khí nạp MAP (kPa, 0x66 = 102 kPa = 1.02 bar áp suất khí quyển)
        _telemetry.map = d[9];

        // d[12]: Điện áp bình ắc quy (V = raw / 10.0, vi du 0x75 = 117 -> 11.7V)
        _telemetry.batteryVolt = d[12] / 10.0f;

        // d[14..15]: Thời gian mở kim phun (Injector Pulse Width in microseconds: d14*256 + d15 = 1100 - 1600 us)
        _telemetry.injectorUs = ((uint16_t)d[14] << 8) | d[15];

        // d[13]: Tốc độ xe VSS (km/h)
        _telemetry.speed = d[13];

        // In chi tiết các byte đuôi của Table 0x11 định kỳ mỗi giây để theo dõi
        static uint32_t s_lastDumpLog = 0;
        if (millis() - s_lastDumpLog >= 1000) {
            s_lastDumpLog = millis();
            LOG_I(TAG, "[T11 DUMP] d12(Bat)=%.1fV | d13(VSS?)=%02X | d14-15(Inj)=%u us | d16=%02X d17=%02X d18=%02X d19=%02X",
                  _telemetry.batteryVolt, d[13], _telemetry.injectorUs, d[16], d[17], d[18], d[19]);
        }
    }
    // 2. Định dạng chuẩn Honda Air Blade 125 2023 (Table 0x17 - 24 bytes, length = 0x18)
    else if (buffer[2] == 0x71 && buffer[3] == 0x17 && length >= 20) {
        const uint8_t *d = buffer + 4;

        _telemetry.rpm = ((uint16_t)d[0] << 8) | d[1];
        _telemetry.tps = d[3];
        _telemetry.iat = (int8_t)d[7] - 40;
        _telemetry.ect = (int8_t)d[9] - 40;
        _telemetry.batteryVolt = d[10] / 10.0f;
        _telemetry.speed = d[15];
    }
    // 3. Fallback bảng 0x10 nếu có
    else if (length >= 14 && buffer[3] == 0x10) {
        _telemetry.rpm = ((uint16_t)buffer[4] << 8) | buffer[5];
        _telemetry.tps = (buffer[7] > 100) ? ((uint16_t)buffer[7] * 100 / 255) : buffer[7];
        _telemetry.ect = (int8_t)buffer[9] - 40;
        _telemetry.iat = (int8_t)buffer[11] - 40;
        _telemetry.map = buffer[13];
        if (length >= 15) _telemetry.batteryVolt = buffer[14] / 10.0f;
        if (length >= 18) _telemetry.speed = buffer[17];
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
            // Theo chu kỳ ab125-kline, sau khi gửi FE 04 FF FF chờ 200ms trước khi gửi INIT code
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

                // Gửi lệnh đọc bảng dữ liệu cảm biến (Table 0x17 hoặc bảng đã phát hiện)
                uint8_t queryCmd[5] = {0x72, 0x05, 0x71, _tableId, 0x00};
                queryCmd[4] = calculateChecksum(queryCmd, 4);

                if (sendFrame(queryCmd, sizeof(queryCmd))) {
                    uint8_t respBuf[64];
                    int n = readFrame(respBuf, sizeof(respBuf), _responseTimeoutMs);
                    if (n > 0) {
                        _consecutiveErrors = 0;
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
