#pragma once

#include <Arduino.h>
#include <esp_now.h>
#include <WiFi.h>
#include <functional>
#include <esp_idf_version.h>
#include "telemetry_data.h"

typedef std::function<void(const KlinePacket &packet)> EspNowPacketCallback;
typedef std::function<void(const TelemetryData &data)> EspNowReceiveCallback;

class EspNowService {
public:
    EspNowService();
    ~EspNowService();

    bool begin(const uint8_t *peerMac = nullptr, uint8_t channel = 1);
    void end();

    // Gửi gói tin RAW (KlinePacket) - Chuẩn mới cho cầu nối Reader <-> Dashboard
    bool sendPacket(const KlinePacket &packet);

    // Gửi gói tin TelemetryData đã giải mã (Tương thích ngược)
    bool send(const TelemetryData &data);

    // Gửi buffer thô bất kỳ
    bool sendRaw(const uint8_t *data, size_t length);

    bool receivePacket(KlinePacket &outPacket, TickType_t waitTicks = 0);
    bool receive(TelemetryData &outData, TickType_t waitTicks = 0);

    // Đăng ký callback khi nhận được gói tin KlinePacket
    void onPacket(EspNowPacketCallback cb) { _onPacketCb = cb; }

    // Đăng ký callback khi nhận được TelemetryData
    void onReceive(EspNowReceiveCallback cb) { _onReceiveCb = cb; }

    uint32_t getPacketsSent() const { return _packetsSent; }
    uint32_t getPacketsFailed() const { return _packetsFailed; }
    uint32_t getPacketsReceived() const { return _packetsReceived; }
    bool isConnected() const;

private:
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
    static void onDataSentStatic(const esp_now_send_info_t *info, esp_now_send_status_t status);
    static void onDataRecvStatic(const esp_now_recv_info_t *info, const uint8_t *data, int len);
#else
    static void onDataSentStatic(const uint8_t *mac, esp_now_send_status_t status);
    static void onDataRecvStatic(const uint8_t *mac, const uint8_t *data, int len);
#endif

    static EspNowService *s_instance;

    uint8_t _peerAddress[6];
    uint8_t _channel;
    bool _isInitialized;

    QueueHandle_t _rxPacketQueue;
    QueueHandle_t _rxTelemetryQueue;

    EspNowPacketCallback  _onPacketCb;
    EspNowReceiveCallback _onReceiveCb;

    uint32_t _packetsSent;
    uint32_t _packetsFailed;
    uint32_t _packetsReceived;
    uint32_t _lastRxTime;
};
