#include "espnow_service.h"
#include <esp_wifi.h>

EspNowService *EspNowService::s_instance = nullptr;

EspNowService::EspNowService()
    : _channel(1),
      _isInitialized(false),
      _rxQueue(nullptr),
      _onReceiveCb(nullptr),
      _packetsSent(0),
      _packetsFailed(0),
      _packetsReceived(0),
      _lastRxTime(0) {
    memset(_peerAddress, 0xFF, 6);
    s_instance = this;
}

EspNowService::~EspNowService() {
    end();
    if (s_instance == this) {
        s_instance = nullptr;
    }
}

bool EspNowService::begin(const uint8_t *peerMac, uint8_t channel) {
    end();

    _channel = channel;
    if (peerMac) {
        memcpy(_peerAddress, peerMac, 6);
    } else {
        memset(_peerAddress, 0xFF, 6);
    }

    _rxQueue = xQueueCreate(10, sizeof(TelemetryData));
    if (!_rxQueue) {
        return false;
    }

    WiFi.mode(WIFI_STA);
    WiFi.disconnect(false, true);

    esp_wifi_set_ps(WIFI_PS_NONE);

    // Khóa kênh WiFi để đảm bảo 2 ESP luôn cùng tần số (Channel 1)
    esp_wifi_set_promiscuous(true);
    esp_wifi_set_channel(_channel, WIFI_SECOND_CHAN_NONE);
    esp_wifi_set_promiscuous(false);

    if (esp_now_init() != ESP_OK) {
        vQueueDelete(_rxQueue);
        _rxQueue = nullptr;
        return false;
    }

    esp_now_register_send_cb(onDataSentStatic);
    esp_now_register_recv_cb(onDataRecvStatic);

    esp_now_peer_info_t peerInfo = {};
    memcpy(peerInfo.peer_addr, _peerAddress, 6);
    peerInfo.channel = _channel;
    peerInfo.encrypt = false;

    if (esp_now_add_peer(&peerInfo) != ESP_OK) {
        esp_now_deinit();
        vQueueDelete(_rxQueue);
        _rxQueue = nullptr;
        return false;
    }

    _isInitialized = true;
    s_instance = this;
    return true;
}

void EspNowService::end() {
    if (_isInitialized) {
        esp_now_deinit();
        WiFi.mode(WIFI_OFF);
        _isInitialized = false;
    }
    if (_rxQueue) {
        vQueueDelete(_rxQueue);
        _rxQueue = nullptr;
    }
}

bool EspNowService::send(const TelemetryData &data) {
    if (!_isInitialized) return false;
    esp_err_t result = esp_now_send(_peerAddress, (const uint8_t *)&data, sizeof(TelemetryData));
    if (result == ESP_OK) {
        _packetsSent++;
        return true;
    } else {
        _packetsFailed++;
        return false;
    }
}

bool EspNowService::receive(TelemetryData &outData, TickType_t waitTicks) {
    if (!_rxQueue) return false;
    return (xQueueReceive(_rxQueue, &outData, waitTicks) == pdTRUE);
}

bool EspNowService::isConnected() const {
    if (!_isInitialized || _lastRxTime == 0) return false;
    return (millis() - _lastRxTime < 2000);
}

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
void EspNowService::onDataSentStatic(const esp_now_send_info_t *info, esp_now_send_status_t status) {
    if (s_instance && status != ESP_NOW_SEND_SUCCESS) {
        s_instance->_packetsFailed++;
    }
}

void EspNowService::onDataRecvStatic(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
    if (!s_instance || !data || len != sizeof(TelemetryData)) return;

    TelemetryData telemetry;
    memcpy(&telemetry, data, sizeof(TelemetryData));

    s_instance->_packetsReceived++;
    s_instance->_lastRxTime = millis();

    if (s_instance->_rxQueue) {
        xQueueSend(s_instance->_rxQueue, &telemetry, 0);
    }

    if (s_instance->_onReceiveCb) {
        s_instance->_onReceiveCb(telemetry);
    }
}
#else
void EspNowService::onDataSentStatic(const uint8_t *mac, esp_now_send_status_t status) {
    if (s_instance && status != ESP_NOW_SEND_SUCCESS) {
        s_instance->_packetsFailed++;
    }
}

void EspNowService::onDataRecvStatic(const uint8_t *mac, const uint8_t *data, int len) {
    if (!s_instance || !data || len != sizeof(TelemetryData)) return;

    TelemetryData telemetry;
    memcpy(&telemetry, data, sizeof(TelemetryData));

    s_instance->_packetsReceived++;
    s_instance->_lastRxTime = millis();

    if (s_instance->_rxQueue) {
        xQueueSend(s_instance->_rxQueue, &telemetry, 0);
    }

    if (s_instance->_onReceiveCb) {
        s_instance->_onReceiveCb(telemetry);
    }
}
#endif
