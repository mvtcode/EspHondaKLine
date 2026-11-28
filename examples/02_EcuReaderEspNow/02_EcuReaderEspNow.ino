#include <Arduino.h>
#include <EspHondaKLine.h>

#define PIN_KLINE_RX 4
#define PIN_KLINE_TX 5

HondaKLine kline(PIN_KLINE_RX, PIN_KLINE_TX, 0x17);
EspNowService espNow;

void onEcuData(const TelemetryData &data) {
    espNow.send(data);
    Serial.printf("RPM: %u | Speed: %u km/h | TPS: %u%% | ECT: %d C | Volt: %.1fV\n",
                  data.rpm, data.speed, data.tps, data.ect, data.batteryVolt);
}

void setup() {
    Serial.begin(115200);
    delay(1000);
    Serial.println("Honda ECU Reader Gateway (ESP-NOW Broadcaster)");

    if (!espNow.begin()) {
        Serial.println("ESP-NOW init failed!");
    }

    kline.onData(onEcuData);
    kline.begin();
}

void loop() {
    kline.update();
    vTaskDelay(pdMS_TO_TICKS(1));
}
