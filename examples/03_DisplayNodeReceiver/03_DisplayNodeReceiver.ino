#include <Arduino.h>
#include <EspHondaKLine.h>

EspNowService espNow;

void onTelemetryReceived(const TelemetryData &data) {
    Serial.printf("[DASHBOARD] RPM: %u | Speed: %u km/h | TPS: %u%% | ECT: %d C | Bat: %.1fV\n",
                  data.rpm, data.speed, data.tps, data.ect, data.batteryVolt);
}

void setup() {
    Serial.begin(115200);
    delay(1000);
    Serial.println("Display Node (ESP-NOW Telemetry Receiver)");

    espNow.onReceive(onTelemetryReceived);
    if (!espNow.begin()) {
        Serial.println("ESP-NOW init failed!");
    }
}

void loop() {
    TelemetryData data;
    if (espNow.receive(data, pdMS_TO_TICKS(100))) {
        // Handle received data if not using callback
    }
    vTaskDelay(pdMS_TO_TICKS(10));
}
