#include <Arduino.h>
#include <EspHondaKLine.h>

#define PIN_KLINE_RX 4
#define PIN_KLINE_TX 5

KLineTester tester(PIN_KLINE_RX, PIN_KLINE_TX, 10400);

void setup() {
    Serial.begin(115200);
    delay(1000);
    Serial.println("K-Line Hardware Loopback Test");

    if (!tester.begin()) {
        Serial.println("Failed to start KLineTester");
    }
}

void loop() {
    tester.update();
    vTaskDelay(pdMS_TO_TICKS(10));
}
