// Board 07 compile probe only. No wireless traffic or motion commands.
#include <Arduino.h>
#include <Wire.h>
#include <esp_now.h>
#include <driver/twai.h>
#include <esp_partition.h>

#if !defined(CONFIG_IDF_TARGET_ESP32S3) || !ARDUINO_USB_MODE || !ARDUINO_USB_CDC_ON_BOOT
#error Board 07 needs ESP32-S3 with native USB Serial/JTAG.
#endif

// J4 and U6 share SPI. Leave both unselected during this build probe.
constexpr uint8_t kJ4Cs = 10, kJ4Int = 8;
constexpr uint8_t kU6Cs = 39, kU6Int = 40;
constexpr uint8_t kImuSck = 12, kImuMosi = 11, kImuMiso = 13;
static_assert(kJ4Cs != kU6Cs && kJ4Int != kU6Int);

void setup() {
    digitalWrite(16, LOW);
    pinMode(16, OUTPUT);       // RUN_REQ stays low
    digitalWrite(16, LOW);
    pinMode(38, INPUT_PULLUP);  // keep servo TX buffer disabled
    pinMode(kJ4Cs, INPUT_PULLUP);
    pinMode(kU6Cs, INPUT_PULLUP);
    pinMode(kJ4Int, INPUT);
    pinMode(kU6Int, INPUT);
    Serial.begin(115200);
    Serial1.begin(2000000, SERIAL_8N1, 18, 17);
    Serial2.begin(1000000, SERIAL_8N1, 37, 4);
    Wire.begin(48, 47);        // SDA, SCL
}

void loop() {
    Serial.printf("07 host probe / flash %lu bytes / RUN_REQ=0\n",
                  static_cast<unsigned long>(ESP.getFlashChipSize()));
    delay(2000);
}
